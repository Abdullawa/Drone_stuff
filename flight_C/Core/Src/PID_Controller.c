#include "PID_Controller.h"
#include "IMU.h"
#include <stdio.h>
#include <math.h>
#include "motor_control.h"
#include "tim.h"
#include "telemetry.h"
#include <stdlib.h>

// ------------------------------------------------------------------
// Gains — tune beta in IMU.c first, then tune rate PIDs, then angle PIDs
// ------------------------------------------------------------------
float angle_roll_kp  = 4.0f;
float angle_roll_ki  = 0.25f;
float angle_roll_kd  = 0.0f;

float rate_roll_kp   = 1.25f;
float rate_roll_ki   = 0.0f;
float rate_roll_kd   = 0.0f;

float angle_pitch_kp = 4.0f;
float angle_pitch_ki = 0.25f;
float angle_pitch_kd = 0.0f;

float rate_pitch_kp  = 1.25f;
float rate_pitch_ki  = 0.0f;
float rate_pitch_kd  = 0.0f;

float rate_yaw_kp    = 1.0f;
float rate_yaw_ki    = 0.0f;
float rate_yaw_kd    = 0.0f;

static int telem_counter = 0;

// ------------------------------------------------------------------
void PID_Init(PID *pid, float kp, float ki, float kd, float out_max)
{
    pid->kp               = kp;
    pid->ki               = ki;
    pid->kd               = kd;
    pid->out_max          = out_max;
    pid->prev_measurement = 0.0f;
    pid->integral         = 0.0f;
}

// ------------------------------------------------------------------
float PID_Update(PID *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    // Integral with anti-windup
    pid->integral += error * dt;
    if (pid->ki != 0.0f)
    {
        float int_limit = pid->out_max / fabsf(pid->ki);
        if (pid->integral >  int_limit) pid->integral =  int_limit;
        if (pid->integral < -int_limit) pid->integral = -int_limit;
    }

    // Derivative on measurement — no kick on setpoint change
    float derivative = 0.0f;
    if (dt > 0.0f)
        derivative = -(measurement - pid->prev_measurement) / dt;
    pid->prev_measurement = measurement;

    float output = (pid->kp * error)
                 + (pid->ki * pid->integral)
                 + (pid->kd * derivative);

    if (output >  pid->out_max) output =  pid->out_max;
    if (output < -pid->out_max) output = -pid->out_max;

    return output;
}

// ------------------------------------------------------------------
void flight_control_loop(IMUData imu_data, float pitch_sp, float roll_sp,
                         float yaw_sp, float throttle, float dt)
{
    static PID pitch_angle_pid;
    static PID roll_angle_pid;
    static PID pitch_rate_pid;
    static PID roll_rate_pid;
    static PID yaw_rate_pid;
    static bool pid_initialized = false;

    static float pitch_rate_setpoint = 0.0f;
    static float roll_rate_setpoint  = 0.0f;

    if (!pid_initialized)
    {
        PID_Init(&pitch_angle_pid, angle_pitch_kp, angle_pitch_ki, angle_pitch_kd, 50.0f);
        PID_Init(&roll_angle_pid,  angle_roll_kp,  angle_roll_ki,  angle_roll_kd,  50.0f);
        PID_Init(&pitch_rate_pid,  rate_pitch_kp,  rate_pitch_ki,  rate_pitch_kd,  300.0f);
        PID_Init(&roll_rate_pid,   rate_roll_kp,   rate_roll_ki,   rate_roll_kd,   300.0f);
        PID_Init(&yaw_rate_pid,    rate_yaw_kp,    rate_yaw_ki,    rate_yaw_kd,    300.0f);
        pid_initialized = true;
    }

    // ------------------------------------------------------------------
    // Outer loop — angle -> rate setpoint

        pitch_rate_setpoint = PID_Update(&pitch_angle_pid, pitch_sp,
                                         imu_data.pitch, dt);
        roll_rate_setpoint  = PID_Update(&roll_angle_pid,  roll_sp,
                                         imu_data.roll,  dt);

    // ------------------------------------------------------------------
    // Inner loop — rate setpoint -> motor command (500Hz)
    // pitch_rate and roll_rate are LPF-filtered deg/s from IMU.c
    // yaw_rate is also LPF-filtered deg/s
    // ------------------------------------------------------------------
    float pitch_cmd = PID_Update(&pitch_rate_pid, pitch_rate_setpoint,
                                  imu_data.pitch_rate, dt);
    float roll_cmd  = PID_Update(&roll_rate_pid,  roll_rate_setpoint,
                                  imu_data.roll_rate,  dt);
    float yaw_cmd   = PID_Update(&yaw_rate_pid,   yaw_sp,
                                  imu_data.yaw_rate,   dt);

    // Throttle clamp
    if (throttle < 0.0f)           throttle = 0.0f;
    if (throttle > MAX_MIX_OUTPUT) throttle = MAX_MIX_OUTPUT;

    MotorControl mc = motor_mixing(throttle, pitch_cmd, roll_cmd, yaw_cmd);
    motor_apply_outputs(&mc);

    telem_counter++;
        if (telem_counter >= 50)
        {
            Telemetry_Send(imu_data.pitch, imu_data.roll,
                           imu_data.pitch_rate, imu_data.roll_rate, imu_data.yaw_rate,
                           pitch_cmd, roll_cmd, yaw_cmd,
                           (uint16_t)pwm_from_output(mc.motor_front_left),
                           (uint16_t)pwm_from_output(mc.motor_front_right),
                           (uint16_t)pwm_from_output(mc.motor_back_left),
                           (uint16_t)pwm_from_output(mc.motor_back_right),
                           (uint32_t)(dt * 1000000)); // Convert dt to microseconds
            telem_counter = 0;
        }
}