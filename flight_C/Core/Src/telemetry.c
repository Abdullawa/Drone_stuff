#include "telemetry.h"
#include "nrf24l01p.h"
#include <math.h>
#include <stdint.h>



#pragma pack(push, 1)
typedef struct
{
    uint8_t  sync;
    uint8_t  type;
    int16_t  pitch;
    int16_t  roll;
    int16_t  pitch_rate;
    int16_t  roll_rate;
    int16_t  yaw_rate;
    int16_t  pitch_pid;
    int16_t  roll_pid;
    int16_t  yaw_pid;
    uint16_t FL_PWM;
    uint16_t FR_PWM;
    uint16_t BL_PWM;
    uint16_t BR_PWM;
    uint32_t dt_us;
} TelemetryPacket;
#pragma pack(pop)

void Telemetry_Init(void)
{
    // Radio init handled in main.c — nothing to do here
}

void Telemetry_Send(float pitch, float roll,
                    float pitch_rate, float roll_rate, float yaw_rate,
                    float pitch_pid, float roll_pid, float yaw_pid,
                    uint16_t FL_PWM, uint16_t FR_PWM, uint16_t BL_PWM, uint16_t BR_PWM,
                    uint32_t dt)
{
    static uint32_t telem_state = 0;
    static uint32_t telem_time = 0;
    static uint32_t last_fire_time = 0;
    static TelemetryPacket pkt;
    
    uint32_t current_time = HAL_GetTick();
    
    // Only kick off new TX sequence every 50ms
    if (telem_state == 0 && (current_time - last_fire_time >= 50)) {
        pkt.sync       = 0xAA;
        pkt.type       = 0x04;
        pkt.pitch      = (int16_t)(pitch      * 100.0f);
        pkt.roll       = (int16_t)(roll       * 100.0f);
        pkt.pitch_rate = (int16_t)(pitch_rate * 100.0f);
        pkt.roll_rate  = (int16_t)(roll_rate  * 100.0f);
        pkt.yaw_rate   = (int16_t)(yaw_rate   * 100.0f);
        pkt.pitch_pid  = (int16_t)(pitch_pid  * 100.0f);
        pkt.roll_pid   = (int16_t)(roll_pid   * 100.0f);
        pkt.yaw_pid    = (int16_t)(yaw_pid    * 100.0f);
        pkt.FL_PWM     = FL_PWM;
        pkt.FR_PWM     = FR_PWM;
        pkt.BL_PWM     = BL_PWM;
        pkt.BR_PWM     = BR_PWM;
        pkt.dt_us      = dt;
        
        nrf24l01p_switch_to_tx();
        telem_time = current_time;
        telem_state = 1;
        last_fire_time = current_time;
    }
    
    // State machine for non-blocking TX
    switch(telem_state) {
        case 1:  // Wait 10ms for TX mode settle
            if (current_time - telem_time >= 10) {
                nrf24l01p_tx_transmit((uint8_t*)&pkt);
                HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);
                telem_time = current_time;
                telem_state = 2;
            }
            break;
            
        case 2:  // Wait 10ms for TX complete
            if (current_time - telem_time >= 10) {
                nrf24l01p_switch_to_rx();
                telem_state = 0;
            }
            break;
    }
}

void Telemetry_TxCpltCallback(void)
{
}