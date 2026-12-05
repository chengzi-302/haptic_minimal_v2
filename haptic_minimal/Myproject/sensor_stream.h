#ifndef HAPTIC_SENSOR_STREAM_H
#define HAPTIC_SENSOR_STREAM_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

enum {
    SCOPE_PWM_QUERY = 0xFFFF,
    SCOPE_PWM_REFRESH = 0xFFFE,
    SCOPE_PWM_REJECTED = 0xFFFF,
    SENSOR_STREAM_RAW_INVALID = 0xFFFF,
    SENSOR_STREAM_ZERO_INVALID = 0xFFFF,
    SENSOR_STREAM_ZERO_SCALE = 16
};

bool SensorStream_TakePwm(uint16_t *token, uint16_t *request);
void SensorStream_ReplyPwm(uint16_t token, uint16_t value);

HAL_StatusTypeDef SensorStream_Init(void);
/* Publish one complete acquisition from the main loop after successful init. */
void SensorStream_Publish(float torque_nm, float relative_angle_deg,
                          uint16_t raw_adc_counts, uint16_t zero_adc_q4);
/* Called once per millisecond by SysTick. */
void SensorStream_Tick(void);

#endif
