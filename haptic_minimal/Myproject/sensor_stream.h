#ifndef HAPTIC_SENSOR_STREAM_H
#define HAPTIC_SENSOR_STREAM_H

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef SensorStream_Init(void);
/* Publish one complete acquisition from the main loop after successful init. */
void SensorStream_Publish(float torque_nm, float relative_angle_deg);
/* Called once per millisecond by SysTick. */
void SensorStream_Tick(void);

#endif
