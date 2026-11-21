#ifndef PWM_CONTROL_H
#define PWM_CONTROL_H

#include "stm32f4xx_hal.h"

/* PA6 / TIM3_CH1 outputs 10 kHz PWM. Initialize and set duty in the main loop. */
HAL_StatusTypeDef PwmControl_Init(void);

/* 0 drives PA6 low. 1..1000 sets its active-high duty; 1000 is continuously high. */
HAL_StatusTypeDef PwmControl_SetDutyPermille(uint16_t duty);

/* Drives PA6 and the original motor outputs low, including before initialization. */
void PwmControl_Stop(void);

#endif
