#ifndef PWM_CONTROL_H
#define PWM_CONTROL_H

#include "stm32f4xx_hal.h"

/* PA6 / TIM3_CH1 outputs 10 kHz active-low PWM for the inverting analog stage. */
HAL_StatusTypeDef PwmControl_Init(void);

/* 0 drives PA6 high for zero output. 1..1000 sets the low-time duty. */
HAL_StatusTypeDef PwmControl_SetDutyPermille(uint16_t duty);

/* Drives PA6 high and the original motor outputs low, including before initialization. */
void PwmControl_Stop(void);

#endif
