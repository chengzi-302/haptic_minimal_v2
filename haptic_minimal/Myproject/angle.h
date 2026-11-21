#ifndef ANGLE_H
#define ANGLE_H

#include "stm32f4xx_hal.h"

typedef struct
{
    uint16_t raw_counts;
    float shaft_deg;
    float shaft_relative_deg;
} AngleSample;

/* Initialize after HAL_Init and clock setup. Call from the main loop context. */
HAL_StatusTypeDef Angle_Init(void);

/*
 * The first valid reading is the relative zero. Subsequent readings unwrap
 * across the 15-bit boundary. Consecutive valid readings must be less than
 * half a shaft revolution apart.
 */
HAL_StatusTypeDef Angle_Read(AngleSample *sample);

#endif
