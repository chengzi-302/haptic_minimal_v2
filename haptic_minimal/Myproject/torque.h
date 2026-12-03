#ifndef HAPTIC_TORQUE_H
#define HAPTIC_TORQUE_H

#include "stm32f4xx_hal.h"

/* Assembled circuit: R68 = 150 ohms, bridge input nominally 370 ohms.
 * For a nominal +/-50 N.m span, first set adjustable R22 to 1 kOhm.
 * Match the two values below to measured J5 pin 4-to-1 voltage and R22
 * setting, or use an empirical slope after fixing the trimmer position. */
#ifndef TORQUE_BRIDGE_EXCITATION_V
#define TORQUE_BRIDGE_EXCITATION_V (5.0f * 370.0f / (370.0f + 150.0f))
#endif
#ifndef TORQUE_GAIN_RESISTOR_OHM
#define TORQUE_GAIN_RESISTOR_OHM 1000.0f /* Target R22 setting in ohms. */
#endif
#ifndef TORQUE_SECOND_STAGE_GAIN
#define TORQUE_SECOND_STAGE_GAIN (1.0f+5110.0f/2200.0f) /* R69 open; R71 provides feedback. */
#endif
#ifndef TORQUE_ADC_REFERENCE_V
#define TORQUE_ADC_REFERENCE_V 3.3f
#endif
#ifndef TORQUE_DIRECTION
#define TORQUE_DIRECTION 1.0f
#endif
#ifndef TORQUE_ZERO_ADC_COUNTS
#define TORQUE_ZERO_ADC_COUNTS 2048.0f /* Replace with unloaded mean ADC count. */
#endif

/* After calibration, define TORQUE_CALIBRATED_NM_PER_COUNT here (or in the
 * build settings) to the signed measured slope T / (N_loaded - N_zero).
 * If undefined, Torque_Init calculates a nominal slope from the circuit.
 * The measured slope includes direction; TORQUE_DIRECTION only affects
 * the nominal calculation. */

/* Keil Watch: signed N.m/count, editable after Torque_Init; read every sample.
 * A Watch edit is temporary. Define TORQUE_CALIBRATED_NM_PER_COUNT to retain it
 * after rebuilding/reset. The default calculation includes both gain stages. */
extern volatile float torque_nm_per_count;

typedef struct {
    uint16_t raw_counts;
    float torque_nm;
} TorqueSample;

HAL_StatusTypeDef Torque_Init(void);
HAL_StatusTypeDef Torque_Read(TorqueSample *sample);

/* Set from an unloaded reading if available. Defaults to nominal midscale. */
HAL_StatusTypeDef Torque_SetZeroCounts(float counts);

#endif
