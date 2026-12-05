#ifndef HAPTIC_CONFIG_H
#define HAPTIC_CONFIG_H

#include "controller.h"

/* USART1 sends torque and angle on PB6/TX. USART3 control uses PB10/TX and PB11/RX. */
#define HAPTIC_ENABLE_SENSOR_STREAM 1
/* Pace 20-byte frames at 50 Hz (1000 B/s) to prevent BLE UART buffer overflow. */
#define HAPTIC_SENSOR_STREAM_PERIOD_MS 20U
#define HAPTIC_ENABLE_USART3 0
#define HAPTIC_ENABLE_TORQUE_STREAM 1
#define HAPTIC_COMMISSIONED 0

/* Start the bench firmware at the unloaded home position. */
#define HAPTIC_TORQUE_AUTO_ZERO 1
#define HAPTIC_TORQUE_TARE_EXCURSION_DEG 5.0f
#define HAPTIC_TORQUE_TARE_HOME_BAND_DEG 0.5f
#define HAPTIC_TORQUE_TARE_RETURN_SETTLE_MS 1000U
/* Peak-to-peak stability and maximum shift from both established zeros. */
#define HAPTIC_TORQUE_TARE_MAX_SPAN_COUNTS 8U
#define HAPTIC_TORQUE_TARE_MAX_SHIFT_COUNTS 16.0f

/* Manual PWM signal check with brake power disconnected. Set to 0 to disable. */
#define HAPTIC_BENCH_PWM_MAX_PERMILLE 1000
/* Remote manual PWM is available only in the bench build. */
#define HAPTIC_ENABLE_SCOPE_PWM (HAPTIC_ENABLE_SENSOR_STREAM && HAPTIC_BENCH_PWM_MAX_PERMILLE)
#define HAPTIC_SCOPE_PWM_TIMEOUT_MS 500U

#if HAPTIC_COMMISSIONED && (!HAPTIC_ENABLE_USART3 || HAPTIC_BENCH_PWM_MAX_PERMILLE)
#error Commissioned control requires USART3 and excludes manual calibration PWM.
#endif
#if HAPTIC_ENABLE_USART3 && HAPTIC_BENCH_PWM_MAX_PERMILLE
#error The fixture PWM build excludes serial control.
#endif
#if HAPTIC_ENABLE_USART3 && HAPTIC_ENABLE_TORQUE_STREAM
#error Select either USART3 command control or the torque stream.
#endif
#if HAPTIC_BENCH_PWM_MAX_PERMILLE > 1000
#error Invalid manual PWM cap.
#endif

#define HAPTIC_SAMPLE_MS 5U
#if HAPTIC_ENABLE_SENSOR_STREAM
#define HAPTIC_ACQUISITION_MS 1U
#else
#define HAPTIC_ACQUISITION_MS HAPTIC_SAMPLE_MS
#endif
#define HAPTIC_TELEMETRY_MS 20U
/* Replace the rail-only checks with measured valid ADC bounds during calibration. */
#define HAPTIC_ADC_MIN_COUNT 1U
#define HAPTIC_ADC_MAX_COUNT 4094U

/* Append measured {shaft torque N.m, normalized PWM duty} points in ascending order. */
static const CtFeedforwardPoint brake_curve[] = {
    {0.0f, 0.0f}
};

/* Zero-valued limits and scale factors below are missing commissioning values. */
static const CtConfig haptic_config = {
    .commissioned = HAPTIC_COMMISSIONED != 0,
    .torque_zero = 0.0f,
    .torque_nm_per_count = 0.0f,
    .torque_limit_nm = 0.0f,
    .angle_zero_deg = 0.0f,
    .angle_min_deg = 0.0f,
    .angle_max_deg = 0.0f,
    .angle_sign = 1,
    .torque_alpha = 0.2f,
    .speed_alpha = 0.2f,
    .speed_limit_dps = 0.0f,
    .input_on_nm = 0.0f,
    .input_off_nm = 0.0f,
    .deadband_nm = 0.0f,
    .still_dps = 0.0f,
    .target_margin_nm = 0.0f,
    .feedback_a_per_nm_s = 0.0f,
    /* Simulation-tuned starting point; re-check on the bench before enabling. */
    .kp_a_per_nm = 0.05f,
    /* Set these from fixture data before enabling commissioned control. */
    .motion_trim_limit_a = 0.0f,
    .motion_trim_band_nm = 0.0f,
    .motion_deadband_nm = 0.0f,
    .motion_kp_a_per_nm = 0.0f,
    .motion_ki_a_per_nm_s = 0.0f,
    .lock_slip_deg = 1.5f,
    .creep_step_nm = 0.5f,
    .creep_a = 0.05f,
    .initial_a = 0.0f,
    .max_a = 0.0f,
    .current_at_10v_a = 0.0f,
    .max_target_nm = 0.0f,
    .rise_a_s = 0.0f,
    .fall_a_s = 0.0f,
    .sample_timeout_ms = 50,
    .link_timeout_ms = 300,
    .max_step_ms = 20,
    .stall_ms = 1000,
    .feedforward = brake_curve,
    .feedforward_count = sizeof(brake_curve) / sizeof(brake_curve[0])
};
#endif
