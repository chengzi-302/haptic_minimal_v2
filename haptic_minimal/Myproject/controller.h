#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { CT_STOPPED, CT_RUNNING, CT_FAULT } CtState;
typedef enum { MODE_OFF, MODE_INITIAL, MODE_FEEDBACK, MODE_LOCKED } CtMode;
enum { ERR_CONFIG=1, ERR_SENSOR=2, ERR_LIMIT=4, ERR_LINK=8,
       ERR_SCHEDULE=16, ERR_OUTPUT=32, ERR_RX=64, ERR_TX=128 };
typedef struct {
    float torque_nm;
    float duty; /* Normalized PWM duty, 0..1. */
} CtFeedforwardPoint;
typedef struct {
    bool commissioned;
    float torque_zero, torque_nm_per_count, torque_limit_nm;
    float angle_zero_deg, angle_min_deg, angle_max_deg;
    int8_t angle_sign;
    float torque_alpha, speed_alpha, speed_limit_dps;
    float input_on_nm, input_off_nm, deadband_nm;
    float still_dps, target_margin_nm, feedback_a_per_nm_s;
    /* Proportional gain in A/N.m; 0 selects integral-only feedback. */
    float kp_a_per_nm;
    /* Motion trim is limited to this command-current delta and error band.
     * Both zero retain the original feedback law for offline comparisons. */
    float motion_trim_limit_a, motion_trim_band_nm, motion_deadband_nm;
    float motion_kp_a_per_nm, motion_ki_a_per_nm_s;
    /* A lock is kept only while the handle is held: a breakthrough re-arms to
     * the requested target, and slow creep grants authority in steps. */
    float lock_slip_deg, creep_step_nm, creep_a;
    float initial_a, max_a, current_at_10v_a, max_target_nm;
    float rise_a_s, fall_a_s;
    uint32_t sample_timeout_ms, link_timeout_ms, max_step_ms, stall_ms;
    /* Optional immutable calibration table. Storage must outlive Controller. */
    const CtFeedforwardPoint *feedforward;
    uint16_t feedforward_count;
} CtConfig;
typedef struct {
    CtConfig cfg;
    CtState state; CtMode mode;
    uint32_t faults, sample_ms, command_ms, step_ms, stall_since_ms;
    bool valid, angle_ready, clock_ready, contact, stall_timing, locked;
    bool target_set, output_ok;
    float torque_nm, angle_deg, speed_dps, previous_wrapped_deg;
    float requested_nm, effective_nm, current_a, duty;
    float trim_a;
    float motion_integral_a, motion_trim_a; /* Bounded trim before the global slew limit. */
    bool moving_sample; /* Latest unfiltered angular speed exceeds still_dps. */
    /* Authority frozen at the moment the lock engaged, and the angle it
     * engaged at, used to detect creep. */
    float lock_ceiling_a, locked_angle_deg;
    uint32_t feedback_elapsed_ms;
} Controller;
/* PWM callback accepts duty 0..1, commits output synchronously; false=failure.
 * API has a single main-loop owner. No control state modifications in ISRs. */
typedef bool (*CtWritePwm)(float duty);
void ct_init(Controller *c, const CtConfig *cfg);
bool ct_fresh(const Controller *c, uint32_t now);
void ct_sample(Controller *c, uint32_t now, int32_t raw_torque,
               uint16_t tle_angle_word, bool validated);
bool ct_set_target(Controller *c, uint32_t now, float nm);
bool ct_start(Controller *c, uint32_t now);
void ct_stop(Controller *c);
void ct_trip(Controller *c, uint32_t fault);
bool ct_clear(Controller *c, uint32_t now);
/* Only after the operator/board has verified the mechanical angle reference. */
bool ct_reestablish_reference(Controller *c);
void ct_step(Controller *c, uint32_t now, CtWritePwm write_pwm);
#endif
