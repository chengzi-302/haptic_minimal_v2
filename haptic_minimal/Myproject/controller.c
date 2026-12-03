#include "controller.h"
#include <math.h>
#include <string.h>
static float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static bool feedforward_ok(const CtConfig *cfg) {
    const CtFeedforwardPoint *points=cfg->feedforward;
    unsigned count=cfg->feedforward_count;
    if (!count) return points==NULL;
    if (!points || count<2 || points[0].torque_nm!=0 || points[0].duty!=0)
        return false;
    for (unsigned i=1;i<count;++i) {
        if (!isfinite(points[i].torque_nm) || !isfinite(points[i].duty) ||
            points[i].torque_nm<=points[i-1].torque_nm ||
            points[i].duty<=points[i-1].duty ||
            points[i].duty>cfg->max_a/cfg->current_at_10v_a)
            return false;
    }
    return points[count-1].torque_nm>=cfg->max_target_nm;
}

/* Convert the measured PWM baseline into the controller's command-current units. */
static float feedforward_current(const CtConfig *cfg,float target_nm) {
    const CtFeedforwardPoint *points=cfg->feedforward;
    for (unsigned i=1;i<cfg->feedforward_count;++i) {
        if (target_nm<=points[i].torque_nm) {
            const CtFeedforwardPoint low=points[i-1], high=points[i];
            float fraction=(target_nm-low.torque_nm)/(high.torque_nm-low.torque_nm);
            return (low.duty+fraction*(high.duty-low.duty))*cfg->current_at_10v_a;
        }
    }
    return points[cfg->feedforward_count-1].duty*cfg->current_at_10v_a;
}

static bool config_ok(const CtConfig *k) {
    const float values[]={k->torque_zero,k->torque_nm_per_count,k->torque_limit_nm,
        k->angle_zero_deg,k->angle_min_deg,k->angle_max_deg,k->torque_alpha,
        k->speed_alpha,k->speed_limit_dps,k->input_on_nm,k->input_off_nm,
        k->deadband_nm,k->still_dps,k->target_margin_nm,k->feedback_a_per_nm_s,
        k->kp_a_per_nm,k->motion_trim_limit_a,k->motion_trim_band_nm,k->motion_deadband_nm,
        k->motion_kp_a_per_nm,k->motion_ki_a_per_nm_s,
        k->lock_slip_deg,k->creep_step_nm,k->creep_a,
        k->initial_a,k->max_a,k->current_at_10v_a,k->max_target_nm,k->rise_a_s,k->fall_a_s};
    for (unsigned i=0;i<sizeof(values)/sizeof(values[0]);++i)
        if (!isfinite(values[i])) return false;
    return k->commissioned && k->torque_nm_per_count!=0 && k->torque_limit_nm>0 &&
        k->angle_min_deg<k->angle_max_deg && k->angle_sign*k->angle_sign==1 &&
        k->torque_alpha>0 && k->torque_alpha<=1 && k->speed_alpha>0 && k->speed_alpha<=1 &&
        k->speed_limit_dps>0 && k->input_off_nm>=0 && k->input_on_nm>k->input_off_nm &&
        k->deadband_nm>0 && k->still_dps>=0 && k->still_dps<k->speed_limit_dps &&
        k->target_margin_nm>0 && k->feedback_a_per_nm_s>0 && k->kp_a_per_nm>=0 &&
        k->lock_slip_deg>0 && k->creep_step_nm>=0 && k->creep_a>=0 &&
        k->initial_a>=0 &&
        k->max_a>0 && k->initial_a<=k->max_a && k->current_at_10v_a>=k->max_a &&
        ((k->motion_trim_limit_a==0 && k->motion_trim_band_nm==0) ||
         (k->motion_trim_limit_a>0 && k->motion_trim_limit_a<=k->max_a &&
          k->motion_deadband_nm>=0 && k->motion_trim_band_nm>k->motion_deadband_nm &&
          k->motion_kp_a_per_nm>=0 && k->motion_ki_a_per_nm_s>0 &&
          k->feedforward_count>=2)) &&
        k->max_target_nm>0 && k->max_target_nm<=k->torque_limit_nm &&
        k->input_on_nm<k->max_target_nm && k->rise_a_s>0 && k->fall_a_s>0 &&
        k->sample_timeout_ms>0 && k->sample_timeout_ms<=1000 &&
        k->link_timeout_ms>0 && k->link_timeout_ms<=60000 &&
        k->max_step_ms>0 && k->max_step_ms<=100 && k->stall_ms>0 && k->stall_ms<=60000 &&
        feedforward_ok(k);
}
static void reset_motion_trim(Controller *c) {
    c->motion_integral_a=0.0f;
    c->motion_trim_a=0.0f;
}

void ct_stop(Controller *c) {
    c->mode=MODE_OFF; c->target_set=false; c->requested_nm=0; c->effective_nm=0;
    c->current_a=0; c->duty=0; c->locked=false; c->stall_timing=false;
    c->trim_a=0; c->feedback_elapsed_ms=0;
    reset_motion_trim(c);
    c->output_ok=false;
    if (c->state!=CT_FAULT) c->state=CT_STOPPED;
}
void ct_trip(Controller *c,uint32_t fault) {
    c->faults|=fault; c->state=CT_FAULT; ct_stop(c);
}
void ct_init(Controller *c,const CtConfig *cfg) {
    memset(c,0,sizeof(*c)); c->cfg=*cfg;
    if (!config_ok(cfg)) ct_trip(c,ERR_CONFIG);
}
bool ct_fresh(const Controller *c,uint32_t now) {
    return c->valid && (uint32_t)(now-c->sample_ms)<=c->cfg.sample_timeout_ms;
}
void ct_sample(Controller *c,uint32_t now,int32_t raw,uint16_t word,bool ok) {
    uint32_t feedback_elapsed=c->angle_ready ? (uint32_t)(now-c->sample_ms) : 0;
    c->moving_sample=false;
    if (!ok) { c->valid=false; c->contact=false; ct_trip(c,ERR_SENSOR); return; }
    float torque=((float)raw-c->cfg.torque_zero)*c->cfg.torque_nm_per_count;
    int32_t signed_angle=word & 0x7fff;
    if (signed_angle & 0x4000) signed_angle-=32768;
    float wrapped=((float)signed_angle*360.0f/32768.0f-c->cfg.angle_zero_deg)*c->cfg.angle_sign;
    wrapped=fmodf(wrapped+180,360); if (wrapped<0) wrapped+=360; wrapped-=180;
    if (!isfinite(torque) || fabsf(torque)>c->cfg.torque_limit_nm) {
        c->valid=false; ct_trip(c,ERR_LIMIT); return;
    }
    if (c->angle_ready) {
        uint32_t elapsed=feedback_elapsed;
        if (!elapsed || elapsed>c->cfg.sample_timeout_ms || !c->valid) {
            /* Lost angle continuity requires a verified reference/reinitialization. */
            c->valid=false; ct_trip(c,ERR_SENSOR); return;
        }
        float delta=wrapped-c->previous_wrapped_deg;
        if (delta>180) delta-=360;
        if (delta< -180) delta+=360;
        float speed=delta*1000/(float)elapsed;
        if (fabsf(speed)>c->cfg.speed_limit_dps) {
            c->valid=false; ct_trip(c,ERR_LIMIT); return;
        }
        c->angle_deg+=delta;
        c->moving_sample=fabsf(speed)>c->cfg.still_dps;
        c->speed_dps+=c->cfg.speed_alpha*(speed-c->speed_dps);
        c->torque_nm+=c->cfg.torque_alpha*(torque-c->torque_nm);
    } else {
        c->angle_deg=wrapped; c->speed_dps=0; c->torque_nm=torque; c->angle_ready=true;
    }
    c->previous_wrapped_deg=wrapped;
    if (!isfinite(c->angle_deg) || c->angle_deg<c->cfg.angle_min_deg || c->angle_deg>c->cfg.angle_max_deg) {
        c->valid=false; ct_trip(c,ERR_LIMIT); return;
    }
    c->sample_ms=now; c->valid=true;
    c->feedback_elapsed_ms=feedback_elapsed;
    float magnitude=fabsf(c->torque_nm);
    if (magnitude>=c->cfg.input_on_nm) c->contact=true;
    else if (magnitude<=c->cfg.input_off_nm) c->contact=false;
}
bool ct_set_target(Controller *c,uint32_t now,float nm) {
    if (c->state==CT_FAULT || !isfinite(nm) || nm<0 || nm>c->cfg.max_target_nm) return false;
    if (c->state==CT_RUNNING && (uint32_t)(now-c->command_ms)>c->cfg.link_timeout_ms) {
        ct_trip(c,ERR_LINK); return false;
    }
    if (c->cfg.motion_trim_limit_a>0.0f && nm!=c->requested_nm) {
        reset_motion_trim(c);
        c->feedback_elapsed_ms=0; /* The first correction uses a new sample. */
    }
    c->requested_nm=nm;
    c->effective_nm=c->locked ? fminf(c->effective_nm,nm) : nm;
    c->target_set=true; c->command_ms=now; return true;
}
bool ct_start(Controller *c,uint32_t now) {
    if (c->state!=CT_STOPPED || !c->target_set || !ct_fresh(c,now) ||
        (uint32_t)(now-c->command_ms)>c->cfg.link_timeout_ms || !c->output_ok) return false;
    c->state=CT_RUNNING; c->mode=MODE_INITIAL; c->current_a=0;
    reset_motion_trim(c);
    c->stall_timing=false; c->trim_a=0; c->feedback_elapsed_ms=0; return true;
}
bool ct_clear(Controller *c,uint32_t now) {
    if (c->state!=CT_FAULT || !config_ok(&c->cfg) || !ct_fresh(c,now) || !c->output_ok) return false;
    c->faults=0; c->state=CT_STOPPED; ct_stop(c); return true;
}
bool ct_reestablish_reference(Controller *c) {
    if (c->state==CT_RUNNING || !c->output_ok || c->duty!=0) return false;
    c->angle_ready=false; c->valid=false; c->contact=false;
    c->stall_timing=false; return true;
}

static float policy_feedback_current(Controller *c,float error,float sample_dt) {
    const CtConfig *k=&c->cfg;
    float base=k->feedforward_count?feedforward_current(k,c->effective_nm):0.0f;
    /* While the handle is static and the measured torque is below the effective
     * target, more brake current cannot change the reading: the player simply
     * is not pushing that hard. Hold the feedforward value instead of winding
     * the integrator up. When the torque is already too high the actuator is
     * effective again, because less current lowers the reading. */
    bool moving=fabsf(c->speed_dps)>k->still_dps &&
        (k->motion_trim_limit_a==0.0f || (c->moving_sample && !c->locked));
    bool effective=moving || error<0.0f;
    float proportional=effective?k->kp_a_per_nm*error:0.0f;
    float correction=0.0f;
    if (fabsf(error)>k->deadband_nm && !(c->locked && error>0.0f))
        correction=k->feedback_a_per_nm_s*error*sample_dt;

    float candidate=base+proportional+c->trim_a+correction;
    bool at_max=candidate>=k->max_a && correction>0.0f;
    bool at_min=candidate<=0.0f && correction<0.0f;
    if (effective && !at_max && !at_min)
        c->trim_a=clamp(c->trim_a+correction,-base,k->max_a-base);
    return clamp(base+proportional+c->trim_a,0.0f,k->max_a);
}

static float motion_tracking_current(Controller *c,float error,float sample_dt) {
    const CtConfig *k=&c->cfg;
    bool rotating=!c->locked && c->moving_sample && fabsf(c->speed_dps)>k->still_dps;
    if (k->motion_trim_limit_a==0.0f || !rotating) {
        reset_motion_trim(c);
        return policy_feedback_current(c,error,sample_dt);
    }

    float base=fminf(k->max_a,feedforward_current(k,c->effective_nm));
    if (fabsf(error)>k->motion_trim_band_nm) {
        reset_motion_trim(c);
        /* The supervisory relief remains available for large excess torque. */
        if (error<0.0f)
            return fminf(c->current_a,policy_feedback_current(c,error,sample_dt));
        c->trim_a=0.0f;
        return base;
    }

    c->trim_a=0.0f;
    float lower=-fminf(k->motion_trim_limit_a,base);
    float upper=fminf(k->motion_trim_limit_a,k->max_a-base);
    if (sample_dt>0.0f) {
        float regulated_error=copysignf(fmaxf(0.0f,fabsf(error)-k->motion_deadband_nm),error);
        float proportional=k->motion_kp_a_per_nm*regulated_error;
        float delta=k->motion_ki_a_per_nm_s*regulated_error*sample_dt;
        float trim=clamp(proportional+c->motion_integral_a,lower,upper);
        float requested=base+trim;
        /* Hold the integrator while output is saturated or slewing in the
         * requested direction. Clamp the last increment to the available room. */
        if ((delta>0.0f && trim<upper && c->current_a>=requested) ||
            (delta<0.0f && trim>lower && c->current_a<=requested)) {
            float room=delta>0.0f ? upper-trim : lower-trim;
            c->motion_integral_a=clamp(c->motion_integral_a+
                clamp(delta,fminf(0.0f,room),fmaxf(0.0f,room)),lower,upper);
        }
        c->motion_trim_a=proportional+c->motion_integral_a;
    }
    c->motion_trim_a=clamp(c->motion_trim_a,lower,upper);
    return base+c->motion_trim_a;
}

void ct_step(Controller *c,uint32_t now,CtWritePwm output) {
    uint32_t elapsed=c->clock_ready ? (uint32_t)(now-c->step_ms) : 0;
    uint32_t feedback_elapsed=c->feedback_elapsed_ms;
    c->feedback_elapsed_ms=0;
    c->step_ms=now; c->clock_ready=true; c->output_ok=false;
    if (c->state==CT_RUNNING) {
        if (elapsed>c->cfg.max_step_ms) ct_trip(c,ERR_SCHEDULE);
        else if (!ct_fresh(c,now)) ct_trip(c,ERR_SENSOR);
        else if ((uint32_t)(now-c->command_ms)>c->cfg.link_timeout_ms) ct_trip(c,ERR_LINK);
    }
    if (c->state==CT_RUNNING) {
        float dt=(float)elapsed/1000, wanted=c->current_a;
        if (c->locked) {
            if (fabsf(c->speed_dps)>c->cfg.still_dps) {
                /* Real breakthrough: re-arm to the requested target. */
                c->locked=false; c->effective_nm=c->requested_nm; c->stall_timing=false;
            } else if (fabsf(c->angle_deg-c->locked_angle_deg)>c->cfg.lock_slip_deg) {
                /* Slow creep: the brake is just short, so grant authority in
                 * steps instead of giving the target up. */
                c->effective_nm=fminf(c->requested_nm,c->effective_nm+c->cfg.creep_step_nm);
                c->lock_ceiling_a=fminf(c->cfg.max_a,c->lock_ceiling_a+c->cfg.creep_a);
                c->locked_angle_deg=c->angle_deg;
            }
        }
        float error=c->effective_nm-fabsf(c->torque_nm);
        if (c->effective_nm==0) {
            c->current_a=0; c->stall_timing=false; c->mode=MODE_OFF;
            c->trim_a=0;
            reset_motion_trim(c);
        } else {
            if (!c->contact) {
                wanted=c->cfg.initial_a; c->mode=MODE_INITIAL; c->stall_timing=false;
                c->trim_a=0;
                reset_motion_trim(c);
            } else {
                bool stalled=error>c->cfg.deadband_nm && fabsf(c->speed_dps)<=c->cfg.still_dps;
                if (stalled && !c->stall_timing) { c->stall_timing=true; c->stall_since_ms=c->sample_ms; }
                else if (!stalled) c->stall_timing=false;
                if (!c->locked && stalled && (uint32_t)(c->sample_ms-c->stall_since_ms)>=c->cfg.stall_ms) {
                    c->effective_nm=fminf(c->requested_nm,fabsf(c->torque_nm)+c->cfg.target_margin_nm);
                    c->locked=true;
                    c->locked_angle_deg=c->angle_deg;
                    c->lock_ceiling_a=c->current_a;
                    error=c->effective_nm-fabsf(c->torque_nm);
                }
                c->mode=c->locked ? MODE_LOCKED : MODE_FEEDBACK;
                wanted=motion_tracking_current(c,error,(float)feedback_elapsed/1000);
            }
            wanted=clamp(wanted,0,c->cfg.max_a);
            /* While locked the brake holds exactly the authority it had when
             * the lock engaged, and may only decay when the measured torque is
             * already above the effective target. */
            if (c->locked)
                wanted= error>=0.0f ? c->lock_ceiling_a : fminf(wanted,c->current_a);
            c->current_a=clamp(wanted,fmaxf(0,c->current_a-c->cfg.fall_a_s*dt),
                              fminf(c->cfg.max_a,c->current_a+c->cfg.rise_a_s*dt));
        }
        c->duty=c->current_a/c->cfg.current_at_10v_a;
    } else { c->current_a=0; c->duty=0; }
    if (!output || !output(c->duty)) {
        ct_trip(c,ERR_OUTPUT); if (output) (void)output(0);
    } else c->output_ok=true;
}
