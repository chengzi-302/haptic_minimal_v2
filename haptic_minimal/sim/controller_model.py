"""Digital twin of Myproject/controller.c.

Line-for-line transcription of the firmware control law, so a control change
can be measured offline before it is written into C. The C file stays
authoritative: when this file and controller.c disagree, controller.c wins and
this file is wrong.

"integral" and "pi" provide historical comparisons. "trim" exercises the
bounded motion feedback and preserves the supervisory state machine.
"""

import math

# Fault bits, mirroring the ERR_* enum in controller.h.
ERR_CONFIG = 1
ERR_SENSOR = 2
ERR_LIMIT = 4
ERR_LINK = 8
ERR_SCHEDULE = 16
ERR_OUTPUT = 32
ERR_RX = 64
ERR_TX = 128

CT_STOPPED, CT_RUNNING, CT_FAULT = 0, 1, 2
MODE_OFF, MODE_INITIAL, MODE_FEEDBACK, MODE_LOCKED = 0, 1, 2, 3


class Config:
    """Mirrors CtConfig."""

    def __init__(self, **kw):
        self.commissioned = True
        self.torque_zero = 2048.0
        self.torque_nm_per_count = 0.187216
        self.torque_limit_nm = 55.0
        self.angle_zero_deg = 0.0
        self.angle_min_deg = -60.0
        self.angle_max_deg = 60.0
        self.angle_sign = 1
        self.torque_alpha = 0.2
        self.speed_alpha = 0.2
        self.speed_limit_dps = 180.0
        self.input_on_nm = 1.0
        self.input_off_nm = 0.5
        self.deadband_nm = 0.2
        self.still_dps = 3.0
        self.lock_slip_deg = 1.5
        self.creep_step_nm = 0.5
        self.creep_a = 0.05
        self.target_margin_nm = 0.5
        self.feedback_a_per_nm_s = 0.15
        self.initial_a = 0.1
        self.max_a = 0.8
        self.current_at_10v_a = 1.0
        self.max_target_nm = 10.0
        self.rise_a_s = 1.5
        self.fall_a_s = 2.0
        self.sample_timeout_ms = 50
        self.link_timeout_ms = 300
        self.max_step_ms = 20
        self.stall_ms = 1000
        # feedforward points: (torque_nm, duty)
        self.feedforward = [
            (0.0, 0.00), (2.0, 0.16), (4.0, 0.32),
            (6.0, 0.48), (8.0, 0.64), (10.0, 0.80),
        ]
        self.kp_a_per_nm = 0.05
        # Model-only starting values; the board limits come from fixture data.
        self.motion_trim_limit_a = 0.12
        self.motion_trim_band_nm = 1.5
        self.motion_deadband_nm = 0.2
        self.motion_kp_a_per_nm = 0.05
        self.motion_ki_a_per_nm_s = 0.15
        self.feedback_variant = "pi"
        for key, value in kw.items():
            setattr(self, key, value)


def _config_ok(k):
    values = [
        k.torque_zero, k.torque_nm_per_count, k.torque_limit_nm,
        k.angle_zero_deg, k.angle_min_deg, k.angle_max_deg, k.torque_alpha,
        k.speed_alpha, k.speed_limit_dps, k.input_on_nm, k.input_off_nm,
        k.deadband_nm, k.still_dps, k.target_margin_nm, k.feedback_a_per_nm_s,
        k.initial_a, k.max_a, k.current_at_10v_a, k.max_target_nm, k.rise_a_s,
        k.fall_a_s, k.motion_trim_limit_a, k.motion_trim_band_nm, k.motion_deadband_nm,
        k.motion_kp_a_per_nm, k.motion_ki_a_per_nm_s,
    ]
    if not all(math.isfinite(v) for v in values):
        return False
    return (
        k.commissioned
        and k.torque_nm_per_count != 0
        and k.torque_limit_nm > 0
        and k.angle_min_deg < k.angle_max_deg
        and k.angle_sign * k.angle_sign == 1
        and 0 < k.torque_alpha <= 1
        and 0 < k.speed_alpha <= 1
        and k.speed_limit_dps > 0
        and k.input_off_nm >= 0
        and k.input_on_nm > k.input_off_nm
        and k.deadband_nm > 0
        and 0 <= k.still_dps < k.speed_limit_dps
        and k.target_margin_nm > 0
        and k.feedback_a_per_nm_s > 0
        and k.initial_a >= 0
        and k.max_a > 0
        and k.initial_a <= k.max_a
        and k.current_at_10v_a >= k.max_a
        and k.max_target_nm > 0
        and k.max_target_nm <= k.torque_limit_nm
        and k.input_on_nm < k.max_target_nm
        and k.rise_a_s > 0
        and k.fall_a_s > 0
        and 0 < k.sample_timeout_ms <= 1000
        and 0 < k.link_timeout_ms <= 60000
        and 0 < k.max_step_ms <= 100
        and 0 < k.stall_ms <= 60000
        and (
            k.feedback_variant != "trim"
            or (0 < k.motion_trim_limit_a <= k.max_a
                and 0 <= k.motion_deadband_nm < k.motion_trim_band_nm
                and k.motion_kp_a_per_nm >= 0 and k.motion_ki_a_per_nm_s > 0
                and len(k.feedforward) >= 2)
        )
        and _feedforward_ok(k)
    )


def _feedforward_ok(k):
    points = k.feedforward
    count = len(points)
    if count == 0:
        return points is None or True
    if count < 2 or points[0][0] != 0 or points[0][1] != 0:
        return False
    for i in range(1, count):
        torque, duty = points[i]
        prev_torque, prev_duty = points[i - 1]
        if not (math.isfinite(torque) and math.isfinite(duty)):
            return False
        if torque <= prev_torque or duty <= prev_duty:
            return False
        if duty > k.max_a / k.current_at_10v_a:
            return False
    return points[count - 1][0] >= k.max_target_nm


def _feedforward_current(k, target_nm):
    points = k.feedforward
    for i in range(1, len(points)):
        if target_nm <= points[i][0]:
            low, high = points[i - 1], points[i]
            fraction = (target_nm - low[0]) / (high[0] - low[0])
            return (low[1] + fraction * (high[1] - low[1])) * k.current_at_10v_a
    return points[-1][1] * k.current_at_10v_a


def _clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


class Controller:
    """Port of the Controller struct plus ct_* entry points."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.state = CT_STOPPED
        self.mode = MODE_OFF
        self.faults = 0
        self.sample_ms = 0
        self.command_ms = 0
        self.step_ms = 0
        self.stall_since_ms = 0
        self.valid = False
        self.angle_ready = False
        self.clock_ready = False
        self.contact = False
        self.stall_timing = False
        self.locked = False
        self.locked_angle_deg = 0.0
        self.lock_ceiling_a = 0.0
        self.target_set = False
        self.output_ok = False
        self.torque_nm = 0.0
        self.angle_deg = 0.0
        self.speed_dps = 0.0
        self.previous_wrapped_deg = 0.0
        self.requested_nm = 0.0
        self.effective_nm = 0.0
        self.current_a = 0.0
        self.duty = 0.0
        self.trim_a = 0.0
        self.moving_sample = False
        self._reset_motion_trim()
        self.feedback_elapsed_ms = 0
        if not _config_ok(cfg):
            self.trip(ERR_CONFIG)

    # -- state transitions ------------------------------------------------
    def stop(self):
        self.mode = MODE_OFF
        self.target_set = False
        self.requested_nm = 0.0
        self.effective_nm = 0.0
        self.current_a = 0.0
        self.duty = 0.0
        self.locked = False
        self.stall_timing = False
        self.trim_a = 0.0
        self._reset_motion_trim()
        self.feedback_elapsed_ms = 0
        self.output_ok = False
        if self.state != CT_FAULT:
            self.state = CT_STOPPED

    def trip(self, fault):
        self.faults |= fault
        self.state = CT_FAULT
        self.stop()

    def fresh(self, now):
        return self.valid and (now - self.sample_ms) <= self.cfg.sample_timeout_ms

    # -- inputs -----------------------------------------------------------
    def sample(self, now, raw_counts, angle_word, ok):
        k = self.cfg
        feedback_elapsed = (now - self.sample_ms) if self.angle_ready else 0
        self.moving_sample = False
        if not ok:
            self.valid = False
            self.contact = False
            self.trip(ERR_SENSOR)
            return
        torque = (raw_counts - k.torque_zero) * k.torque_nm_per_count
        signed_angle = angle_word & 0x7FFF
        if signed_angle & 0x4000:
            signed_angle -= 32768
        wrapped = (signed_angle * 360.0 / 32768.0 - k.angle_zero_deg) * k.angle_sign
        wrapped = math.fmod(wrapped + 180, 360)
        if wrapped < 0:
            wrapped += 360
        wrapped -= 180
        if not math.isfinite(torque) or abs(torque) > k.torque_limit_nm:
            self.valid = False
            self.trip(ERR_LIMIT)
            return
        if self.angle_ready:
            elapsed = feedback_elapsed
            if not elapsed or elapsed > k.sample_timeout_ms or not self.valid:
                self.valid = False
                self.trip(ERR_SENSOR)
                return
            delta = wrapped - self.previous_wrapped_deg
            if delta > 180:
                delta -= 360
            if delta < -180:
                delta += 360
            speed = delta * 1000 / elapsed
            if abs(speed) > k.speed_limit_dps:
                self.valid = False
                self.trip(ERR_LIMIT)
                return
            self.angle_deg += delta
            self.moving_sample = abs(speed) > k.still_dps
            self.speed_dps += k.speed_alpha * (speed - self.speed_dps)
            self.torque_nm += k.torque_alpha * (torque - self.torque_nm)
        else:
            self.angle_deg = wrapped
            self.speed_dps = 0.0
            self.torque_nm = torque
            self.angle_ready = True
        self.previous_wrapped_deg = wrapped
        if not math.isfinite(self.angle_deg) or not (
            k.angle_min_deg <= self.angle_deg <= k.angle_max_deg
        ):
            self.valid = False
            self.trip(ERR_LIMIT)
            return
        self.sample_ms = now
        self.valid = True
        self.feedback_elapsed_ms = feedback_elapsed
        magnitude = abs(self.torque_nm)
        if magnitude >= k.input_on_nm:
            self.contact = True
        elif magnitude <= k.input_off_nm:
            self.contact = False

    def set_target(self, now, nm):
        k = self.cfg
        if self.state == CT_FAULT or not math.isfinite(nm) or nm < 0 or nm > k.max_target_nm:
            return False
        if self.state == CT_RUNNING and (now - self.command_ms) > k.link_timeout_ms:
            self.trip(ERR_LINK)
            return False
        if k.feedback_variant == "trim" and nm != self.requested_nm:
            self._reset_motion_trim()
            self.feedback_elapsed_ms = 0
        self.requested_nm = nm
        self.effective_nm = min(self.effective_nm, nm) if self.locked else nm
        self.target_set = True
        self.command_ms = now
        return True

    def start(self, now):
        k = self.cfg
        if (
            self.state != CT_STOPPED
            or not self.target_set
            or not self.fresh(now)
            or (now - self.command_ms) > k.link_timeout_ms
            or not self.output_ok
        ):
            return False
        self.state = CT_RUNNING
        self.mode = MODE_INITIAL
        self.current_a = 0.0
        self.stall_timing = False
        self.trim_a = 0.0
        self._reset_motion_trim()
        self.feedback_elapsed_ms = 0
        return True

    def clear(self, now):
        if (
            self.state != CT_FAULT
            or not _config_ok(self.cfg)
            or not self.fresh(now)
            or not self.output_ok
        ):
            return False
        self.faults = 0
        self.state = CT_STOPPED
        self.stop()
        return True

    # -- control law ------------------------------------------------------
    def _reset_motion_trim(self):
        self.motion_integral_a = 0.0
        self.motion_trim_a = 0.0

    def _feedback_current(self, error, sample_dt):
        k = self.cfg
        correction = 0.0
        if abs(error) > k.deadband_nm and not (self.locked and error > 0):
            correction = k.feedback_a_per_nm_s * error * sample_dt

        if k.feedback_variant == "integral":
            return self._feedback_integral(correction)
        if k.feedback_variant == "trim":
            return self._motion_tracking_current(error, correction, sample_dt)
        return self._feedback_pi(error, correction)

    def _feedback_integral(self, correction):
        """Exactly controller.c's feedback_current() today."""
        k = self.cfg
        if not k.feedforward:
            return self.current_a + correction

        base = _feedforward_current(k, self.effective_nm)
        self.trim_a = _clamp(self.trim_a, -base, k.max_a - base)
        requested = base + self.trim_a
        # Wait for a pending ramp in the same direction. If measured torque is
        # already too high, discard any pending upward ramp before reducing.
        if correction > 0 and requested <= self.current_a:
            self.trim_a = _clamp(self.trim_a + correction, -base, k.max_a - base)
        elif correction < 0 and requested >= self.current_a:
            self.trim_a = _clamp((self.current_a - base) + correction, -base, k.max_a - base)
        elif correction < -k.deadband_nm and requested > self.current_a:
            return self.current_a
        return base + self.trim_a

    def _feedback_pi(self, error, correction):
        """Candidate: P on the torque error plus conditional-integration I.

        Gate: while the shaft is static and the measured torque is below the
        setpoint, more brake torque cannot change the measurement — the player
        simply is not pushing that hard. Integrating there only winds the loop
        up, so the controller holds its feedforward value and lets the stall
        lock decide. When the torque is too high the actuator is effective
        again (less brake torque lowers the reading), so correction proceeds.
        """
        k = self.cfg
        base = _feedforward_current(k, self.effective_nm) if k.feedforward else 0.0
        moving = abs(self.speed_dps) > k.still_dps and (
            k.feedback_variant != "trim" or (self.moving_sample and not self.locked)
        )
        effective = moving or error < 0.0
        proportional = k.kp_a_per_nm * error if effective else 0.0

        candidate = base + proportional + self.trim_a + correction
        saturated_high = candidate >= k.max_a and correction > 0
        saturated_low = candidate <= 0.0 and correction < 0
        if effective and not (saturated_high or saturated_low):
            self.trim_a = _clamp(self.trim_a + correction, -base, k.max_a - base)
        return _clamp(base + proportional + self.trim_a, 0.0, k.max_a)

    def _motion_tracking_current(self, error, policy_delta, sample_dt):
        k = self.cfg
        rotating = not self.locked and self.moving_sample and abs(self.speed_dps) > k.still_dps
        if not rotating:
            self._reset_motion_trim()
            return self._feedback_pi(error, policy_delta)

        base = min(k.max_a, _feedforward_current(k, self.effective_nm))
        if abs(error) > k.motion_trim_band_nm:
            self._reset_motion_trim()
            if error < 0:
                return min(self.current_a, self._feedback_pi(error, policy_delta))
            self.trim_a = 0.0
            return base

        self.trim_a = 0.0
        lower = -min(k.motion_trim_limit_a, base)
        upper = min(k.motion_trim_limit_a, k.max_a - base)
        if sample_dt > 0:
            regulated_error = math.copysign(max(0.0, abs(error) - k.motion_deadband_nm), error)
            proportional = k.motion_kp_a_per_nm * regulated_error
            delta = k.motion_ki_a_per_nm_s * regulated_error * sample_dt
            trim = _clamp(proportional + self.motion_integral_a, lower, upper)
            requested = base + trim
            if (delta > 0 and trim < upper and self.current_a >= requested) or (
                delta < 0 and trim > lower and self.current_a <= requested
            ):
                room = upper - trim if delta > 0 else lower - trim
                self.motion_integral_a = _clamp(
                    self.motion_integral_a + _clamp(delta, min(0.0, room), max(0.0, room)),
                    lower, upper,
                )
            self.motion_trim_a = proportional + self.motion_integral_a
        self.motion_trim_a = _clamp(self.motion_trim_a, lower, upper)
        return base + self.motion_trim_a

    def step(self, now, output):
        k = self.cfg
        elapsed = (now - self.step_ms) if self.clock_ready else 0
        feedback_elapsed = self.feedback_elapsed_ms
        self.feedback_elapsed_ms = 0
        self.step_ms = now
        self.clock_ready = True
        self.output_ok = False

        if self.state == CT_RUNNING:
            if elapsed > k.max_step_ms:
                self.trip(ERR_SCHEDULE)
            elif not self.fresh(now):
                self.trip(ERR_SENSOR)
            elif (now - self.command_ms) > k.link_timeout_ms:
                self.trip(ERR_LINK)

        if self.state == CT_RUNNING:
            dt = elapsed / 1000.0
            wanted = self.current_a
            # A lock only holds while the opponent is actually held:
            #  - fast motion means the player broke through, so re-arm to the
            #    requested target;
            #  - slow creep means the brake is just short of the player, so
            #    grant a little more authority without giving the target up.
            # Angle is used rather than speed because encoder-quantised speed
            # is noise below still_dps, while position offset accumulates a
            # slow creep reliably.
            if self.locked:
                if abs(self.speed_dps) > k.still_dps:
                    self.locked = False
                    self.effective_nm = self.requested_nm
                    self.stall_timing = False
                elif abs(self.angle_deg - self.locked_angle_deg) > k.lock_slip_deg:
                    self.effective_nm = min(
                        self.requested_nm, self.effective_nm + k.creep_step_nm
                    )
                    self.lock_ceiling_a = min(k.max_a, self.lock_ceiling_a + k.creep_a)
                    self.locked_angle_deg = self.angle_deg
            error = self.effective_nm - abs(self.torque_nm)
            if self.effective_nm == 0:
                self.current_a = 0.0
                self.stall_timing = False
                self.mode = MODE_OFF
                self.trim_a = 0.0
                self._reset_motion_trim()
            else:
                if not self.contact:
                    wanted = k.initial_a
                    self.mode = MODE_INITIAL
                    self.stall_timing = False
                    self.trim_a = 0.0
                    self._reset_motion_trim()
                else:
                    stalled = error > k.deadband_nm and abs(self.speed_dps) <= k.still_dps
                    if stalled and not self.stall_timing:
                        self.stall_timing = True
                        self.stall_since_ms = self.sample_ms
                    elif not stalled:
                        self.stall_timing = False
                    if (
                        not self.locked
                        and stalled
                        and (self.sample_ms - self.stall_since_ms) >= k.stall_ms
                    ):
                        self.effective_nm = min(
                            self.requested_nm, abs(self.torque_nm) + k.target_margin_nm
                        )
                        self.locked = True
                        self.locked_angle_deg = self.angle_deg
                        self.lock_ceiling_a = self.current_a
                        error = self.effective_nm - abs(self.torque_nm)
                    self.mode = MODE_LOCKED if self.locked else MODE_FEEDBACK
                    wanted = self._feedback_current(error, feedback_elapsed / 1000.0)
                wanted = _clamp(wanted, 0.0, k.max_a)
                # While locked the brake holds exactly the authority it had when
                # the lock engaged; it may only decay, and only when the
                # measured torque is already above the effective target. Creep
                # bumps and re-arming are the only ways back up.
                if self.locked:
                    wanted = self.lock_ceiling_a if error >= 0 else min(wanted, self.current_a)
                self.current_a = _clamp(
                    wanted,
                    max(0.0, self.current_a - k.fall_a_s * dt),
                    min(k.max_a, self.current_a + k.rise_a_s * dt),
                )
            self.duty = self.current_a / k.current_at_10v_a
        else:
            self.current_a = 0.0
            self.duty = 0.0

        if output is None or not output(self.duty):
            self.trip(ERR_OUTPUT)
            if output is not None:
                output(0.0)
        else:
            self.output_ok = True
