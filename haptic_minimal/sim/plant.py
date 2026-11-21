"""Bench-plant model for offline tuning of the controller.

Chain: normalized duty -> coil current (first-order lag) -> magnetic powder
brake torque (linear region, then saturation) -> interaction with the player.

The player is modelled as a torque source. Below the brake torque the shaft
holds still and the load cell reads the player's torque; above it the powder
brake slips and the handle rotates at a speed proportional to the excess
torque. That is the quasi-static behaviour of a slipping powder clutch driven
by a human arm, and it avoids the inertia run-away a rigid J*alpha model
produces for a hand-held handle.

Every number is a placeholder: fill in the brake nameplate curve and the
measured torque scale once the bench data exists.
"""

import math


class PlantParams:
    def __init__(self, **kw):
        self.supply_v = 10.0           # excitation at duty = 1
        self.coil_ohm = 10.0           # 1 A at full duty
        self.coil_tau_s = 0.040        # electrical lag
        self.torque_per_amp_nm = 12.5  # linear region, nominal
        self.torque_max_nm = 14.0      # saturation
        # Reality differs from the feedforward table the firmware carries:
        # a 10 % low transfer, a small excitation dead band and torque ripple.
        self.curve_scale = 0.90
        self.deadband_a = 0.02
        self.ripple_nm = 0.15
        self.slip_deg_per_nm_s = 2.0   # how fast the handle moves when overwon
        self.speed_tau_s = 0.080       # slip-speed lag
        self.angle_start_deg = 0.0
        for key, value in kw.items():
            setattr(self, key, value)


class Plant:
    def __init__(self, k=None):
        self.k = k or PlantParams()
        self.duty = 0.0
        self.current_a = 0.0
        self.brake_nm = 0.0
        self.torque_nm = 0.0
        self.angle_deg = self.k.angle_start_deg
        self.speed_dps = 0.0
        self.slipping = False

    def step(self, duty, player_nm, dt):
        k = self.k
        duty = min(max(duty, 0.0), 1.0)
        self.duty = duty

        target_a = duty * k.supply_v / k.coil_ohm
        alpha = 1.0 - math.exp(-dt / k.coil_tau_s) if k.coil_tau_s > 1e-6 else 1.0
        self.current_a += alpha * (target_a - self.current_a)

        # Magnetisation dead band, transfer error and a little ripple, so the
        # firmware's feedforward table is never exactly right.
        effective_a = max(0.0, self.current_a - k.deadband_a) * k.curve_scale
        raw_nm = k.torque_per_amp_nm * effective_a
        if raw_nm > 1e-6:
            raw_nm += k.ripple_nm * math.sin(self.angle_deg * 0.35)
        self.brake_nm = min(raw_nm, k.torque_max_nm)

        magnitude = abs(player_nm)
        beta = 1.0 - math.exp(-dt / k.speed_tau_s) if k.speed_tau_s > 1e-6 else 1.0

        if magnitude <= self.brake_nm:
            # Static hold: no rotation, the sensor reads the player's torque.
            self.slipping = False
            self.torque_nm = player_nm
            self.speed_dps += beta * (0.0 - self.speed_dps)
            self.angle_deg += self.speed_dps * dt
            return

        # The player overwins the brake: the clutch slips and the handle runs
        # at a speed proportional to the excess torque.
        self.slipping = True
        direction = 1.0 if player_nm >= 0.0 else -1.0
        target_speed = direction * (magnitude - self.brake_nm) * k.slip_deg_per_nm_s
        self.speed_dps += beta * (target_speed - self.speed_dps)
        self.angle_deg += self.speed_dps * dt
        self.torque_nm = direction * self.brake_nm
