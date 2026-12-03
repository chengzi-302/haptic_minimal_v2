import unittest

from controller_model import CT_FAULT, MODE_LOCKED, Config, Controller
from plant import PlantParams
from run import SCENARIOS, run_scenario


class MotionTrimTest(unittest.TestCase):
    def start(self, target=5.0, **config):
        opts = dict(feedback_variant="trim", torque_nm_per_count=0.01, torque_alpha=1.0,
                    rise_a_s=40.0, fall_a_s=40.0)
        opts.update(config)
        self.ctrl = Controller(Config(**opts))
        self.now = 0
        self.angle = 0
        self.ctrl.sample(0, 2048, 0, True)
        self.ctrl.step(0, self.output)
        self.assertTrue(self.ctrl.set_target(0, target))
        self.assertTrue(self.ctrl.start(0))

    def output(self, duty):
        self.last_duty = duty
        return True

    def sample(self, torque, *, move=True, target=None):
        self.now += 5
        self.angle += 8 if move else 0
        if target is not None:
            self.assertTrue(self.ctrl.set_target(self.now, target))
        self.ctrl.sample(self.now, 2048 + round(torque / 0.01), self.angle, True)
        self.ctrl.step(self.now, self.output)

    def test_small_error_adjusts_duty_in_both_directions(self):
        for torque, sign in ((4.4, 1), (5.6, -1)):
            with self.subTest(torque=torque):
                self.start()
                for _ in range(12):
                    self.sample(torque, target=5.0)
                self.assertGreater(sign * (self.last_duty - 0.4), 0)
                self.assertLessEqual(abs(self.ctrl.motion_trim_a), self.ctrl.cfg.motion_trim_limit_a)
                integral = self.ctrl.motion_integral_a
                self.ctrl.step(self.now + 1, self.output)
                self.assertEqual(self.ctrl.motion_integral_a, integral)
                self.assertTrue(self.ctrl.set_target(self.now + 1, 5.0))
                self.assertEqual(self.ctrl.motion_integral_a, integral)
                self.assertTrue(self.ctrl.set_target(self.now + 1, 6.0))
                self.assertEqual(self.ctrl.motion_trim_a, 0)
                self.assertEqual(self.ctrl.motion_integral_a, 0)

    def test_static_sample_freezes_trim_before_filtered_speed_decays(self):
        self.start(stall_ms=20)
        for _ in range(12):
            self.sample(4.4)
        self.assertGreater(self.ctrl.motion_trim_a, 0)
        self.sample(4.4, move=False)
        self.assertGreater(self.ctrl.speed_dps, self.ctrl.cfg.still_dps)
        self.assertEqual(self.ctrl.motion_trim_a, 0)
        self.assertEqual(self.ctrl.trim_a, 0)
        for _ in range(20):
            self.sample(4.4, move=False, target=5.0)
        self.assertEqual(self.ctrl.mode, MODE_LOCKED)
        self.assertEqual(self.ctrl.motion_trim_a, 0)
        self.sample(4.4, move=True)
        self.assertFalse(self.ctrl.locked)
        self.assertEqual(self.ctrl.effective_nm, 5.0)

    def test_large_error_and_saturation(self):
        self.start()
        for _ in range(12):
            self.sample(3.0)
        self.assertAlmostEqual(self.last_duty, 0.4)
        self.assertEqual(self.ctrl.motion_trim_a, 0)
        self.sample(7.0)
        self.assertLessEqual(self.last_duty, 0.4)
        self.assertEqual(self.ctrl.motion_trim_a, 0)

        self.start(target=10.0)
        for _ in range(12):
            self.sample(9.5)
        self.assertAlmostEqual(self.last_duty, 0.8)
        self.assertEqual(self.ctrl.motion_integral_a, 0)
        self.assertEqual(self.ctrl.motion_trim_a, 0)
        self.ctrl.sample(self.now + 5, 0, self.angle, False)
        self.ctrl.step(self.now + 5, self.output)
        self.assertEqual(self.ctrl.state, CT_FAULT)
        self.assertEqual(self.last_duty, 0)

    def test_stable_rotation_reduces_small_feedforward_error(self):
        scenario = next(sc for sc in SCENARIOS if sc["name"] == "track")
        plant = PlantParams(curve_scale=0.92)
        _, base = run_scenario(scenario, Config(feedback_variant="trim",
                               motion_ki_a_per_nm_s=1e-10, motion_kp_a_per_nm=0),
                               plant_params=plant)
        _, active = run_scenario(scenario, Config(feedback_variant="trim"),
                                 plant_params=plant)
        self.assertFalse(active["tripped"])
        self.assertLess(active["steady_error"], base["steady_error"])


if __name__ == "__main__":
    unittest.main()
