import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np


MODULE_PATH = Path(__file__).parents[1] / "examples" / "g1_mujoco_march_controller.py"
SPEC = importlib.util.spec_from_file_location("g1_mujoco_march_controller", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class DesiredPostureTest(unittest.TestCase):
    def test_neutral_phase_is_standing_posture(self):
        target = MODULE.desired_posture(0.0, 1.0)
        np.testing.assert_allclose(target, MODULE.STAND_POSTURE)

    def test_left_and_right_legs_lift_on_opposite_half_cycles(self):
        left = MODULE.desired_posture(0.25, 1.0)
        right = MODULE.desired_posture(0.75, 1.0)

        self.assertGreater(left[3], MODULE.STAND_POSTURE[3])
        self.assertEqual(left[9], MODULE.STAND_POSTURE[9])
        self.assertGreater(right[9], MODULE.STAND_POSTURE[9])
        self.assertEqual(right[3], MODULE.STAND_POSTURE[3])

    def test_trajectory_is_continuous_at_cycle_boundary(self):
        before = MODULE.desired_posture(1.0 - 1e-7, 1.0)
        after = MODULE.desired_posture(1.0 + 1e-7, 1.0)
        self.assertLess(np.max(np.abs(before - after)), 1e-5)

    def test_targets_stay_inside_model_joint_limits(self):
        samples = [MODULE.desired_posture(i / 1000.0, 1.0) for i in range(1001)]
        targets = np.stack(samples)
        self.assertTrue(np.isfinite(targets).all())
        self.assertLessEqual(targets[:, 3].max(), math.radians(165))
        self.assertLessEqual(targets[:, 9].max(), math.radians(165))


if __name__ == "__main__":
    unittest.main()
