from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from fixed_tip_motion import plan_fixed_tip_motion
from inverse_kinematics import inverse_kinematics
from kinematics import forward_kinematics


class FixedTipTests(unittest.TestCase):
    def test_inverse_preserves_locked_gripper(self):
        target = forward_kinematics([20, -30, 40, 10, 60, 20], unit="mm")
        result = inverse_kinematics(target, unit="mm", fixed_angles={6: 20})
        self.assertTrue(result["success"])
        self.assertAlmostEqual(result["angles_deg"][5], 20)
        self.assertLessEqual(np.linalg.norm(np.asarray(forward_kinematics(result["angles_deg"], unit="mm")) - target), 1)

    def test_all_locked_joints_cannot_move_to_another_point(self):
        result = inverse_kinematics([100, 50, 350], unit="mm", restarts=0,
                                   fixed_angles={number: 0 for number in range(1, 7)})
        self.assertFalse(result["success"])
        self.assertEqual(result["angles_deg"], [0] * 6)

    def test_fixed_tip_path_and_between_frame_positions(self):
        start = inverse_kinematics([100, 50, 350], unit="mm", fixed_angles={6: 0})["angles_deg"]
        result = plan_fixed_tip_motion(start)
        self.assertTrue(result["available"])
        frames = np.asarray(result["frames"])
        np.testing.assert_array_equal(frames[0], frames[-1])
        self.assertTrue(np.all(np.abs(frames) <= 90))
        np.testing.assert_allclose(frames[:, 5], start[5], atol=1e-12)
        self.assertGreater(np.ptp(frames[:, 1]), 1)
        self.assertGreater(np.ptp(frames[:, 2]), 1)
        target = np.asarray(result["target_xyz_mm"])
        for a, b in zip(frames, frames[1:]):
            for alpha in (0.0, 0.37, 0.83, 1.0):
                q = a + alpha * (b - a)
                xyz = np.asarray(forward_kinematics(q, unit="mm"))
                self.assertLessEqual(np.linalg.norm(xyz - target), 0.2)

    def test_straight_pose_reports_insufficient_motion_instead_of_drifting(self):
        result = plan_fixed_tip_motion([0] * 6)
        self.assertFalse(result["available"])
        self.assertEqual(result["frames"], [])

    def test_invalid_fixed_constraints(self):
        for fixed in ([0] * 6, {0: 0}, {7: 0}, {True: 0}, {"6": 0}, {6: 91}, {6: float("nan")}):
            with self.subTest(fixed=fixed), self.assertRaises(ValueError):
                inverse_kinematics([100, 50, 350], unit="mm", fixed_angles=fixed)


if __name__ == "__main__":
    unittest.main()
