from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from fixed_tip_motion import plan_fixed_tip_motion, plan_fixed_tip_orientation
from inverse_kinematics import inverse_kinematics
from kinematics import forward_kinematics, forward_transform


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

    def test_orientation_loop_changes_real_pose_and_keeps_tip_anchored(self):
        start = inverse_kinematics([100, 50, 350], unit="mm", fixed_angles={6: 0})["angles_deg"]
        result = plan_fixed_tip_orientation(start)
        self.assertTrue(result["available"])
        self.assertEqual(result["motion"], "orientation")
        frames = np.asarray(result["frames"])
        target = np.asarray(result["target_xyz_mm"])
        np.testing.assert_array_equal(frames[0], frames[-1])
        self.assertTrue(np.all(np.abs(frames) <= 90))
        np.testing.assert_allclose(frames[:, 5], start[5], atol=1e-12)
        self.assertLessEqual(np.max(np.abs(np.diff(frames, axis=0))), 5)
        # 俯仰/旋转角度围出有面积的闭合曲线，不能只是沿同一路线往返。
        pitch, roll = frames[:, 3], frames[:, 4]
        area = abs(np.sum(pitch[:-1] * roll[1:] - pitch[1:] * roll[:-1]) / 2)
        self.assertGreater(area, 100)
        base_rotation = forward_transform(start)[:3, :3]
        rotations = []
        directions = []
        for a, b in zip(frames, frames[1:]):
            for alpha in (0.0, 0.37, 0.83, 1.0):
                q = a + alpha * (b - a)
                transform = forward_transform(q)
                self.assertLessEqual(np.linalg.norm(transform[:3, 3] * 1000 - target), 0.2)
            rotation = forward_transform(b)[:3, :3]
            rotations.append(np.rad2deg(np.arccos(np.clip((np.trace(base_rotation.T @ rotation) - 1) / 2, -1, 1))))
            directions.append(np.rad2deg(np.arccos(np.clip(base_rotation[:, 2] @ rotation[:, 2], -1, 1))))
        self.assertGreater(max(rotations), 30)
        self.assertGreater(max(directions), 5)
        self.assertAlmostEqual(max(rotations), result["max_orientation_change_deg"])
        self.assertAlmostEqual(max(directions), result["max_direction_change_deg"])

    def test_orientation_loop_refuses_straight_pose(self):
        result = plan_fixed_tip_orientation([0] * 6)
        self.assertFalse(result["available"])
        self.assertEqual(result["frames"], [])

    def test_orientation_loop_from_existing_nod_pose(self):
        result = plan_fixed_tip_orientation([0, -1, 38, 24, 0, 0])
        self.assertTrue(result["available"])
        self.assertLessEqual(result["max_sampled_error_mm"], 0.2)


if __name__ == "__main__":
    unittest.main()
