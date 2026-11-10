import json
import math
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "python"))
from inverse_kinematics import inverse_kinematics, numerical_jacobian
from kinematics import forward_kinematics


class InverseKinematicsTests(unittest.TestCase):
    def assert_result_matches_fk(self, result, tip_offset=None):
        angles = result["angles_deg"]
        self.assertEqual(len(angles), 6)
        self.assertTrue(np.isfinite(angles).all())
        self.assertTrue(np.all(np.abs(angles) <= 90 + 1e-10))
        xyz = forward_kinematics(angles, unit=result["unit"], tip_offset=tip_offset)
        np.testing.assert_allclose(result["actual_xyz"], xyz, atol=1e-10)
        actual_error = np.linalg.norm(np.asarray(result["target_xyz"]) - xyz)
        self.assertAlmostEqual(result["error"], actual_error, places=9)
        self.assertEqual(result["success"], actual_error <= result["tolerance"])

    def test_example_converges_and_returns_verifiable_angles(self):
        result = inverse_kinematics([100, 50, 350], unit="mm")
        self.assertTrue(result["success"])
        self.assertLessEqual(result["error"], 1)
        self.assert_result_matches_fk(result)

    def test_units_and_custom_tolerance_are_consistent(self):
        meters = inverse_kinematics([0.1, 0.05, 0.35], tolerance=0.0002)
        mm = inverse_kinematics([100, 50, 350], unit="mm", tolerance=0.2)
        self.assertTrue(mm["success"])
        np.testing.assert_allclose(meters["angles_deg"], mm["angles_deg"], atol=1e-9)
        self.assertAlmostEqual(meters["error"] * 1000, mm["error"], places=10)
        self.assert_result_matches_fk(mm)

    def test_exact_initial_solution_requires_no_iteration(self):
        angles = [30, -20, 40, -20, 30, 15]
        result = inverse_kinematics(forward_kinematics(angles), initial_angles=angles, restarts=0)
        self.assertTrue(result["success"])
        self.assertEqual(result["iterations"], 0)
        self.assertEqual(result["attempts"], 1)
        np.testing.assert_allclose(result["angles_deg"], angles)

    def test_reachable_random_targets_and_joint_endpoints(self):
        rng = np.random.default_rng(20261110)
        poses = [[90] * 6, [-90] * 6, [0, 1, 42, 35, 0, 0]]
        poses += rng.uniform(-90, 90, (20, 6)).tolist()
        for angles in poses:
            with self.subTest(angles=angles):
                result = inverse_kinematics(forward_kinematics(angles))
                self.assertTrue(result["success"], result)
                self.assert_result_matches_fk(result)

    def test_unreachable_target_reports_failure_and_best_found_point(self):
        result = inverse_kinematics([2000, 0, 0], unit="mm", max_iterations=100, restarts=1)
        self.assertFalse(result["success"])
        self.assertEqual(result["reason"], "tolerance_not_met")
        self.assertLessEqual(result["iterations"], 200)
        self.assert_result_matches_fk(result)
        initial_error = np.linalg.norm(np.array([2000, 0, 0]) - forward_kinematics([0] * 6, unit="mm"))
        self.assertLessEqual(result["error"], initial_error)

    def test_iteration_limit_and_monotonic_progress_per_attempt(self):
        limited = inverse_kinematics([100, 50, 350], unit="mm", max_iterations=1, restarts=0)
        self.assertFalse(limited["success"])
        self.assertEqual(limited["iterations"], 1)
        self.assert_result_matches_fk(limited)
        result = inverse_kinematics([100, 50, 350], unit="mm", record_history=True)
        errors = [item["error"] for item in result["history"]]
        self.assertTrue(all(a >= b for a, b in zip(errors, errors[1:])))

    def test_custom_tip_point(self):
        for offset in ([0.01, -0.02, 0.07], [0, 0, 0]):
            with self.subTest(offset=offset):
                target = forward_kinematics([20, -30, 40, 10, 60, -15], tip_offset=offset)
                result = inverse_kinematics(target, tip_offset=offset)
                self.assertTrue(result["success"])
                self.assert_result_matches_fk(result, tip_offset=offset)

    def test_numerical_jacobian_is_correct_at_limits(self):
        matrix = np.arange(18, dtype=float).reshape(3, 6) / 100
        lower, upper = np.full(6, -math.pi / 2), np.full(6, math.pi / 2)
        q = np.array([lower[0], upper[1], 0, lower[3], upper[4], 0])

        def position(angles):
            self.assertTrue(np.all(angles >= lower) and np.all(angles <= upper))
            return matrix @ angles

        np.testing.assert_allclose(numerical_jacobian(position, q, lower, upper), matrix, atol=1e-12)

    def test_invalid_inputs(self):
        for target in ([0, 0], [True, 0, 0], ["0", 0, 0], [math.nan, 0, 0], None):
            with self.subTest(target=target), self.assertRaises(ValueError):
                inverse_kinematics(target)
        for options in ({"unit": "cm"}, {"tolerance": 0}, {"tolerance": math.nan},
                        {"initial_angles": [91] * 6}, {"initial_angles": [False] * 6},
                        {"max_iterations": 0}, {"max_iterations": 1.5}, {"restarts": -1},
                        {"damping": 0}, {"max_step_deg": math.inf}, {"random_seed": -1},
                        {"tip_offset": [0, math.nan, 0]}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                inverse_kinematics([0.1, 0, 0.3], **options)

    def test_cli_outputs_json_and_distinguishes_nonconvergence(self):
        script = str(PROJECT / "python/inverse_kinematics.py")
        for target, expected_code in [([100, 50, 350], 0), ([2000, 0, 0], 2)]:
            run = subprocess.run([sys.executable, script, *map(str, target), "--unit", "mm",
                                  "--max-iterations", "30", "--restarts", "0", "--explain"],
                                 cwd="/tmp", text=True, capture_output=True, timeout=20)
            self.assertEqual(run.returncode, expected_code, run.stderr)
            result = json.loads(run.stdout)
            self.assertEqual(result["success"], expected_code == 0)
            self.assertIn("迭代", run.stderr)


if __name__ == "__main__":
    unittest.main()
