from dataclasses import asdict
import json
import math
from pathlib import Path
import random
import shutil
import subprocess
import sys
import unittest

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "python"))
import kinematics as fk


class KinematicsTests(unittest.TestCase):
    def test_zero_angles_match_closed_form_geometry(self):
        # 安装的 ±1.57 相互抵消，但 81 mm 平移发生在抵消之前。
        tip = fk.fingertip_offset()
        expected = [-0.013 + 0.081 * math.cos(1.57) + tip[0],
                    -0.0132 + tip[1],
                    0.0265 + 0.081 * math.sin(1.57) + 0.118 + 0.118 + 0.0635 + 0.021 + tip[2]]
        np.testing.assert_allclose(fk.forward_kinematics([0] * 6), expected, atol=1e-13)

    def test_tip_definition_and_meter_millimeter_units(self):
        tip = fk.fingertip_offset()
        np.testing.assert_allclose(tip, [0.00016545344260521233, 0.015488131903111935, 0.08700508624315262], atol=1e-12)
        meters = np.array(fk.forward_kinematics([30, -20, 40, -20, 30, 15]))
        millimeters = fk.forward_kinematics([30, -20, 40, -20, 30, 15], unit="mm")
        np.testing.assert_allclose(millimeters, meters * 1000)

    def test_sixth_joint_moves_tip_but_not_its_own_origin(self):
        zero = [0] * 6
        turned = [0, 0, 0, 0, 0, 90]
        np.testing.assert_allclose(fk.forward_kinematics(zero, tip_offset=[0, 0, 0]),
                                   fk.forward_kinematics(turned, tip_offset=[0, 0, 0]))
        a, b = np.array(fk.forward_kinematics(zero)), np.array(fk.forward_kinematics(turned))
        self.assertGreater(np.linalg.norm(a - b), 0.1)
        origin = np.array(fk.forward_kinematics(zero, tip_offset=[0, 0, 0]))
        self.assertAlmostEqual(np.linalg.norm(a - origin), np.linalg.norm(b - origin))

    def test_homogeneous_transform_and_custom_local_point(self):
        q = [10, -25, 35, 45, -60, 70]
        offset = [0.01, -0.02, 0.09]
        finger = fk.joint_transforms(q)[-1]["base"]
        expected = finger @ np.array([*offset, 1])
        transform = fk.forward_transform(q, tip_offset=offset)
        np.testing.assert_allclose(transform[:3, 3], expected[:3], atol=1e-13)
        np.testing.assert_allclose(transform[3], [0, 0, 0, 1])
        rotation = transform[:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-13)
        self.assertAlmostEqual(np.linalg.det(rotation), 1)

    def test_invalid_inputs_and_endpoints(self):
        for q in [[0] * 5, [91] * 6, [True] * 6, ["0"] * 6, [math.nan] * 6, [math.inf] * 6, None]:
            with self.subTest(q=q), self.assertRaises(ValueError):
                fk.forward_kinematics(q)
        with self.assertRaises(ValueError):
            fk.forward_kinematics([0] * 6, unit="cm")
        with self.assertRaises(ValueError):
            fk.forward_kinematics([0] * 6, tip_offset=[0, 0, math.inf])
        for q in [[90] * 6, [-90] * 6]:
            self.assertTrue(np.isfinite(fk.forward_kinematics(q)).all())

    @unittest.skipUnless(shutil.which("node"), "需要 Node.js 与本项目 npm 依赖进行前端实现交叉验证")
    def test_random_poses_match_frontend_urdf_joint(self):
        rng = random.Random(20261109)
        angles = [[0] * 6, [90] * 6, [-90] * 6,
                  [30, -20, 40, -20, 30, 15], [0, 1, 42, 35, 0, 0]]
        angles += [[rng.uniform(-90, 90) for _ in range(6)] for _ in range(100)]
        cases = [{"angles": q, "offset": list(fk.fingertip_offset())} for q in angles]
        cases += [{"angles": angles[3], "offset": [0, 0, 0]},
                  {"angles": angles[4], "offset": [0.01, -0.02, 0.07]}]
        payload = {"joints": [asdict(joint) for joint in fk.load_joint_chain()], "cases": cases}
        result = subprocess.run(["node", str(PROJECT / "tests/compare_kinematics_three.mjs")],
                                input=json.dumps(payload), text=True, capture_output=True, check=True, timeout=20)
        expected = json.loads(result.stdout)
        for case, xyz in zip(cases, expected):
            np.testing.assert_allclose(fk.forward_kinematics(case["angles"], tip_offset=case["offset"]), xyz,
                                       rtol=0, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
