import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "actions"))
import run_action


class Clock:
    def __init__(self):
        self.now = 0.0
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append((self.now, seconds))
        self.now += seconds


class FakeArm:
    def __init__(self, status="applied", stop_after=None, clock=None):
        self.poses = []
        self.status = status
        self.stop_after = stop_after
        self.clock = clock
        self.samples = []

    def set_angles(self, angles, *, smooth):
        if self.stop_after is not None and len(self.poses) >= self.stop_after:
            raise KeyboardInterrupt
        if smooth:
            raise AssertionError("动作已插值，不能再次启用浏览器平滑。")
        self.poses.append(list(angles))
        if self.clock is not None:
            self.samples.append((self.clock.monotonic(), list(angles)))
        return {"status": self.status}


class ActionTests(unittest.TestCase):
    def setUp(self):
        self.action = run_action.load_action(run_action.ACTION_DIR / "nod.json")
        self.clock = Clock()
        self.time_patch = patch.object(run_action, "time", self.clock)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)

    def test_three_cycles_are_closed_and_arm_joints_move_together(self):
        arm = FakeArm()
        result = run_action.play_action(arm, self.action, cycles=3)
        self.assertEqual(result, self.action["start_pose"])
        self.assertAlmostEqual(self.clock.now, 3.6)
        self.assertGreater(len(arm.poses), 60)
        self.assertEqual(arm.poses[-1], self.action["start_pose"])
        moving_ranges = {1: (-1, 1), 2: (38, 42), 3: (24, 30)}
        for pose in arm.poses:
            for index, (lower, upper) in moving_ranges.items():
                self.assertTrue(lower <= pose[index] <= upper)
            for index in [0, 4, 5]:
                self.assertEqual(pose[index], self.action["start_pose"][index])
        for index, (lower, upper) in moving_ranges.items():
            self.assertEqual(min(pose[index] for pose in arm.poses), lower)
            self.assertEqual(max(pose[index] for pose in arm.poses), upper)

    def test_speed_scales_duration_and_preserves_endpoint(self):
        arm = FakeArm()
        run_action.play_action(arm, self.action, cycles=2, speed=2)
        self.assertAlmostEqual(self.clock.now, 1.2)
        self.assertEqual(arm.poses[-1], self.action["start_pose"])

    def test_bow_preserves_large_pose_and_holds_at_bottom_before_rising(self):
        action = run_action.load_action(run_action.ACTION_DIR / "bow.json")
        arm = FakeArm(clock=self.clock)
        run_action.play_action(arm, action)
        bottom = [0, 4, 46, 40, 0, 0]
        self.assertAlmostEqual(self.clock.now, 2.6)
        self.assertEqual(arm.poses[-1], [0, -4, 34, 20, 0, 0])
        holds = [(began, duration) for began, duration in self.clock.sleeps if duration > 0.1]
        self.assertEqual(len(holds), 1)
        self.assertAlmostEqual(holds[0][0], 0.9)
        self.assertAlmostEqual(holds[0][1], 0.6)
        bottom_times = [when for when, pose in arm.samples if pose == bottom]
        self.assertAlmostEqual(bottom_times[0], 0.9)
        self.assertAlmostEqual(bottom_times[-1], 1.5)

    def test_changing_joints_share_progress_and_exact_endpoint(self):
        arm = FakeArm()
        target = [30, -60, 15, 0, 0, 0]
        run_action.play_segment(arm, [0] * 6, target, 0.6, 20)
        self.assertGreater(len(arm.poses), 3)
        self.assertEqual(arm.poses[-1], target)
        for pose in arm.poses:
            self.assertAlmostEqual(pose[1], -2 * pose[0])
            self.assertAlmostEqual(pose[2], pose[0] / 2)
            self.assertTrue(0 <= pose[0] <= 30)

    def test_zero_cycles_runs_until_interrupt(self):
        arm = FakeArm(stop_after=150)
        with self.assertRaises(KeyboardInterrupt):
            run_action.play_action(arm, self.action, cycles=0)
        self.assertEqual(len(arm.poses), 150)

    def test_no_viewer_stops_before_playback(self):
        arm = FakeArm(status="queued")
        with self.assertRaisesRegex(RuntimeError, "同端口"):
            run_action.play_action(arm, self.action)
        self.assertEqual(len(arm.poses), 1)

    def test_bad_action_rejected_before_any_playback(self):
        for field, value in [("angles", [100] * 6), ("angles", [0] * 5),
                             ("angles", [True] * 6), ("duration", 0),
                             ("duration", float("nan")), ("hold", -1)]:
            action = copy.deepcopy(self.action)
            action["keyframes"][-1][field] = value
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "invalid.json"
                path.write_text(json.dumps(action), encoding="utf-8")
                with self.assertRaises(ValueError):
                    run_action.load_action(path)

    def test_invalid_options_do_not_send(self):
        for options in [{"cycles": -1}, {"cycles": 1.5}, {"speed": 0}, {"hz": float("inf")}]:
            arm = FakeArm()
            with self.assertRaises(ValueError):
                run_action.play_action(arm, self.action, **options)
            self.assertEqual(arm.poses, [])


if __name__ == "__main__":
    unittest.main()
