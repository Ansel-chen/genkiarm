"""常驻正解进程：逐行读取 JSON、调用已有正解、逐行返回结果。"""

import json
import sys
from pathlib import Path

from kinematics import fingertip_offset, forward_kinematics
from inverse_kinematics import gamepad_step, inverse_kinematics
from fixed_tip_motion import plan_fixed_tip_motion, plan_fixed_tip_orientation

HARDWARE_POLICY = json.loads((Path(__file__).resolve().parents[1] / 'hardwarePolicy.json').read_text())
HARDWARE_LIMITS = HARDWARE_POLICY['jointLimits']


def main():
    for line in sys.stdin:
        message = None
        try:
            message = json.loads(line)
            method = message.get("method", "position")
            if method == "inverse":
                angles = message["angles"]
                hardware = message.get("hardware", False)
                limits = HARDWARE_LIMITS if hardware else None
                data = inverse_kinematics(
                    message["target_xyz_mm"], unit="mm", initial_angles=angles,
                    tolerance=0.1, max_iterations=250, restarts=0 if message.get("continuous", False) else 3,
                    joint_limits_deg=limits,
                    fixed_angles={6: angles[5]} if message.get("keep_gripper", True) else None,
                )
            elif method == "gamepad_step":
                data = gamepad_step(message["angles"], message["delta_mm"], HARDWARE_LIMITS,
                                    HARDWARE_POLICY['zeroOffsetsDeg'], message.get("line_xyz_mm"))
            elif method == "fixed_tip":
                motion = message.get("motion", "arm")
                if motion not in ("arm", "orientation"):
                    raise ValueError("固定指尖动作只能是 arm 或 orientation。")
                planner = plan_fixed_tip_orientation if motion == "orientation" else plan_fixed_tip_motion
                data = planner(message["angles"])
            elif method == "position":
                data = {"xyz_mm": forward_kinematics(message["angles"], unit="mm", enforce_limits=not message.get("hardware", False)),
                        "tip_offset_m": fingertip_offset()}
            else:
                raise ValueError("未知运动学计算类型。")
            result = {"id": message["id"], "ok": True, "data": data}
        except (ValueError, TypeError, KeyError, OSError) as error:
            result = {"id": message.get("id") if isinstance(message, dict) else None,
                      "ok": False, "error": str(error)}
        print(json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
