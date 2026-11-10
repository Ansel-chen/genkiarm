"""常驻正解进程：逐行读取 JSON、调用已有正解、逐行返回结果。"""

import json
import sys

from kinematics import fingertip_offset, forward_kinematics
from inverse_kinematics import inverse_kinematics
from fixed_tip_motion import plan_fixed_tip_motion, plan_fixed_tip_orientation


def main():
    for line in sys.stdin:
        message = None
        try:
            message = json.loads(line)
            method = message.get("method", "position")
            if method == "inverse":
                angles = message["angles"]
                data = inverse_kinematics(
                    message["target_xyz_mm"], unit="mm", initial_angles=angles,
                    tolerance=0.1, max_iterations=250, restarts=3,
                    fixed_angles={6: angles[5]} if message.get("keep_gripper", True) else None,
                )
            elif method == "fixed_tip":
                motion = message.get("motion", "arm")
                if motion not in ("arm", "orientation"):
                    raise ValueError("固定指尖动作只能是 arm 或 orientation。")
                planner = plan_fixed_tip_orientation if motion == "orientation" else plan_fixed_tip_motion
                data = planner(message["angles"])
            elif method == "position":
                data = {"xyz_mm": forward_kinematics(message["angles"], unit="mm"),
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
