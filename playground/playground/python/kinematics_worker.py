"""常驻正解进程：逐行读取 JSON、调用已有正解、逐行返回结果。"""

import json
import sys

from kinematics import fingertip_offset, forward_kinematics


def main():
    for line in sys.stdin:
        message = None
        try:
            message = json.loads(line)
            xyz = forward_kinematics(message["angles"], unit="mm")
            result = {"id": message["id"], "ok": True, "xyz_mm": xyz,
                      "tip_offset_m": fingertip_offset()}
        except (ValueError, TypeError, KeyError, OSError) as error:
            result = {"id": message.get("id") if isinstance(message, dict) else None,
                      "ok": False, "error": str(error)}
        print(json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
