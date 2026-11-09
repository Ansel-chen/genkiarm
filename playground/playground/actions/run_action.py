"""通过现有 WebSocket 播放 actions 文件夹中的六舵机动作。"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

ACTION_DIR = Path(__file__).resolve().parent


def numeric(value, minimum, *, inclusive=True):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value) and (value >= minimum if inclusive else value > minimum))


def validate_pose(values, location):
    if (not isinstance(values, list) or len(values) != 6
            or any(not numeric(value, -90) or value > 90 for value in values)):
        raise ValueError(f"{location} 必须是六个 -90～90 度之间的数字。")


def load_action(path):
    action = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(action, dict) or not isinstance(action.get("name"), str) or not action["name"].strip():
        raise ValueError("动作文件需要非空字符串 name。")
    validate_pose(action.get("start_pose"), "start_pose")
    frames = action.get("keyframes")
    if not isinstance(frames, list) or not frames:
        raise ValueError("keyframes 必须是非空关键帧列表。")
    for index, frame in enumerate(frames, 1):
        if not isinstance(frame, dict):
            raise ValueError(f"关键帧 {index} 必须是对象。")
        validate_pose(frame.get("angles"), f"关键帧 {index} 的 angles")
        if not numeric(frame.get("duration"), 0, inclusive=False):
            raise ValueError(f"关键帧 {index} 的 duration 必须是大于零的秒数。")
        if not numeric(frame.get("hold", 0), 0):
            raise ValueError(f"关键帧 {index} 的 hold 必须是非负秒数。")
    return action


def resolve_action(name):
    path = Path(name)
    if path.suffix != ".json":
        path = path.with_suffix(".json")
    return ACTION_DIR / path if path.parent == Path(".") else path


def send_pose(arm, angles):
    result = arm.set_angles(angles, smooth=False)
    if result.get("status") != "applied":
        raise RuntimeError("没有浏览器确认应用姿态。请先打开与 --url 同端口的仿真网页，等待模型及 WebSocket 就绪。")


def play_segment(arm, start, target, duration, hz):
    began = time.monotonic()
    deadline = began + duration
    next_tick = began
    while True:
        now = time.monotonic()
        progress = 1.0 if now >= deadline else max(0.0, (now - began) / duration)
        # 三次缓入缓出：同一个进度用于六个关节，让它们在本段同时到达。
        eased = progress * progress * (3 - 2 * progress)
        angles = [a + (b - a) * eased for a, b in zip(start, target)]
        send_pose(arm, target if progress >= 1 else angles)
        if progress >= 1:
            return
        # 网络慢时按当前时间采样，避免堆积过期姿态或事后追发。
        now = time.monotonic()
        next_tick = max(next_tick + 1 / hz, now)
        time.sleep(max(0, min(next_tick, deadline) - now))


def play_action(arm, action, *, cycles=1, speed=1.0, hz=20.0):
    if isinstance(cycles, bool) or not isinstance(cycles, int) or cycles < 0:
        raise ValueError("cycles 必须是非负整数；0 表示无限循环。")
    if not numeric(speed, 0, inclusive=False) or not numeric(hz, 0, inclusive=False):
        raise ValueError("speed 和 hz 必须是大于零的有限数字。")
    current = action["start_pose"][:]
    send_pose(arm, current)  # 当前协议没有查询姿态接口，先明确设定预备姿态。
    completed = 0
    while cycles == 0 or completed < cycles:
        for frame in action["keyframes"]:
            play_segment(arm, current, frame["angles"], frame["duration"] / speed, hz)
            current = frame["angles"][:]
            if frame.get("hold", 0):
                time.sleep(frame["hold"] / speed)
        completed += 1
        print(f"已完成第 {completed} 次{action['name']}。", flush=True)
    return current


def positive_number(value):
    number = float(value)
    if not numeric(number, 0, inclusive=False):
        raise argparse.ArgumentTypeError("必须是大于零的有限数字。")
    return number


def cycle_count(value):
    try:
        count = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("必须是非负整数；0 表示无限循环。") from error
    if count < 0:
        raise argparse.ArgumentTypeError("必须是非负整数；0 表示无限循环。")
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", default="nod", help="动作名称或 JSON 文件路径，默认 nod")
    parser.add_argument("--url", default="ws://127.0.0.1:5173/servo-ws", help="必须与正在看的网页端口一致")
    parser.add_argument("--cycles", type=cycle_count, default=1, help="循环次数，默认 1；0 表示无限循环")
    parser.add_argument("--speed", type=positive_number, default=1.0, help="速度倍率，默认 1；2 为双倍速，0.5 为半速")
    parser.add_argument("--hz", type=positive_number, default=20.0, help="发送目标频率，默认 20 Hz")
    parser.add_argument("--list", action="store_true", help="列出 actions 文件夹中的动作，不连接浏览器")
    parser.add_argument("--dry-run", action="store_true", help="仅验证动作并显示时长，不连接或移动模型")
    args = parser.parse_args()
    try:
        if args.list:
            for path in sorted(ACTION_DIR.glob("*.json")):
                action = load_action(path)
                print(f"{path.stem}: {action['name']} — {action.get('description', '')}")
            return
        action = load_action(resolve_action(args.action))
        duration = sum(frame["duration"] + frame.get("hold", 0) for frame in action["keyframes"]) / args.speed
        repeats = "无限" if args.cycles == 0 else str(args.cycles)
        print(f"动作：{action['name']}；每次约 {duration:.2f} 秒；循环：{repeats}；速度：{args.speed:g} 倍。", flush=True)
        if args.dry_run:
            print("验证通过；未连接浏览器、未发送角度。")
            return
        # 只有真正播放时才加载网络依赖，离线检查/列举仅使用标准库。
        sys.path.insert(0, str(ACTION_DIR.parent / "python"))
        try:
            from arm_client import ArmClient
            import websocket
        except ImportError as error:
            raise RuntimeError("缺少 Python 依赖，请安装 python/requirements.txt。") from error
        print(f"连接 {args.url}；先直接切换到预备姿态，随后开始动作。Ctrl+C 停止。", flush=True)
        try:
            with ArmClient(args.url) as arm:
                play_action(arm, action, cycles=args.cycles, speed=args.speed, hz=args.hz)
        except websocket.WebSocketException as error:
            raise RuntimeError(f"WebSocket 通信失败：{error}") from error
        print("动作完成，保持最后姿态。")
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"动作失败：{error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\n已停止，模型保持最后一次应用的姿态。\n")


if __name__ == "__main__":
    main()
