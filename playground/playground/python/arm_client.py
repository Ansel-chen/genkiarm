"""通过 WebSocket 控制浏览器中的六舵机模型。单位：度，编号：底座到夹爪。"""

import argparse
import json
import math
import time
import uuid

import websocket


class ArmClient:
    """支持 with 的同步客户端；同一个实例请在同一线程中顺序调用。"""

    def __init__(self, url="ws://127.0.0.1:5173/servo-ws", timeout=8):
        self.url = url
        self.timeout = timeout
        self.connection = None

    def __enter__(self):
        self.connection = websocket.create_connection(
            self.url, timeout=self.timeout,
            http_no_proxy=["localhost", "127.0.0.1", "::1"],
        )
        return self

    def __exit__(self, *_):
        if self.connection is not None:
            self.connection.close()
            self.connection = None

    def set_angles(self, angles, *, smooth=False):
        """发送完整六角度，返回 ack；smooth=False 即时更新，True 平滑运动。

        ack.status 为 applied（浏览器已应用）、scheduled（已开始运动）或
        queued（没有浏览器在线，保留最新一组，等待页面连接）。
        服务端/浏览器拒绝执行或等待超时会抛出异常。
        """
        if self.connection is None:
            raise RuntimeError("请使用 with ArmClient(...) as arm: 建立连接。")
        angles = list(angles)
        if len(angles) != 6 or any(
            isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not -90 <= value <= 90
            for value in angles
        ):
            raise ValueError("需要按 1～6 号排列的六个 -90～90 度数字。")
        if not isinstance(smooth, bool):
            raise ValueError("smooth 必须是 bool。")
        request_id = uuid.uuid4().hex
        self.connection.send(json.dumps({
            "type": "set_angles", "id": request_id,
            "angles": angles, "smooth": smooth,
        }, allow_nan=False))
        deadline = time.monotonic() + self.timeout
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待角度确认超时。")
                self.connection.settimeout(remaining)
                raw = self.connection.recv()
                if not raw:
                    raise ConnectionError("WebSocket 服务已断开。")
                reply = json.loads(raw)
                if reply.get("id") != request_id:
                    continue  # 跳过首次连接的 hello 等通知。
                if reply.get("type") == "error":
                    raise RuntimeError(reply.get("message", "角度执行失败。"))
                if reply.get("type") == "ack":
                    return reply
        finally:
            self.connection.settimeout(self.timeout)


def positive_number(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("必须是大于零的有限数字。")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles", type=float, nargs="*", help="六个角度：底座、大臂、小臂、腕俯仰、腕旋转、夹爪")
    parser.add_argument("--url", default="ws://127.0.0.1:5173/servo-ws", help="使用网页面板显示的 WebSocket 地址")
    parser.add_argument("--smooth", action="store_true", help="按照网页速度设置平滑运动；默认立即更新")
    parser.add_argument("--demo", action="store_true", help="连续发送正弦运动示例，完成后归零")
    parser.add_argument("--duration", type=positive_number, default=10, help="演示时长（秒），默认 10")
    parser.add_argument("--hz", type=positive_number, default=20, help="演示发送频率，默认 20 Hz")
    args = parser.parse_args()
    if (args.demo and args.angles) or (not args.demo and len(args.angles) != 6):
        parser.error("请提供六个角度，或使用 --demo；两者不能同时使用。")
    try:
        with ArmClient(args.url) as arm:
            if args.demo:
                start = time.monotonic()
                tick = start
                while (elapsed := time.monotonic() - start) < args.duration:
                    angles = [round(amplitude * math.sin(elapsed * 1.2 + index * 0.35), 1)
                              for index, amplitude in enumerate([35, 25, 40, 25, 40, 30])]
                    result = arm.set_angles(angles, smooth=args.smooth)
                    if result["status"] == "queued":
                        raise RuntimeError("没有浏览器在线，请先打开仿真网页，再运行连续演示。")
                    tick += 1 / args.hz
                    time.sleep(max(0, tick - time.monotonic()))
                result = arm.set_angles([0] * 6, smooth=args.smooth)
            else:
                result = arm.set_angles(args.angles, smooth=args.smooth)
            print(json.dumps(result, ensure_ascii=False, indent=2))
            if result["status"] == "queued":
                print("当前没有浏览器在线；打开网页后会应用这组最新角度。")
    except (OSError, ValueError, RuntimeError, TimeoutError, websocket.WebSocketException) as error:
        parser.exit(1, f"控制失败：{error}\n请确认 npm run dev 正在运行，且 --url 的端口与网页一致。\n")
    except KeyboardInterrupt:
        parser.exit(130, "已停止发送。\n")


if __name__ == "__main__":
    main()
