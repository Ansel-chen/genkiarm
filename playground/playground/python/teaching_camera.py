"""Capture timestamped MJPEG frames for one local teaching episode."""
import argparse
import base64
import json
import os
from pathlib import Path
import signal
import sys
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst

CAMERAS = {
    "front": ("2K USB Camera", "usb-04014008_P040300_SN0002_2K_USB_Camera_04014008_P040300_SN0002-video-index0"),
    "wrist": ("icSpring", "usb-icSpring_icspring_camera-video-index0"),
}
MAX_PAIR_SKEW_MS = 50


def camera_pair(test_source, rate):
    pipelines = {}
    for view, (label, device) in CAMERAS.items():
        if test_source:
            pattern = "smpte" if view == "front" else "ball"
            source = f"videotestsrc is-live=true pattern={pattern} ! video/x-raw,width=640,height=480,framerate={rate}/1 ! jpegenc"
        else:
            path = Path(os.environ.get(f"GENKI_TEACH_{view.upper()}_CAMERA", f"/dev/v4l/by-id/{device}"))
            if not path.exists():
                raise RuntimeError(f"找不到 {label}（{view}），请检查 USB 连接")
            source = f"v4l2src name=camera ! image/jpeg,width=640,height=480,framerate={rate}/1"
        if view == "wrist":
            source += " ! jpegdec ! videoflip method=clockwise ! jpegenc quality=90"
        pipeline = Gst.parse_launch(source + " ! appsink name=frames max-buffers=1 drop=true sync=false")
        if not test_source:
            pipeline.get_by_name("camera").set_property("device", str(path))
        pipelines[view] = pipeline
    return pipelines


def paired_frames(pipelines, stopped):
    sinks = {view: pipeline.get_by_name("frames") for view, pipeline in pipelines.items()}
    buses = {view: pipeline.get_bus() for view, pipeline in pipelines.items()}
    latest = {}
    last_received = dict.fromkeys(pipelines, time.monotonic())
    next_frame = 0.0
    while not stopped():
        for view, sink in sinks.items():
            event = buses[view].pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if event:
                message = event.parse_error()[0].message if event.type == Gst.MessageType.ERROR else "相机已关闭"
                raise RuntimeError(f"{CAMERAS[view][0]}：{message}")
            sample = sink.emit("try-pull-sample", 10 * Gst.MSECOND)
            if sample is not None:
                buffer = sample.get_buffer()
                pipeline = pipelines[view]
                clock = pipeline.get_clock()
                age = 0
                if clock and buffer.pts != Gst.CLOCK_TIME_NONE:
                    running_time = sample.get_segment().to_running_time(Gst.Format.TIME, buffer.pts)
                    if running_time != Gst.CLOCK_TIME_NONE:
                        age = max(0, clock.get_time() - pipeline.get_base_time() - running_time)
                timestamp = (time.time_ns() - age) / 1_000_000
                if view not in latest or timestamp > latest[view][0]:
                    latest[view] = (timestamp, buffer.extract_dup(0, buffer.get_size()))
                last_received[view] = time.monotonic()
            elif time.monotonic() - last_received[view] > 3:
                raise RuntimeError(f"{CAMERAS[view][0]} 连续三秒没有画面")

        now = time.monotonic()
        if now < next_frame or len(latest) != len(sinks):
            continue
        timestamps = [value[0] for value in latest.values()]
        if max(timestamps) - min(timestamps) > MAX_PAIR_SKEW_MS:
            continue
        next_frame = max(now - .04, next_frame) + .1
        yield latest
        latest = {}


def record_pair(directory, test_source, stopped):
    for view in CAMERAS:
        (directory / "frames" / view).mkdir(parents=True)
    error = None
    with (directory / "camera.jsonl").open("x", encoding="utf-8", buffering=1) as log:
        for rate in (30, 25):
            if stopped():
                return
            pipelines = camera_pair(test_source, rate)
            count = 0
            last_pair = time.monotonic()
            try:
                for pipeline in pipelines.values():
                    pipeline.set_state(Gst.State.PLAYING)
                # Check pair availability even if both devices deliver frames with incompatible timing.
                def check_running():
                    if time.monotonic() - last_pair > 2.5:
                        raise RuntimeError("未收到同步的双路画面")
                    return stopped()

                for pair in paired_frames(pipelines, check_running):
                    images = {}
                    timestamps = {}
                    for view, (timestamp, jpeg) in pair.items():
                        name = f"frames/{view}/{count:06d}.jpg"
                        (directory / name).write_bytes(jpeg)
                        images[view] = name
                        timestamps[view] = timestamp
                    row = {"timestamp_ms": sum(timestamps.values()) / len(timestamps),
                           "images": images, "timestamps_ms": timestamps}
                    log.write(json.dumps(row) + "\n")
                    print(json.dumps(images), flush=True)
                    count += 1
                    last_pair = time.monotonic()
                return
            except RuntimeError as exc:
                if count:
                    raise
                error = exc
            finally:
                for pipeline in pipelines.values():
                    pipeline.set_state(Gst.State.NULL)
    raise error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?")
    parser.add_argument("--stream", action="store_true", help="输出带时间戳的 JPEG，不写文件")
    parser.add_argument("--test-source", action="store_true")
    args = parser.parse_args()
    if args.stream == (args.directory is not None):
        parser.error("请选择录制目录或 --stream")
    Gst.init(None)
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    if args.directory:
        record_pair(args.directory, args.test_source, lambda: stopped)
        return

    if args.test_source:
        source = "videotestsrc is-live=true ! video/x-raw,width=640,height=480,framerate=25/1 ! jpegenc"
    else:
        source = "v4l2src name=camera ! image/jpeg,width=640,height=480,framerate={rate}/1"
    camera = None
    if not args.test_source:
        camera = sorted(Path("/dev/v4l/by-id").glob("*video-index0"))
        if len(camera) != 1:
            raise RuntimeError("需要连接一只 USB 摄像头")
    last_error = "摄像头没有返回画面"
    for rate in (25, 25, 30, 25):
        if stopped:
            return
        pipeline = Gst.parse_launch(source.format(rate=rate) + " ! appsink name=frames max-buffers=1 drop=true sync=false")
        if camera:
            pipeline.get_by_name("camera").set_property("device", str(camera[0]))
        sink = pipeline.get_by_name("frames")
        bus = pipeline.get_bus()
        pipeline.set_state(Gst.State.PLAYING)
        # A lone frame during USB startup does not prove that capture will continue.
        first = None
        received = 0
        deadline = time.monotonic() + 1.0
        while received < 4 and not stopped and time.monotonic() < deadline:
            frame = sink.emit("try-pull-sample", 100 * Gst.MSECOND)
            if frame is not None:
                first = frame
                received += 1
            error = bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if error:
                last_error = str(error.parse_error()[0]) if error.type == Gst.MessageType.ERROR else "摄像头已关闭"
                break
        if received >= 4:
            break
        pipeline.set_state(Gst.State.NULL)
        time.sleep(.25)
    else:
        raise RuntimeError(last_error)
    last_capture = time.monotonic()
    next_frame = 0.0
    try:
        while not stopped:
            error = bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if error:
                raise RuntimeError(str(error.parse_error()[0]) if error.type == Gst.MessageType.ERROR else "摄像头已关闭")
            sample = first if first is not None else sink.emit("try-pull-sample", 100 * Gst.MSECOND)
            first = None
            now = time.monotonic()
            if sample is None:
                if now - last_capture > 4:
                    raise RuntimeError("摄像头连续四秒没有画面")
                continue
            last_capture = now
            if now < next_frame:
                continue
            next_frame = max(now - .04, next_frame) + .1
            timestamp = time.time_ns() / 1_000_000
            buffer = sample.get_buffer()
            jpeg = buffer.extract_dup(0, buffer.get_size())
            print(json.dumps({"timestamp_ms": timestamp, "jpeg": base64.b64encode(jpeg).decode("ascii")}), flush=True)
    finally:
        pipeline.set_state(Gst.State.NULL)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as error:
        sys.exit(f"摄像头录制失败：{error}")
