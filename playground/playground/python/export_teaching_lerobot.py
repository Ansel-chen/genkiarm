"""Convert complete hand-guided recordings to a local LeRobot image dataset."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

FPS = 10
JOINTS = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"]
IMAGE_SHAPES = {"front": (480, 640, 3), "wrist": (640, 480, 3)}


def episode_views(directory):
    metadata = json.loads((directory / "episode.json").read_text())
    if metadata.get("discarded"):
        return None
    if not metadata["complete"]:
        raise ValueError(f"{directory.name} 未完整结束：{metadata['error']}")
    views = tuple(metadata.get("cameras", ["front"]))
    if views not in (("front",), ("front", "wrist")):
        raise ValueError(f"{directory.name} 的相机配置不受支持：{views}")
    return views


def read_log(path):
    records = [json.loads(line) for line in path.read_text().splitlines()]
    timestamps = np.array([row["timestamp_ms"] for row in records])
    if len(timestamps) < 2 or not np.isfinite(timestamps).all() or np.any(np.diff(timestamps) <= 0):
        raise ValueError(f"{path} 的时间戳不足或不连续")
    return records, timestamps


def aligned_frames(directory, limits, views):
    joints, jt = read_log(directory / "joints.jsonl")
    camera, ct = read_log(directory / "camera.jsonl")
    angles = np.asarray([row["angle_deg"] for row in joints])
    if angles.shape != (len(jt), 6) or not np.isfinite(angles).all():
        raise ValueError(f"{directory.name} 缺少有效的六轴角度")
    if np.any(np.diff(jt) > 250):
        raise ValueError(f"{directory.name} 关节记录有超过 250 ms 的空档")
    times = np.arange(max(jt[0], ct[0]), min(jt[-1], ct[-1]), 1000.0 / FPS)
    if len(times) < 3:
        raise ValueError(f"{directory.name} 同步帧太少")
    state = np.column_stack([np.interp(times, jt, axis) for axis in angles.T]).astype(np.float32)
    if np.any(state[1:] < limits[:,0]) or np.any(state[1:] > limits[:,1]):
        raise ValueError(f"{directory.name} 有超出配置限位的示教动作，请重录")
    after = np.searchsorted(ct, times).clip(1,len(ct)-1)
    before = after-1
    closest = np.where(times-ct[before] <= ct[after]-times, before, after)
    if len(views) == 2:
        capture_times = np.asarray([[row["timestamps_ms"][view] for view in views] for row in camera])
        if (not np.isfinite(capture_times).all() or np.any(np.diff(capture_times, axis=0) <= 0)
                or np.any(np.ptp(capture_times, axis=1) > 50)):
            raise ValueError(f"{directory.name} 的双相机时间戳无效或相差超过 50 ms")
    else:
        capture_times = ct[:, None]
    if np.any(np.abs(capture_times[closest] - times[:, None]) > 75):
        raise ValueError(f"{directory.name} 的摄像头画面与关节时间无法同步")
    for i, frame_index in enumerate(closest[:-1]):
        row = camera[frame_index]
        files = row["images"] if len(views) == 2 else {"front": row["image"]}
        images = {}
        for view in views:
            with Image.open(directory / files[view]) as rgb:
                image = np.array(rgb.convert("RGB"))
            if image.shape != IMAGE_SHAPES[view]:
                raise ValueError(f"{directory.name} 的 {view} 画面尺寸错误：{image.shape}")
            images[f"observation.images.{view}"] = image
        yield state[i], state[i+1], images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--task", required=True)
    args = parser.parse_args()
    from lerobot.datasets import LeRobotDataset

    policy = json.loads((Path(__file__).resolve().parents[1] / "hardwarePolicy.json").read_text())
    limits = np.asarray(policy["jointLimits"])
    episodes = []
    views = None
    for directory in args.episodes:
        recorded_views = episode_views(directory)
        if recorded_views is None:
            print(f"跳过已标记重录的片段 {directory.name}", flush=True)
            continue
        if views is not None and recorded_views != views:
            parser.error("请将旧单相机示教与双相机示教分别导出")
        views = recorded_views
        episodes.append(directory)
    if not episodes:
        parser.error("没有可导出的示教片段")
    features = {
        "observation.state": {"dtype":"float32", "shape":(6,), "names":JOINTS},
        "action": {"dtype":"float32", "shape":(6,), "names":JOINTS},
        **{f"observation.images.{view}": {
            "dtype":"image", "shape":IMAGE_SHAPES[view], "names":["height","width","channels"],
        } for view in views},
    }
    dataset = LeRobotDataset.create(repo_id="local/genki-hand-teaching", fps=FPS, features=features,
                                    root=args.output, robot_type="genki_arm", use_videos=False,
                                    image_writer_threads=2, video_backend="pyav")
    try:
        for episode in episodes:
            print(f"导出 {episode.name}", flush=True)
            for state, target, images in aligned_frames(episode, limits, views):
                dataset.add_frame({"observation.state":state, "action":target, **images, "task":args.task})
            dataset.save_episode()
    finally:
        dataset.finalize()
    print(f"LeRobot 数据已保存到 {args.output}")


if __name__ == "__main__":
    main()
