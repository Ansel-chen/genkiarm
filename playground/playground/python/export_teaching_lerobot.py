"""Convert complete GenkiArm recordings to a local LeRobot image dataset."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

FPS = 10
JOINTS = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"]
IMAGE_SHAPES = {"front": (480, 640, 3), "wrist": (640, 480, 3)}


def episode_views(directory, *, skip_incomplete=False):
    metadata_path = directory / "episode.json"
    if skip_incomplete and not metadata_path.is_file():
        print(f"跳过未结束的片段 {directory.name}：缺少结束记录", flush=True)
        return None
    metadata = json.loads(metadata_path.read_text())
    if metadata.get("discarded"):
        print(f"跳过已标记废弃的片段 {directory.name}", flush=True)
        return None
    if not metadata["complete"]:
        if skip_incomplete:
            print(f"跳过未完整结束的片段 {directory.name}：{metadata.get('error', '未完整结束')}", flush=True)
            return None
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


def camera_timestamps(directory, camera, ct, views):
    if len(views) == 2:
        capture_times = np.asarray([[row["timestamps_ms"][view] for view in views] for row in camera])
        if (not np.isfinite(capture_times).all() or np.any(np.diff(capture_times, axis=0) <= 0)
                or np.any(np.ptp(capture_times, axis=1) > 50)):
            raise ValueError(f"{directory.name} 的双相机时间戳无效或相差超过 50 ms")
    else:
        capture_times = ct[:, None]
    return capture_times


def square_pad(image, size):
    """Match pi0.5's resize-with-pad preprocessing: keep aspect ratio, pad black."""
    width, height = image.size
    scale = min(size / width, size / height)
    resized = image.resize((max(1, round(width * scale)), max(1, round(height * scale))), Image.Resampling.LANCZOS)
    canvas = Image.new("RGB", (size, size), (0, 0, 0))
    canvas.paste(resized, ((size - resized.width) // 2, (size - resized.height) // 2))
    return canvas


def frame_images(directory, row, views, image_size=0):
    files = row["images"] if len(views) == 2 else {"front": row["image"]}
    images = {}
    for view in views:
        with Image.open(directory / files[view]) as rgb:
            image = rgb.convert("RGB")
            if image.size != (IMAGE_SHAPES[view][1], IMAGE_SHAPES[view][0]):
                raise ValueError(f"{directory.name} 的 {view} 画面尺寸错误：{image.size}")
            if image_size:
                image = square_pad(image, image_size)
            array = np.array(image)
        images[f"observation.images.{view}"] = array
    return images


def nearest_indices(sample_times, times):
    after = np.searchsorted(sample_times, times).clip(1, len(sample_times) - 1)
    before = after - 1
    return np.where(times-sample_times[before] <= sample_times[after]-times, before, after)


def check_actions(directory, actions, limits):
    if np.any(actions < limits[:, 0]) or np.any(actions > limits[:, 1]):
        raise ValueError(f"{directory.name} 有超出配置限位的示教动作，请重录")


def teleop_motion_onset(actions, timestamps):
    """Remove the teleoperator's initial wait before a sustained 2 degree action."""
    baseline = actions[0]
    displacement = np.max(np.abs(actions - baseline), axis=1)
    for index in range(len(displacement)):
        end = min(index + 5, len(displacement))
        required = min(3, end - index)
        if np.count_nonzero(displacement[index:end] >= 2.0) >= required:
            return index, float(timestamps[index])
    return None, None


def aligned_frames(directory, limits, views, mode="hand", fps=FPS, image_size=0):
    joints, jt = read_log(directory / "joints.jsonl")
    camera, ct = read_log(directory / "camera.jsonl")
    angles = np.asarray([row["angle_deg"] for row in joints])
    if angles.shape != (len(jt), 6) or not np.isfinite(angles).all():
        raise ValueError(f"{directory.name} 缺少有效的六轴角度")
    if np.any(np.diff(jt) > 250):
        raise ValueError(f"{directory.name} 关节记录有超过 250 ms 的空档")
    capture_times = camera_timestamps(directory, camera, ct, views)
    if mode == "teleop":
        commands = np.asarray([row.get("action_deg") for row in joints], dtype=np.float64)
        if commands.shape != angles.shape or not np.isfinite(commands).all():
            raise ValueError(f"{directory.name} 缺少从臂实际发送的六轴目标")
        check_actions(directory, commands, limits)
        onset_index, onset_time = teleop_motion_onset(commands, jt)
        if onset_index is None:
            raise ValueError(f"{directory.name} 全段没有检测到持续的主臂动作")
        # Keep the first moving camera frame and align both observations to the
        # nearest acknowledged follower state/action from that same teleop tick.
        selected = np.flatnonzero((ct >= onset_time) & (ct <= jt[-1]))
        if len(selected) < 3:
            raise ValueError(f"{directory.name} 同步帧太少")
        observed = (len(selected) - 1) * 1000 / (ct[selected[-1]] - ct[selected[0]])
        gap_limit = 175 if fps == 10 else 3.0 * 1000 / fps
        if np.any(np.diff(ct[selected]) > gap_limit) or (fps >= 25 and observed < fps * .95):
            raise ValueError(f"{directory.name} 的双摄频率不稳定（实测 {observed:.1f} FPS，目标 {fps} FPS）")
        servo_indices = nearest_indices(jt, ct[selected])
        if np.any(np.abs(capture_times[selected] - jt[servo_indices, None]) > (40 if fps >= 25 else 75)):
            raise ValueError(f"{directory.name} 的双摄画面与遥操作反馈时间无法同步")
        for camera_i, servo_i in zip(selected, servo_indices):
            yield (angles[servo_i].astype(np.float32), commands[servo_i].astype(np.float32),
                   frame_images(directory, camera[camera_i], views, image_size))
        return

    times = np.arange(max(jt[0], ct[0]), min(jt[-1], ct[-1]), 1000.0 / FPS)
    if len(times) < 3:
        raise ValueError(f"{directory.name} 同步帧太少")
    state = np.column_stack([np.interp(times, jt, axis) for axis in angles.T]).astype(np.float32)
    check_actions(directory, state[1:], limits)
    closest = nearest_indices(ct, times)
    if np.any(np.abs(capture_times[closest] - times[:, None]) > 75):
        raise ValueError(f"{directory.name} 的摄像头画面与关节时间无法同步")
    for i, frame_index in enumerate(closest[:-1]):
        yield state[i], state[i+1], frame_images(directory, camera[frame_index], views, image_size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--task", help="统一覆盖片段任务描述；手动示教需要指定")
    parser.add_argument("--mode", choices=("hand", "teleop"), default="hand")
    parser.add_argument("--image-size", type=int, default=0, help="optional square image size, e.g. 224; preserves aspect ratio with black padding")
    args = parser.parse_args()
    if args.image_size not in (0, 224):
        parser.error("--image-size must be 0 or 224")
    from lerobot.datasets import LeRobotDataset

    policy = json.loads((Path(__file__).resolve().parents[1] / "hardwarePolicy.json").read_text())
    limits = np.asarray(policy["jointLimits"])
    episodes = []
    curation_rows = []
    views = None
    dataset_fps = None
    for directory in args.episodes:
        recorded_views = episode_views(directory, skip_incomplete=(args.mode == "teleop"))
        if recorded_views is None:
            continue
        if views is not None and recorded_views != views:
            parser.error("请将旧单相机示教与双相机示教分别导出")
        metadata = json.loads((directory / "episode.json").read_text())
        if metadata.get("mode", "hand") != args.mode:
            parser.error(f"{directory.name} 的录制方式与 --mode {args.mode} 不匹配")
        fps = metadata.get("fps", FPS)
        if fps not in (10, 25, 30) or (args.mode == "hand" and fps != FPS):
            parser.error(f"{directory.name} 的记录帧率不受支持：{fps}")
        if dataset_fps is not None and fps != dataset_fps:
            parser.error("不同帧率的片段需要分别导出")
        dataset_fps = fps
        value = args.task if args.task is not None else metadata.get("task")
        task = value.strip() if isinstance(value, str) else ""
        if not task:
            parser.error(f"{directory.name} 需要提供 --task 或录制时填写任务描述")
        views = recorded_views
        episodes.append((directory, task))
    if not episodes:
        parser.error("没有可导出的示教片段")
    features = {
        "observation.state": {"dtype":"float32", "shape":(6,), "names":JOINTS},
        "action": {"dtype":"float32", "shape":(6,), "names":JOINTS},
        **{f"observation.images.{view}": {
            "dtype":"image", "shape":((args.image_size, args.image_size, 3) if args.image_size else IMAGE_SHAPES[view]), "names":["height","width","channels"],
        } for view in views},
    }
    if args.output.exists():
        parser.error(f"输出已存在：{args.output}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    repo_id = "local/genki-teleop" if args.mode == "teleop" else "local/genki-hand-teaching"
    rejected = []
    with TemporaryDirectory(prefix=".lerobot-export-", dir=args.output.parent) as temp:
        staged = Path(temp) / "dataset"
        dataset = LeRobotDataset.create(repo_id=repo_id, fps=dataset_fps, features=features,
                                        root=staged, robot_type="genki_arm", use_videos=False,
                                        image_writer_threads=2, video_backend="pyav")
        state_rows = []
        try:
            for episode, task in episodes:
                print(f"导出 {episode.name}", flush=True)
                joints, joint_times = read_log(episode / "joints.jsonl")
                actions = np.asarray([row.get("action_deg") for row in joints], dtype=np.float64)
                onset_index, onset_time = teleop_motion_onset(actions, joint_times) if args.mode == "teleop" else (0, float(joint_times[0]))
                episode_states = []
                before_frames = dataset.meta.total_frames
                try:
                    for state, target, images in aligned_frames(episode, limits, views, args.mode, dataset_fps, args.image_size):
                        dataset.add_frame({"observation.state":state, "action":target, **images, "task":task})
                        episode_states.append({"frame_index":before_frames + len(episode_states),
                                               "observation.state":state.tolist(),
                                               "action":target.tolist(),"task":task})
                    dataset.save_episode()
                except Exception as error:
                    dataset.clear_episode_buffer()
                    rejected.append({"episode":episode.name,"reason":str(error)})
                    print(f"排除 {episode.name}：{error}",flush=True)
                    continue
                state_rows.extend(episode_states)
                start_delay = max(0, (onset_time - joint_times[0]) / 1000) if onset_time is not None else 0
                curation_rows.append({
                    "episode":episode.name,
                    "original_task_label":json.loads((episode / "episode.json").read_text()).get("original_task_label"),
                    "task":task,
                    "kept_frames":len(episode_states),
                    "frames_before_this_episode":before_frames,
                    "trimmed_initial_wait_seconds":round(start_delay,3),
                })
        finally:
            dataset.finalize()
        if dataset.meta.total_episodes < 1:
            parser.error("没有片段通过预处理与对齐校验")
        staged.rename(args.output)
    manifest = {
        "mode":args.mode,
        "fps":dataset_fps,
        "complete_source_episodes":len(episodes),
        "exported_episodes":len(curation_rows),
        "rejected_episodes":rejected,
        "idle_trim_rule":"In teleop mode, align from the first point where max joint target displacement from the initial target reaches 2 degrees and persists for at least 3 of the next 5 samples.",
        "episodes":curation_rows,
    }
    (args.output / "genki-curation.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+"\n")
    with (args.output / "dataset-state-angles.jsonl").open("w") as sidecar:
        for row in state_rows:
            sidecar.write(json.dumps(row,ensure_ascii=False)+"\n")
    print(f"LeRobot 数据已保存到 {args.output}")


if __name__ == "__main__":
    main()
