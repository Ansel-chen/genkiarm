"""Run the official LeRobot ACT trainer against a local dual-camera dataset."""
import argparse
import json
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--steps", type=int, default=5000)
    parser.add_argument("--batch-size", type=int, default=4)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    args = parser.parse_args()
    if args.steps < 1 or args.batch_size < 1 or args.workers < 0:
        parser.error("训练步数和批量必须大于 0，加载进程数不能为负")
    if args.output.exists():
        parser.error(f"请指定新的训练输出目录：{args.output}")
    metadata_path = args.dataset / "meta" / "info.json"
    if not metadata_path.is_file():
        parser.error(f"找不到 LeRobot 数据集信息：{metadata_path}")
    info = json.loads(metadata_path.read_text())
    features = info.get("features", {})
    expected = {
        "observation.state": [6],
        "action": [6],
        "observation.images.front": [480, 640, 3],
        "observation.images.wrist": [640, 480, 3],
    }
    if any(features.get(name, {}).get("shape") != shape for name, shape in expected.items()):
        parser.error("需要包含前视、腕部相机和六轴状态/动作的 GenkiArm 数据")
    if info.get("total_episodes", 0) < 1:
        parser.error("数据集里没有完整片段")
    command = [
        sys.executable, "-m", "lerobot.scripts.lerobot_train",
        "--dataset.repo_id=local/genki-teleop",
        f"--dataset.root={args.dataset.resolve()}",
        "--policy.type=act", f"--policy.device={args.device}", "--policy.push_to_hub=false",
        f"--output_dir={args.output.resolve()}", f"--job_name={args.output.name}",
        f"--steps={args.steps}", f"--batch_size={args.batch_size}", f"--num_workers={args.workers}",
        "--trackio.enable=false", "--env_eval_freq=0",
        "--save_freq=1000", "--log_freq=50",
    ]
    os.execv(sys.executable, command)


if __name__ == "__main__":
    main()
