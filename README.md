# GenkiArm

GenkiArm 是一套自研 6 轴机械臂项目，覆盖：

- 网页控制、3D 可视化、主从臂遥操作
- 双摄录制与 LeRobot 数据集导出
- ACT / π0.5 推理
- π0.5 LoRA 模仿学习训练
- MuJoCo A4 抓放仿真

**公开仓库：** <https://github.com/Ansel-chen/genkiarm>

## 新 Agent 从这里开始

先读：

1. [docs/AGENT_HANDOFF.md](docs/AGENT_HANDOFF.md) —— 当前状态、路径、已完成/未完成、坑
2. [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) —— 网页/硬件/相机/训练/仿真数据流
3. [docs/SETUP.md](docs/SETUP.md) —— 环境、版本、云上尝试
4. [docs/TRAINING.md](docs/TRAINING.md) —— π0.5 LoRA、数据量、batch/epoch、已知结果
5. [docs/SIMULATION.md](docs/SIMULATION.md) —— MuJoCo 场景与限制
6. [docs/WEB.md](docs/WEB.md) —— ACT/π0.5 网页推理
7. [docs/ROADMAP.md](docs/ROADMAP.md) —— 下一步

机器可读快照：[docs/agent-context.json](docs/agent-context.json)

更详细的网页/硬件说明：

- [playground/playground/README.md](playground/playground/README.md)
- [playground/playground/PI05_GENKIARM_PLAN.md](playground/playground/PI05_GENKIARM_PLAN.md)

## 当前状态（2026-12-08）

- 已导出 224×224 两任务数据集：**227 段**，排球 114 + 透明胶 113，53,181 帧，4.87GB
- U 盘任务已移除
- 当前 227 段数据**还没有训练出可用 adapter**
- 旧 25k 多任务模型只证明管线，不是可用策略
- MuJoCo 场景可跑，但**物理两指夹持还没调稳**；脚本抬放是运动学 bootstrap
- AutoDL A800 80GB 云训练因本地上行和 HF 出口限额失败，实例已停

## 目录

```text
playground/playground/                网页、硬件服务、遥操作、推理与训练
playground/playground/public/URDF/    URDF + STL
playground/playground/python/         ACT/π0.5 推理、数据导出、训练辅助
playground/playground/sim_mujoco/     MuJoCo 场景与脚本
docs/                                 项目交接、架构、环境、训练、仿真、网页
```

## 快速开始

网页：

```bash
cd playground/playground
npm install
npm run dev
```

MuJoCo：

```bash
conda activate mujoco
python playground/playground/sim_mujoco/view_scene.py --object ball
```

π0.5 训练：

```bash
cd playground/playground
PI05_DATASET="$PWD/teaching_recordings/lerobot-teleop-ball-tape-224-20261208" \
PI05_STEPS=10000 \
PI05_BATCH=1 \
PI05_LORA_R=32 \
PI05_LORA_ALPHA=32 \
PI05_OPTIMIZER_LR=2.5e-4 \
PI05_EVAL_STEPS=2000 \
PI05_CGROUP=1 \
bash python/train_pi05_lora.sh
```

本机 batch1 很慢；当前数据量更适合 A800 40/80GB batch16。

## 不包含的数据

仓库只包含代码、URDF/STL、渲染图和文档。

以下内容因体积/隐私原因不提交：

- `teaching_recordings/`：实机数据、LeRobot 数据集、模型权重、checkpoint
- conda/venv 环境
- 训练输出、缓存
- 原始视频、采购资料、简历

复现训练需要自行准备 LeRobot 0.7.1、π0.5 base/tokenizer 和本地采集数据。

## 更新约定

修改代码后提交并推送到 `origin/main`：

```bash
git add ...
git commit -m "..."
git push
```

不要提交数据、模型、token 或个人隐私文件。详见 [AGENTS.md](AGENTS.md)。
