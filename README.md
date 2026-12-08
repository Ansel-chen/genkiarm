# GenkiArm

GenkiArm 是一套 6 轴机械臂项目，包含：

- 网页控制与 3D 可视化
- 主从臂遥操作、双摄录制
- ACT / π0.5 推理与训练脚本
- MuJoCo A4 抓放仿真场景
- LeRobot 数据导出与训练辅助工具

## 目录

```text
playground/playground/                网页、硬件服务、遥操作、推理与训练脚本
playground/playground/public/URDF/    机械臂 URDF 与 STL
playground/playground/python/         ACT/π0.5 推理、导出、仿真辅助
playground/playground/sim_mujoco/     MuJoCo 场景、脚本抓放、查看器
```

## 快速开始

网页与硬件服务：

```bash
cd playground/playground
npm install
npm run dev
```

MuJoCo 仿真：

```bash
conda create -n mujoco python=3.11 -y
conda activate mujoco
pip install mujoco trimesh pillow numpy
python playground/playground/sim_mujoco/view_scene.py --object ball
```

训练相关环境和 π0.5 说明见：

- `playground/playground/PI05_GENKIARM_PLAN.md`
- `playground/playground/python/train_pi05_lora.sh`

## 不包含的数据

本仓库只包含代码、URDF/STL 和仿真渲染图。

以下内容因体积和隐私原因没有上传：

- `teaching_recordings/`：实机遥操作数据、数据集、模型权重、checkpoint
- 本地 conda/venv 环境
- 训练输出和缓存

因此，复现训练需要自行准备 LeRobot 0.7.1、π0.5 base 和本地采集的数据。

## 说明

- 仓库为公开代码仓库。
- 修改代码后请提交并推送，保持仓库更新。
