# Agent Handoff / 项目交接

更新时间：2026-12-08 23:55（Asia/Shanghai）  
仓库：<https://github.com/Ansel-chen/genkiarm>  
可见性：PUBLIC

## 0. 先读什么

新 Agent 按这个顺序读：

1. 本文件
2. `docs/ARCHITECTURE.md`
3. `docs/SETUP.md`
4. `docs/TRAINING.md`
5. `docs/SIMULATION.md`
6. `docs/WEB.md`
7. `playground/playground/README.md`（网页/硬件/ACT/π0.5 的详细说明）
8. `playground/playground/PI05_GENKIARM_PLAN.md`

## 1. 项目一句话

GenkiArm 是一套自研 6 轴机械臂：主从臂遥操作采数据，LeRobot 导出数据集，ACT/π0.5 做模仿学习，网页负责 3D 监控、遥操作、录数据和模型推理。当前目标是让 π0.5 在实机上完成“A4 纸上的物体抓进纸盒”。

## 2. 重要边界

- **GitHub 仓库只放代码、URDF/STL、渲染图和文档。**
- **不包含** `teaching_recordings/` 下的实机数据、数据集、模型权重、checkpoint。
- 不要提交 `.safetensors`、`.pt`、视频、数据集、conda/venv、token、`.env`。
- 仓库是公开的；不要把用户隐私数据、原始照片、密钥上传。
- 本地完整项目目录约 175GB，GitHub 只托管其中 `视频资料/代码/urdf_learn` 这个 git 仓库。

## 3. 本机事实

- 工作机：Ubuntu 22.04，RTX 4060 Ti 16GB，约 15GB RAM，9GB swap。
- 完整项目路径：`/home/chen/项目/黑马机械臂`
- 代码仓库路径：`/home/chen/项目/黑马机械臂/视频资料/代码/urdf_learn`
- Web/硬件/训练脚本：`.../urdf_learn/playground/playground`
- 数据/模型目录：`.../playground/playground/teaching_recordings`（不在 git）
- LeRobot 本地 fork：`/home/chen/项目/黑马机械臂/视频资料/代码/robotarm/lerobot`（不在本仓库）

## 4. 硬件与场景

- 6 轴主从臂，Feetech STS3215 舵机，25 FPS 数据。
- 相机：front、wrist 两路；训练时 π0.5 用 `empty_cameras=1` 补第三路。
- 关节软件限位：`[-95,95], [-96,96], [-101,101], [-102,102], [-95,95], [-1,90]` 度；第 6 轴是夹爪。
- 场景：A4 纸 210×297mm；A4 左边伸出底座左缘约两指，下边距底座前缘约一指；白色纸盒约 100×100×60mm。
- 当前物体：直径 40mm 小球、晨光透明胶外径 50mm/内径 26mm/宽 18mm。
- **U 盘已从当前任务移除**，不再训练/仿真。
- 纸巾也已从仿真任务移除。

## 5. 数据现状（快照）

原始 teleop 任务（完整且未废弃）：

| 任务 | 完整 | 总录制 | 废弃 | 未完成 |
|---|---:|---:|---:|---:|
| `排球放入盒中`（小球） | 129 | 135 | 6 | 0 |
| `透明胶放入盒中` | 117 | 130 | 9 | 4 |
| `u盘放入盒中`（已弃用） | 68 | 82 | 10 | 4 |
| 旧绿框蓝黄球 | 55 | 55 | 0 | 0 |

已导出 224×224 数据集：

- 路径：`teaching_recordings/lerobot-teleop-ball-tape-224-20261208`
- **227 episodes**（排球 114、透明胶 113）
- **53,181 frames**，25 FPS，2 tasks
- **4.87GB**
- 246 段源数据中 **19 段被拒**，全部是双摄实测 22.1–23.7 FPS，低于 25 FPS 校验
- `complete` 不代表任务成功；采集时仍有人手尾部、低电压等问题，训练前需要抽查/筛选

## 6. 训练现状

### 已做过

- `pi05-lora-usb-1000`：旧 USB 单任务 1000 步，仅管线 smoke。
- `pi05-lora-multi-25k`：旧 USB 68 + 排球 60 的多任务，25k 步，batch1，约 11h48m；eval loss 0.0419；held-out MAE USB 7.33°、排球 10.95°。**不能作为当前可用策略**，且不含透明胶/新数据。
- 本机 4060 Ti 可以跑 LoRA，但 batch1 很慢；全量微调不可行。

### 还没做

- **当前 227 段 224 数据集还没有训练出 adapter。**
- 原计划 A800 80GB 云训练因本地上行和 HF 出口限额失败，实例已停。
- 没有当前数据集的 held-out 实机成功率。

### 推荐下一步

1. 先抽查 227 段成功率和尾部人手，必要时筛掉失败片段。
2. 本地或云上跑 LoRA：优先 r=32、LR 2.5e-4、batch 视显存、5k–10k 步、eval every 1000–2000。
3. 先看 held-out，再上实机；不要只看 train loss。
4. 透明胶 113 段偏少且难，后续补到 150+。

## 7. 软件环境（本机已测试）

`pi05` conda 环境：

```text
Python 3.12.16
torch 2.15.0+cu132
transformers 5.22.2
peft 0.22.0
datasets 5.2.0
accelerate 1.16.0
huggingface_hub 2.4.0
numpy 2.2.6
lerobot 0.7.1（本地 editable）
```

其他环境：

- `LeRobot`：数据导出/检查
- `arm-servo`：串口舵机 worker
- `mujoco`：Python3.11、mujoco 4.1.0、trimesh 5.2.2

LeRobot 源码不在本仓库：

```text
/home/chen/项目/黑马机械臂/视频资料/代码/robotarm/lerobot
```

## 8. 当前仿真状态

- MuJoCo 场景：`playground/playground/sim_mujoco/genkiarm_scene.xml`
- 查看器：`python sim_mujoco/view_scene.py --object ball|tape`
- 单物体脚本：`scripted_pick.py`
- 三阶段/序列图：`render_grasp_examples.py`
- URDF 是**纯 visual**：没有 collision/inertial，夹爪手指是后加的近似。
- 透明胶使用 50/26/18mm 环形视觉网格，碰撞仍用实心圆柱。
- 物体每次只激活一个，另一个移到远处。
- **物理两指夹持还没调稳**：小球会滑脱/被挤飞；当前 `scripted_pick.py` 的抬起/入盒是**运动学保持/放置**，不是真实接触抓取。
- Isaac Sim 未安装。本机 15GB RAM / 34GB 可用空间不满足官方建议；云机方案因传输失败暂停。

## 9. 网页与推理

- 网页：`playground/playground`，`npm run dev` 后 `http://127.0.0.1:5173/`
- ACT 与 π0.5 推理都已接入网页。
- π0.5 选择器会扫 `teaching_recordings/pi05-*/checkpoints/*/pretrained_model`；需要 adapter + base。
- π0.5 面板有任务选择：`u盘放入盒中` / `排球放入盒中`；U 盘任务已不推荐。
- 默认选中的是旧的 `pi05-lora-multi-25k` 024000 checkpoint，**不是当前 227 段数据训练的模型**。
- 停止按钮沿用 ACT 的“停止并保持”；没有额外速度限幅。
- 重启 Vite/硬件服务会断开串口、可能释放舵机力矩；采数据/机器人保持时不要随意重启。

## 10. 下一步优先级

1. 训练当前 227 段两任务 LoRA，产出 adapter。
2. 做 held-out 和实机闭环评估，记录成功/失败。
3. 透明胶补数据；必要时加人手纠正。
4. 继续调 MuJoCo 物理夹持，或只用仿真做增广。
5. 云训练要先解决传输：对象存储 multipart + 国内模型镜像，不要再用 0.6MB/s 单流。
