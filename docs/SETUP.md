# 环境与安装

## 本机环境清单

| 环境 | 用途 | 关键版本 |
|---|---|---|
| `pi05` | π0.5 训练/推理 | Python 3.12.16, torch 2.15+cu132, transformers 5.22.2, peft 0.22.0, datasets 5.2.0, accelerate 1.16.0, lerobot 0.7.1 |
| `LeRobot` | 数据导出/检查 | LeRobot 0.7.1 |
| `arm-servo` | 串口舵机 worker | Feetech SDK 依赖 |
| `mujoco` | MuJoCo 仿真 | Python 3.11, mujoco 4.1.0, trimesh 5.2.2 |

本地 π0.5 base/tokenizer：

```text
playground/playground/teaching_recordings/pi05_base
playground/playground/teaching_recordings/pi05_tokenizer
playground/playground/teaching_recordings/pi05_base_local
```

这些都不在 git。

## LeRobot 源码

本仓库不包含 LeRobot 源码。本机路径：

```text
/home/chen/项目/黑马机械臂/视频资料/代码/robotarm/lerobot
```

需要 LeRobot 0.7.1（或兼容分支），然后：

```bash
pip install -e ".[pi,peft,training]"
```

## 云上（AutoDL）实际尝试

- 实例：A800 80GB PCIe，1TB RAM，30GB 系统盘 + 50GB 数据盘
- 基础镜像：Python 3.12.3，torch 2.8.0+cu128
- 已成功安装：transformers 5.22.2、peft 0.22.0、datasets 5.2.0、accelerate 1.16.0、lerobot 0.7.1
- 失败原因：
  - 本地上行约 0.6MB/s，单流/并行 SSH 都中断
  - HF 账号出口限额，base 下载被限流
  - 最终实例已停，未开始训练

建议以后云训练使用：

1. 对象存储 OSS/COS multipart 上传数据集和 bf16 base
2. AutoDL 从对象存储下载
3. 国内模型镜像或换 HF token
4. 不要再用 4 路 SSH rsync

## 训练启动

本地：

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

云上（32/80GB，显存足够时）：

```bash
PI05_CGROUP=0 \
PI05_LOWMEM=1 \
PI05_BATCH=16 \
... bash python/train_pi05_lora.sh
```
