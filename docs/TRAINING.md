# π0.5 训练

## π0.5 是什么

- VLA：Vision-Language-Action
- 预训练：大规模异构机器人/视觉语言数据
- 微调：在任务示范上做**模仿学习/行为克隆**，动作头使用 flow matching
- 不是 RL；没有奖励函数

## LoRA vs 全量

| 方式 | 可训练参数 | 显存 | 数据建议 |
|---|---:|---:|---:|
| LoRA r32 | 约 2.7M | 10–20GB | 几十–几百段 |
| LoRA r64 | 约 5.4M | 20GB 左右 | 几百段 |
| 冻结 VLM | 约 0.7B | 40–80GB | 500+ |
| 全量 | 4.14B | 80GB | 500–1000+ |

当前 227 段：**LoRA 优先**，不要全量。

## 数据

- `teaching_recordings/lerobot-teleop-ball-tape-224-20261208`
- 227 episodes（排球 114、透明胶 113）
- 53,181 frames
- 224×224 front/wrist
- 2 tasks
- 4.87GB

`complete` 不等于成功；训练前应抽查/筛选。

## batch/epoch

```text
实际 epoch = steps × batch / 训练帧数
```

227 段约 4 万训练帧：

| batch | 5k steps | 10k steps |
|---:|---:|---:|
| 1 | 0.12 | 0.25 |
| 8 | 1.0 | 2.0 |
| 16 | 2.0 | 4.0 |
| 32 | 4.0 | 8.0 |

本地 batch1 10k 步只有约 0.25 epoch，效果会很有限。  
A800 80GB batch16 5k–10k 更合理。

## 推荐参数

```text
LoRA r=32, alpha=32
LR=2.5e-4（batch16 可到 5e-4）
batch=1（4060 Ti）/ 16（A800）
steps=5000–10000
eval_steps=1000–2000
bf16 + gradient checkpointing
freeze_vision_encoder=true
train_expert_only=true
empty_cameras=1
n_action_steps=10
```

## 已知结果

- `pi05-lora-multi-25k`：旧 USB+排球，25k 步，batch1，eval 0.0419，MAE USB 7.33°/排球 10.95°；**不可用**，只证明管线。
- 当前 227 段还没有 adapter。
- 训练时不要只看 train loss；要看 held-out 动作误差和实机闭环成功率。

## 评估

1. 按任务/位置留出 10%
2. held-out loss + 动作 MAE
3. 实机短程 rollout，记录成功/失败
4. 失败片段做人纠正，加入数据再训
