# GenkiArm π₀.₅ 训练准备清单

更新日期：2026-12-07。本文按本机 LeRobot `pi05_base` 配置和当前数据集检查结果整理。基础权重已下载并校验：文件大小为 14,467,165,872 字节，SHA-256 与 Hugging Face 文件清单一致，LeRobot 可读取 `pi05` 配置及三相机输入特征。PaliGemma tokenizer 访问许可现已生效，六个 tokenizer/processor 文件已下载；`tokenizer.json` 可解析，含 257,152 个词表项。80,000 步 ACT 训练已完成，最终 checkpoint 是 `teaching_recordings/act-teleop-80000/checkpoints/080000/pretrained_model`；该模型用测试双摄画面完成了离线推理 smoke check 并返回有限六轴动作，没有驱动实机。Pi0.5 训练尚未启动：已建隔离环境 `pi05` 并验证 LoRA 结构，但本机 15 GB 内存无法完成 14 GB fp32 checkpoint 的整表加载（进程被 OOM kill）；16 GB 显存也不适合完整 LoRA 训练。

## 现有数据

- 数据集：`teaching_recordings/lerobot-teleop-curated-20261206`
- 54 段、11,626 帧、25 FPS；单一任务标签：`将蓝黄球从绿色标记区放入白色盒子`
- 图像：`observation.images.front` 为 480×640 RGB；`observation.images.wrist` 为 640×480 RGB
- 状态与动作：`observation.state`、`action` 均为六维 `float32`，采集/导出脚本以舵机角度（度）记录
- `meta/stats.json` 已包含状态和动作的 `q01`、`q99`，符合 Pi0.5 默认量化归一化所需字段

这批数据可作为首次 Pi0.5 微调的试验集。它只有一种任务和相对有限的场景变化；后续应增加物体起始位置、朝向、夹取角度、放置点和起始关节姿态的变化，并保留同步、完整、成功的示范。先不把失败演示混入行为克隆训练集；若之后做人工纠正式数据收集，再按 LeRobot 的 HIL/DAgger 流程另行标记和处理。

## Pi0.5 输入适配

本机下载到的 `lerobot/pi05_base` 配置包含三个视觉输入槽：

- `observation.images.base_0_rgb`
- `observation.images.left_wrist_0_rgb`
- `observation.images.right_wrist_0_rgb`

现有两路画面建议映射为：

```json
{
  "observation.images.front": "observation.images.base_0_rgb",
  "observation.images.wrist": "observation.images.left_wrist_0_rgb"
}
```

训练时设置 `--policy.empty_cameras=1`，由 LeRobot 为第三个视角补充空槽；这样保留预训练模型的三视角输入结构。官方配置将图像处理到 224×224。Pi0.5 默认 `max_state_dim` 和 `max_action_dim` 为 32，较短的六维状态/动作会补齐后处理，因此当前六轴格式可以作为候选输入，不需要伪造额外关节。

任务文本从 LeRobot `task` 列进入 Pi0.5 提示词。第一轮继续使用当前稳定任务描述；扩充数据时，每段标注真实执行的任务，不要给同一动作随意换成含义不同的指令。

命令行映射约定是“数据集键 → checkpoint 键”；训练时用 `--policy.pretrained_path` 加载权重、`--policy.type=pi05` 创建数据集对应配置，并传入 `--rename_map` 与 `--policy.empty_cameras=1`。训练前先跑一个小批次，确认图像槽、任务文本、六维状态/动作归一化以及反归一化输出都匹配，再开完整训练。官方说明 Pi0.5 默认要求状态和动作统计中有 `q01`/`q99`；本地数据目前已有这些字段，但应在预检时检查其范围和异常值。


## 本机 LoRA 环境与加载限制（2026-12-07）

- 隔离 Conda 环境：`pi05`（从 `LeRobot` 克隆，Python 3.12.16，torch 2.15.0+cu132，CUDA 可用，LeRobot 0.7.1 editable）
- 新增依赖：`transformers 5.22.2`、`tokenizers 0.23.3`、`peft 0.22.0`、`scipy 1.18.1`、`sentencepiece 0.2.3`
- `tokenizers` 是 HuggingFace 的 Python 包（Rust 实现），`transformers` 依赖它；`teaching_recordings/pi05_tokenizer` 不是包，而是 PaliGemma 的 tokenizer **数据文件**。本地 tokenizer 已用 `AutoTokenizer.from_pretrained` 读通，`GemmaTokenizer` 词表 257,152。
- LoRA 用 LeRobot 原生 PEFT：`--peft.method_type=LORA`、`--peft.r=16`、`--peft.lora_alpha=32`。pi0.5 默认目标是 action expert 的 q/v 和 `action_in_proj`/`action_out_proj`/`time_mlp_*`；meta device 验证可训练参数约 **1.35 M / 4.14 B（0.03%）**，base 全部冻结。
- 本地 tokenizer 适配：`python/prepare_pi05_local_checkpoint.py` 生成 `teaching_recordings/pi05_base_local`（权重软链，不复制 14 GB；`policy_preprocessor.json` 的 tokenizer 指向本地目录）。`make_pre_post_processors` 可在离线环境加载。
- LoRA 启动脚本：`python/train_pi05_lora.sh`，包含 `bfloat16`、gradient checkpointing、`empty_cameras=1`、两路相机 rename_map、`eval_split=0.1` 和 LoRA 参数。
- **本机已打通（2026-12-07）**：新增 `python/pi05_lowmem_loader.py`，在 meta device 构造、`to_empty` 到 GPU、逐 tensor 流式加载，并把 lerobot/pi05_base 的 `vision_tower.vision_model.*` 键映射到当前模型的 `vision_tower.*`。在 14 GB cgroup 下 1 步、20 步 LoRA 训练均成功；GPU 约 9.16 GB，20 步后 1.1 s/step，checkpoint 是 LoRA adapter（约 49 MB）。`python/train_pi05_lora.sh` 默认启用该 loader 和 14 GB cgroup 包装。
- 本机建议先跑 500–1000 步 baseline（约 10–20 分钟），再决定 5k–15k 步；16 GB 显存可跑 LoRA，但不要同时跑 ACT 推理。全参微调仍不适合本机，≥40 GB 显存/≥64 GB 内存的云机更适合大规模训练。


## 排球 / U 盘数据与本机 LoRA baseline（2026-12-07）

- 排球：73 段原始，67 完整，6 废弃；导出 **60 段**、14,160 帧、25 FPS、2 相机、6.0 GB；7 段因双摄实测 22–24 FPS 被拒。位置覆盖 A4 大部分区域，但没有均匀铺满 4×5 网格。
- U 盘：82 段原始，68 完整，10 废弃，4 未完成（6 号舵机电压 4.5–4.9 V）；导出 **68 段**、25,084 帧、25 FPS、2 相机、11.1 GB，0 拒绝。任务 `u盘放入盒中`，动作/状态 q01/q99 正常，双摄同步 p95 37.6 ms。
- U 盘数据里机器人确实完成了抓取和搬运；最后几帧常见人手进入盒子做调整，建议训练前把尾部 0.5–1 s 剪掉，或至少不要把“人手放置”的片段标成功。
- 本机 U 盘 LoRA baseline：`teaching_recordings/pi05-lora-usb-1000`，68 段按 61/7 分训练/验证，1000 步，r=32/alpha=32，LR 2.5e-4，GPU 9.18 GB，约 1.2 s/step，训练约 14 分钟；训练 loss 从约 0.3 降到 0.056，adapter 约 11 MB。**这是管线 baseline，不是成功率结论**：1000 步只相当于 0.04 epoch，且没有做 held-out 成功评估。
- 数据量结论：U 盘 68 段、排球 60 段都只够第一轮 LoRA；建议每个物体 150–250 段，5–8 类物体 500–800 段。排球和 U 盘目前是两个独立数据集，下一步可用 `aggregate_datasets` 合并做多任务语言条件训练。
- A100 40 GB：用同一低内存 loader（`PI05_CGROUP=0 PI05_LOWMEM=1`），LoRA batch 8–16、5k–10k 步、r=32–64、LR 2.5e-4–1e-3；68 段不建议做全量微调。
## 训练环境和硬件

LeRobot 文档将 Pi0.5 列在大型 VLA 的显存级别，估算约 24–40 GB；本机 RTX 4060 Ti 16 GB 可以跑 LoRA（低内存 loader 已验证），但不适合全参微调或大 batch。官方提供的 Pi0.5 示例使用 `bfloat16`、gradient checkpointing；仅训练 action expert、冻结视觉/语言部分能进一步降低显存，但不能据此保证 16 GB 卡可运行。全参或大 batch 仍建议至少 40 GB 显存；本机 LoRA 实测约 9.16 GB 显存、1.1 s/step，见上文。

以当前 11,626 帧、batch size 4 粗算，一轮约 2,907 个 optimizer steps，五轮约 14,535 steps。先完成 500 步输入/显存基准，再用约五轮作为首轮训练目标；依据验证回放效果决定是否延长，不直接照抄 30,000 步示例。远程 GPU 会涉及费用与数据传输；未经用户明确同意，不上传本地数据或启动计费云作业。

首轮运行参数方向（在合适的 GPU 和 tokenizer 授权就绪后，再用安装的 LeRobot CLI 核实完整参数）：

```text
policy.type=pi05
policy.pretrained_path=<本地 lerobot/pi05_base 目录>
dataset.root=<本地 Pi0.5 适配数据集目录>
policy.empty_cameras=1
policy.n_action_steps=10
policy.gradient_checkpointing=true
policy.dtype=bfloat16
policy.freeze_vision_encoder=true
policy.train_expert_only=true
batch_size=4
steps≈14500（按当前帧数的约五轮估算）
rename_map=<上面的两路相机映射>
```

这些是预检通过后的试验配置，不是已执行训练命令。官方推荐完整微调时还可训练 VLM 与视觉编码器，但对当前目标先冻结大部分预训练骨干，以便评估数据适配和资源需求。

## 要不要搭虚拟平台

不需要先搭仿真才能用示范数据微调 Pi0.5。Pi0.5 训练直接使用 LeRobot 格式的图像、状态、动作和任务文本。仿真可以帮助做无风险的闭环评估，但网页里的 Three.js 机械臂展示不是带碰撞、摩擦和夹取物理的仿真环境；若要用仿真，需要另建与 GenkiArm 关节、夹爪、相机和任务场景匹配的物理环境。

真机推理是另一项适配工作：LeRobot 建议 Pi0.5 使用 RTC，在推理生成下一动作块时衔接当前动作块，减少延迟带来的停顿或跳变。当前网页只实现 ACT 推理；Pi0.5 要加入网页模型选择，还需 Pi0.5 processor、三视角空槽映射、RTC 动作队列、GenkiArm 输出/限位适配和无负载验证。

## 未完成前置项

1. 已完成：`teaching_recordings/pi05_base/model.safetensors` 已核对官方文件大小和 SHA-256；显式导入 LeRobot Pi0.5 配置类后确认 `config.type=pi05`、相机槽位可读。本机尝试加载时因 15 GB 内存不足以容纳完整 fp32 state dict 被 OOM kill，尚未进入训练前向。
2. 已完成：账号获准访问 [PaliGemma 3B tokenizer](https://huggingface.co/google/paligemma-3b-pt-224)，必需 tokenizer/processor 文件下载到 `teaching_recordings/pi05_tokenizer/`。未将 token 保存到代码或仓库。
3. 已完成：隔离环境 `pi05` 已安装 `transformers`/`tokenizers`/`peft`/`scipy`/`sentencepiece`，LoRA 结构在 meta device 验证通过（约 1.35 M 可训练参数）；本机加载仍受 15 GB 内存限制。
4. 进行中：本机低内存 loader 已通过 1/20 步 smoke；下一步用 `PI05_STEPS=500` 跑 baseline，评估 held-out 集后再决定是否扩到 5k–15k 步或转云机。

## 官方资料

- [LeRobot Pi0.5 策略与训练](https://huggingface.co/docs/lerobot/pi05)
- [LeRobot rename_map 与空相机](https://huggingface.co/docs/lerobot/rename_map)
- [LeRobot 训练硬件指南](https://huggingface.co/docs/lerobot/main/hardware_guide)
- [LeRobot RTC 推理](https://huggingface.co/docs/lerobot/rtc)
