# Git 工作约定

- 用户已授权：每次完成已获授权的代码修改任务并通过相关检查后，自行创建 Git commit，无需再次询问。
- 提交信息应写清具体功能；在 README 中维护启动、使用方法和必要限制，最终回复给出验证结果与提交编号。
- 此授权不扩大代码修改任务的范围，不包含推送远端、重写历史或丢弃用户改动。

# 项目上下文

- 先读 `docs/AGENT_HANDOFF.md`，再看 `docs/ARCHITECTURE.md` 和对应子文档。
- 本仓库是 `视频资料/代码/urdf_learn` 的公开代码仓库；不是整个 175GB 项目目录。
- `teaching_recordings/` 下的数据、模型、checkpoint、视频不提交；不要把它们加入 git。
- 本机完整项目在 `/home/chen/项目/黑马机械臂`；LeRobot 源码在同级 `robotarm/lerobot`，不在本仓库。
- 当前优先级：训练 227 段 224 数据的两任务 LoRA，并做 held-out/实机评估；不要继续用旧的 25k USB+排球模型冒充当前结果。
- 网页推理、MuJoCo 场景和物理抓取的限制见 `docs/`，不要重复声称“已稳定抓取”或“已训练可用”。
- 代码修改完成后 commit 并 push 到 `origin/main`；数据/密钥绝不提交。
