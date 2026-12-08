# 架构 / 数据流

## 网页控制

```text
浏览器 (index.html + Three.js + 各 panel)
  │ WebSocket /hardware-ws
  ▼
hardwareServer.js (Node, Vite plugin)
  │ JSON line protocol over stdin/stdout
  ▼
python/servo_worker.py  -> Feetech STS3215 串口
  │
  └─ teaching_camera.py -> front/wrist 相机
```

- `hardwareServer.js` 管理串口、遥操作、录制、ACT/π0.5 worker、预览图。
- `servo_worker.py` 负责串口事务、位置/速度/加速度、读状态。
- `teaching_camera.py` 负责双摄采集，输出 base64 帧和时间戳。
- 录制写入 `teaching_recordings/teleop/episode-*`：
  - `camera.jsonl`：front/wrist 图像路径 + 时间戳
  - `joints.jsonl`：角度、原始位置、从臂目标
  - `episode.json`：任务、fps、相机、complete/discarded、错误
  - `frames/front`、`frames/wrist`

## 模型推理

- ACT：`python/act_inference.py`，`actInferenceService.js`
- π0.5：`python/pi05_inference.py`，`pi05InferenceService.js`
- 共同点：25 FPS 动作队列，`select_action` 内部 chunk，网页下发六轴目标。
- π0.5 需要 base + LoRA adapter + tokenizer + 3 路相机（2 实拍 + 1 empty）。
- 模型扫描：`act-*` 和 `pi05-*` 两组 checkpoint。

## 数据到训练

```text
teleop raw episodes
  → export_teaching_lerobot.py --mode teleop --image-size 224
  → LeRobotDataset (2 cameras, 6D state/action, 2 tasks)
  → pi0.5 LoRA / full fine-tune
  → adapter / checkpoint
  → web π0.5 inference
```

- 原始 25 FPS，导出对齐相机和最近舵机帧。
- 导出会裁掉初始等待，并拒绝双摄偏差 >50ms、相机频率不足等片段。
- 224 导出使用保持宽高比 + 黑边 padding，匹配 π0.5 的 `resize_with_pad`。

## 仿真

```text
MuJoCo XML + STL/URDF
  → view_scene.py / render_scene.py / scripted_pick.py
  → 单物体 A4 + 盒子 + 机械臂
  → 渲染图片 / 未来生成仿真 episode
```

- 视觉 URDF 没有 collision/inertial；仿真里额外加简化碰撞、两指滑轨。
- 当前抓取是脚本/运动学 bootstrap，不是稳定物理接触抓取。
