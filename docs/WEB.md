# 网页、遥操作与推理

## 启动

```bash
cd playground/playground
npm install
npm run dev
```

默认 `http://127.0.0.1:5173/`。

- `hardwareServer.js`：串口、遥操作、录制、ACT/π0.5 worker
- `python/servo_worker.py`：Feetech STS3215
- `python/teaching_camera.py`：双摄
- `actInferencePanel.js` / `actInferenceService.js`：ACT/π0.5 面板
- `python/pi05_inference.py`：π0.5 推理 worker

## π0.5 推理

- 扫 `teaching_recordings/pi05-*/checkpoints/*/pretrained_model`
- 需要 `adapter_config.json`、`adapter_model.safetensors` 和本地 base
- 任务选择：`u盘放入盒中` / `排球放入盒中`
- 默认选择旧的 024000 multi-task checkpoint；不是当前 227 段数据训练结果
- 停止按钮沿用 ACT 的“停止并保持”
- 没有额外速度限幅；舵机原生速度
- 重启 Vite/硬件服务会断串口，可能释放力矩；机器人保持时不要重启

## 注意

网页 ACT/π0.5 是推理执行，不会自动训练。当前没有用 227 段数据训练出的 adapter。
