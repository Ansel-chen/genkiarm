# 动作库

所有动作都以 JSON 文件保存在本目录，共用 `run_action.py` 播放。
先在项目目录运行 `npm run dev`，打开仿真网页，等待模型加载完成和 WebSocket 连接。
Python 环境需要安装项目 `python/requirements.txt` 中的依赖。

以下命令在项目目录（本目录的上一层）执行。**`--url` 必须与正在看的网页端口相同**，
以网页面板显示的地址为准；网页打开 5173，就不能向 5174 发命令。

```bash
# 查看所有动作 / 离线验证动作
python3 actions/run_action.py --list
python3 actions/run_action.py nod --dry-run

# 点头一次（默认）
python3 actions/run_action.py nod --url ws://127.0.0.1:5173/servo-ws

# 点头三次
python3 actions/run_action.py nod --cycles 3

# 一直点头，按 Ctrl+C 停止
python3 actions/run_action.py nod --cycles 0

# 两倍速，点头五次；也可以 --speed 0.5 半速
python3 actions/run_action.py nod --cycles 5 --speed 2
```

`--cycles` 默认 1，0 表示无限循环，只接受非负整数。
`--speed` 是整个动作的速度倍率，同时缩放运动时间和停留时间。
`--hz` 为目标发送频率，默认 20 Hz；实际频率受到网络和浏览器执行确认往返耗时影响。
可以从其他工作目录用脚本的绝对路径运行，默认动作仍从本目录查找。

## 点头的定义

`nod.json` 先将模型设置为预备姿态 `[0, 0, 40, 20, 0, 0]`，**2 号大臂归零并保持 0°**，
再让 **4 号腕部俯仰**连续运动 `20° → 40° → 20°`，始终在正角度 **20°～40°** 之间点头，其余五个关节保持不变。
这里把腕部和末端当作“头部”；不是让整个机械臂上下平移。
一次包括低头和抬头，默认约 2 秒。关键帧的 `hold` 均为 0，不额外停留；经过中间 30° 时直接继续运动，端点转向仍保留缓入缓出。
循环次数指完整动作次数；每次结束回到预备姿态，不会累加角度。
有限循环完成后保持最后姿态，Ctrl+C 会停止发送并保持最近一次已应用姿态。

**开始播放时会直接切换到预备姿态**。当前协议没有查询模型当前角度的接口，因此不会假设当前姿态再做初始插值。
后续关键帧使用三次缓入缓出曲线插值，所有变化的关节共享同一个进度，在每一段同时到达。
播放脚本发送的是已经插值好的即时角度（`smooth=False`），不再叠加浏览器的速度限制；
网页速度滑块不影响动作库播放，请使用 `--speed`。

## 新增动作

复制 `nod.json` 为另一个名字，例如 `wave.json`，修改后即可运行：

```bash
python3 actions/run_action.py wave --cycles 3
```

动作格式：

```json
{
  "name": "动作名称",
  "description": "动作说明",
  "start_pose": [0, 0, 40, 20, 0, 0],
  "keyframes": [
    {
      "label": "第一段",
      "angles": [0, 0, 40, 40, 0, 0],
      "duration": 1.0,
      "hold": 0
    },
    {
      "label": "回到起点",
      "angles": [0, 0, 40, 20, 0, 0],
      "duration": 1.0,
      "hold": 0
    }
  ]
}
```

- `start_pose` 与每个 `angles` 都是完整六角度，依次为底座、大臂、小臂、腕俯仰、腕旋转、夹爪，范围 -90～90 度。
- `duration` 是从上一姿态运动到本关键帧的时长，单位秒，必须大于零。
- `hold` 是到达该关键帧后停留的时间，默认 0，必须非负。
- `name`、`start_pose`、非空 `keyframes`、每帧的 `angles` 和 `duration` 必填，说明与标签可选。
- 整个文件验证通过后才会连接和发送；非法角度、NaN、Infinity、负时长等会被拒绝。
- 为了循环衔接自然，建议最后一个关键帧与 `start_pose` 相同。如果不同，下一轮会从上一轮最后姿态开始插值，不会跳回 `start_pose`。

此动作库仅控制浏览器仿真，使用现有硬件连接互斥限制，不包含碰撞检测。
