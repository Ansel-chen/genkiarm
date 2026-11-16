# 六舵机机械臂仿真器

支持手动角度输入、键盘控制，以及外部 Python 程序通过 WebSocket 更新浏览器里的 3D 模型。

## 快速启动

在本 README 所在目录（`playground/playground`）执行：

```bash
npm install
npm run dev
```

打开终端输出的网页地址，等待模型加载。**这一个命令同时启动网页和 WebSocket 服务，无需另开转发程序。**
默认网页地址为 `http://localhost:5173/`，WebSocket 为 `ws://127.0.0.1:5173/servo-ws`。
端口占用时 Vite 会选择下一个端口，以终端和网页面板显示的实际地址为准，Python 的 `--url` 也要同步修改。

Python 依赖建议安装在虚拟环境中：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r python/requirements.txt
```

打开网页后，在另一个终端发送六个角度（顺序为底座到夹爪）：

```bash
# 默认立即更新，可用于连续姿态同步
python python/arm_client.py 30 -20 40 -20 30 15

# 按网页速度设置平滑运动
python python/arm_client.py --smooth 30 -20 40 -20 30 15

# 连续运动演示：20 Hz，10 秒，结束后归零
python python/arm_client.py --demo --duration 10 --hz 20

# 如果实际网页使用 5174 端口
python python/arm_client.py --url ws://127.0.0.1:5174/servo-ws 30 -20 40 -20 30 15
```

## 动作库：点头、鞠躬和循环播放

动作统一存放在 `actions/` 文件夹，目前包含 `nod.json`（小幅点头）和 `bow.json`（鞠躬）。
打开仿真网页后，在本目录运行：

```bash
python3 actions/run_action.py --list                       # 列出动作
python3 actions/run_action.py nod --cycles 3               # 点头三次
python3 actions/run_action.py bow --cycles 1               # 鞠躬一次，最低点停 0.6 秒
python3 actions/run_action.py nod --cycles 0               # 无限循环，Ctrl+C 停止
python3 actions/run_action.py nod --cycles 3 --speed 0.5   # 半速点头三次
python3 actions/run_action.py nod --dry-run                # 只验证，不移动
```

默认连接 `ws://127.0.0.1:5173/servo-ws`。**务必与正在看的网页端口一致**，
其他端口通过 `--url ws://127.0.0.1:实际端口/servo-ws` 指定。
`--cycles` 默认 1、0 为无限循环；`--speed` 是速度倍率，默认 1；`--hz` 默认 20。
小幅点头：大臂 -1°～1°、小臂 38°～42°、腕部 24°～35°，低头 0.55 秒、抬头 0.65 秒，中途不停留，一次约 1.2 秒。
鞠躬保留原来的大幅度动作：大臂 -4°～4°、小臂 34°～46°、腕部 20°～40°，俯身 0.9 秒、最低点停 0.6 秒、起身 1.1 秒，一次约 2.6 秒。
两种动作均由 2、3、4 号关节同步配合，1、5、6 号关节保持 0°；`--speed` 会同时缩放运动和停留时间。
开始时会直接切换到动作定义的预备姿态，后续动作按关键帧插值运动。
动作播放速度由 `--speed` 控制，不受网页速度滑块影响。
完整格式与新增动作方法见 [actions/README.md](actions/README.md)。

## 浏览器实时显示夹爪指尖坐标

打开仿真后，右上角“夹爪指尖坐标”面板显示当前 **X / Y / Z，单位 mm**，青色圆点标出计算取点。
初始视角会自动容纳整条机械臂，便于看到末端标记。

- 直接调用现有 `python/kinematics.py` 的 `forward_kinematics`，由服务端常驻 Python 进程计算，没有另写一套前端公式。
- 手动角度控制、键盘、外部 Python 命令和动作库播放都会更新坐标，计算使用实际当前角度，而不是尚未到达的目标。
- 坐标面板在运动时约每秒更新 10 次，静止时不重复计算；指尖标记随模型逐帧运动。
- 坐标属于 **URDF Base 坐标系**，不包含前端整体旋转、15 倍放大和摆放高度；指尖沿用 Python 正解的活动手指几何取点，不是两指夹持中心。
- 为保持平滑运动的精度，正解查询不会将当前角度取整到 0.1°。

仍然只需要 `npm run dev` 启动，但坐标计算要求服务端的 `python3` 已安装 NumPy。
请在启动服务的 Python 环境里安装 `python/requirements.txt`。如果使用虚拟环境，可先激活再启动，或明确指定解释器：

```bash
# 在项目目录，使用已经安装依赖的 .venv
KINEMATICS_PYTHON=.venv/bin/python npm run dev
```

服务端默认使用 PATH 中的 `python3`；修改 `KINEMATICS_PYTHON` 后需重启 Vite 服务。
修改 URDF 或手指 STL 后也应重启服务，以刷新常驻 Python 进程中的模型缓存。
`npm run preview` 同样支持实时坐标；仅静态托管 dist 不提供 Python 正解服务。
Python 缺失、缺少 NumPy 或 WebSocket 断开时，面板会显示原因并将数值置为“—”，恢复后自动重新计算。

对照检查：全部关节归零时，面板应约为 `X=-12.770, Y=2.288, Z=515.005 mm`。

## 浏览器可视化逆解与固定指尖朝向绕动

右上角坐标面板下方新增“目标位置 · 逆解控制”，输入的 XYZ 仍为 **Base 坐标系 / mm**：

1. 输入目标，例如 **X=100、Y=50、Z=350**，点击“逆解并前往”。Python 从当前关节角度求近似解；成功后模型平滑运动，橙色球标出目标，界面实时显示位置误差。
2. 默认勾选“前往时保持 6 号夹爪开合”；其他五个关节参与求解。取消勾选后允许六个关节都变化。
3. 到达后，在“固定点动作”中选择默认的 **“夹爪朝向绕动”**，点击 **“锁定指尖并运行”**。程序以点击时的实际指尖位置为锁定点，保持 6 号开合不变，腕部俯仰和旋转配合改变夹爪朝向，其余关节补偿 XYZ。
4. “停止”保持当前姿态；手动执行角度、归零、键盘或外部 Python 角度指令会接管并停止原来的逆解/锁定控制。

“使用当前位置”可以读取当前指尖并填入目标。未收敛的逆解不会自动把模型移动到失败结果。
求解和路径检查期间可点击停止，过期的计算结果不会在稍后突然生效。

**结构通常支持局部的“指尖不动、手臂换姿态”，但不保证每个位置都有足够余量。**
朝向绕动优先尝试 4 号腕部俯仰行程 40°、5 号腕部旋转相对初值 ±50°，不合适时自动缩小；全伸直或接近限位时会提示活动空间不足。
红 X、绿 Y、蓝 Z 三条坐标轴附着在实际手指上，原点位于固定指尖，随真实夹爪姿态转动。蓝 Z 可辅助观察指尖方向，另外两条轴能看出绕自身方向的转动。
界面报告从实际旋转矩阵测得的最大朝向变化、指向变化，以及规划取样的位置误差。
示例目标附近实测最大朝向变化约 50°、指向变化约 16°，位置取样误差低于 0.02 mm。
这是关节限位内的**闭合朝向循环**，并非某个舵机连续 360° 自转，也不保证夹爪可以朝所有空间方向任意转动。
固定模式约束 **XYZ 和夹爪开合角**，允许朝向变化。当前默认全零姿态通常无法规划足够幅度，请先前往上述弯曲姿态示例。

原来的“大臂活动 6°、其他关节补偿”的演示保留在 **“小幅摆臂（原演示）”** 选项中。

锁定模式在 Python 中逐步驱动大臂，用带固定关节约束的逆解纠正位置，并验证路径点和段内取样的误差不超过 **0.2 mm**。
朝向绕动路径闭合、每轮约 8 秒；小幅摆臂每轮约 4 秒。浏览器插值播放并监控实际正解误差，若超过 **0.5 mm** 则停止。
这是有数值容差的模型演示，不是绝对零误差的硬件控制，也不包含碰撞检测。
“前往目标”采用关节角度插值，只约束终点位置，不保证指尖沿直线运动。

计算继续复用现有 Python 服务，无需新增依赖。修改运动学 Python 代码后应重启网页服务，确保常驻进程加载新代码。

## Python 正运动学：六个角度 → 指尖 XYZ

新增 `python/kinematics.py`，使用 NumPy 的 **4×4 齐次平移/旋转矩阵连乘**，从当前 URDF 读取关节安装位置和转轴。
无需运行浏览器或 WebSocket：

```bash
python3 python/kinematics.py 0 0 0 0 0 0 --unit mm
python3 python/kinematics.py 30 -20 40 -20 30 15 --unit mm
python3 python/kinematics.py 0 0 0 0 0 0 --explain --matrix
```

Python 调用：`from kinematics import forward_kinematics`，然后 `x, y, z = forward_kinematics([q1, q2, q3, q4, q5, q6], unit="mm")`。
将项目 `python` 目录加入模块搜索路径即可导入。角度单位为度，默认输出米，可选毫米。

输出坐标相对于 **URDF 的 Base 原点和坐标轴**，不包含前端的显示旋转、15 倍缩放和摆放高度调整。
URDF 没有指尖标记，默认采用活动手指 STL 局部 Z 最前端顶点包围框中心作为代表点，并支持 `--tip-offset X Y Z`（始终为米）自定义。
该点与 6 号关节原点、两指夹持中心不同，属于模型几何定义，未经实物标定。
完整矩阵推导、六个关节的具体变换、坐标定义和示例见 [python/KINEMATICS.md](python/KINEMATICS.md)。

## Python 迭代逆运动学：目标 XYZ → 六个角度

新增 `python/inverse_kinematics.py`，复用矩阵正解，用**数值雅可比 + 阻尼最小二乘**迭代逼近目标。
默认允许 1 mm 的位置误差，六个关节始终限制在 ±90° 及 URDF 限位内，无需增加 Python 依赖。

```bash
python3 python/inverse_kinematics.py 100 50 350 --unit mm
python3 python/inverse_kinematics.py 100 50 350 --unit mm --tolerance 2 --initial 0 -20 40 20 0 0
python3 python/inverse_kinematics.py 100 50 350 --unit mm --explain
```

Python 调用：`result = inverse_kinematics([100, 50, 350], unit="mm")`，先从模块 `inverse_kinematics` 导入同名函数。
`result["angles_deg"]` 是六关节近似角度，`success` 表示是否达到容差，`actual_xyz` 和 `error` 可用于检查到达效果。
未收敛时也返回搜索到的最好结果，不能当成目标已到达或全局不可达的证明。
输入坐标系和指尖定义与正解一致；只约束位置，不约束末端朝向，六个关节（包括活动手指）都可能改变。
完整原理、参数和使用限制见 [python/INVERSE_KINEMATICS.md](python/INVERSE_KINEMATICS.md)。

## 接入自己的 Python 程序

可将 `python/arm_client.py` 复制到你自己的程序目录，或将本项目的 `python` 目录加入模块搜索路径：

```python
from arm_client import ArmClient

with ArmClient("ws://127.0.0.1:5173/servo-ws") as arm:
    result = arm.set_angles([30, -20, 40, -20, 30, 15])
    print(result)  # status=applied 表示至少一个浏览器已实际应用关节角度

    # 你的采集/计算循环里可以反复调用，保持同一条连接
    result = arm.set_angles([0, 10, -20, 30, -40, 50], smooth=True)
    # status=scheduled 表示浏览器已接受并开始平滑运动，不代表已经到达终点
```

角度单位是**度**，每条命令都包含完整六个角度，范围 **-90～90**，有效输入统一四舍五入到 0.1°。
默认 `smooth=False`，新角度直接覆盖当前姿态和未完成的运动；连续发送不会累积动画队列。
`smooth=True` 时采用网页“速度控制”的设置，后来的命令替换前一个目标。
客户端同步等待执行确认，适合在同一线程中顺序调用；连续示例以 20 Hz 为目标频率，实际吞吐取决于网络、浏览器与确认往返耗时。

### WebSocket 协议

拓扑：`外部 Python → Vite 内置 WebSocket 转发 → 浏览器 → 六个 URDF 关节`。
控制程序连接 `/servo-ws`；浏览器自动连接同一路径的 `?role=viewer`。
Python 示例使用 [websocket-client](https://websocket-client.readthedocs.io/en/latest/examples.html)，服务端使用 [ws](https://github.com/websockets/ws)。

发送 JSON 文本：

```json
{"type":"set_angles","id":"pose-001","angles":[30,-20,40,-20,30,15],"smooth":false}
```

`type`、`angles` 必填；`id` 可选（最多 128 字符的字符串，用于对应回包）；`smooth` 可选，默认为 `false`。
字符串角度、布尔值、NaN、Infinity、越界角度或长度不为 6 的数组会整组拒绝，不会部分执行。

正常回包示例：

```json
{"type":"ack","id":"pose-001","status":"applied","angles":[30,-20,40,-20,30,15],"smooth":false,"viewers":1}
```

| status | 含义 |
| --- | --- |
| `applied` | 至少一个浏览器确认已应用全部六个关节角度 |
| `scheduled` | 至少一个浏览器确认已开始平滑运动，尚未保证到达终点 |
| `queued` | 没有浏览器连接，仅在服务进程内保留最新一组角度，不能视为已经执行 |

连接时会先收到 `hello` 通知。非法命令、浏览器拒绝执行、浏览器在确认前断开，或 5 秒内没有浏览器确认时返回
`{"type":"error","id":"pose-001","message":"错误原因"}`；`ArmClient` 会将这些错误抛出为异常。
浏览器连接断开后每 2 秒自动重试；刷新或稍后打开页面会恢复**服务端最后收到的合法目标角度**。
多个浏览器会收到相同目标；回包代表至少一个浏览器确认，不保证所有页面都成功执行。
多个 Python 控制端可以连接，目标按服务端收到的顺序覆盖；实际控制时建议只运行一个发送程序。
服务重启会清空缓存，客户端需要重新建立连接并发送目标；示例不会自动重发失败命令。

### 运行方式与常见问题

- 本机运行：使用 `npm run dev`，网页与 Python 连到同一实际端口即可。
- 局域网运行：使用 `npm run dev -- --host 0.0.0.0`，其他机器将 URL 的主机改为运行网页服务的电脑 IP。本地控制协议没有身份认证，仅用于可信网络。
- 构建后本地运行：`npm run build`，再 `npm run preview`。WebSocket 同样可用，默认预览端口是 **4173**，Python URL 也要改成对应端口。
- 单独把 `dist` 放到静态托管不会提供 WebSocket 服务；需要运行本项目的 Vite 服务或另行部署同协议后端。
- `queued`：确认浏览器已打开仿真页面、模型已加载，面板显示“WebSocket 已连接”。
- 连接失败：检查服务是否运行，使用面板显示的 WebSocket 地址；`localhost` 始终指运行当前程序的那台电脑。
- 返回“真实机械臂已连接”：先断开硬件连接。Python WebSocket 只更新仿真，不会发送真实舵机指令。

## 开发验证

```bash
npm test
npm run build
python3 -m py_compile python/arm_client.py
python3 -m unittest discover -s tests -p 'test_*.py'
```

测试覆盖协议校验、多浏览器转发、执行确认、缓存最新姿态、非法输入、浏览器拒绝、超时及断开。

A browser-based application for running simulations and controlling Bambot and SO100 arm. This interactive platform allows users to visualize and manipulate robotic models in real-time.

## Features

- Virtual robot arm visualization and control
- Real robot control via Web Serial API
- Keyboard control for both virtual and real robots simultaneously
- Support for multiple robot models

## 六舵机仿真角度控制

在本目录运行 `npm run dev -- --host 0.0.0.0`，打开终端提示的地址。

1. 在“六舵机角度控制 · 仿真”中输入六个目标角度，或使用对应滑块。
2. 所有舵机均支持 **-90°～90°**（含端点），精度为 0.1°。0° 对应 URDF 模型的初始关节姿态，输入的是绝对目标角度。
3. 点击“执行角度”（或在数字输入框中按 Enter），六个关节平滑运动到目标位置。“当前”显示实际仿真角度，“速度控制”调节运动速度。
4. 点击“全部归零”返回初始关节姿态。运动过程中可重新执行目标；使用关节控制键会接管并停止原来的角度运动。

| 舵机编号 | 位置 | URDF 关节 |
| --- | --- | --- |
| 1 | 最下面的底座旋转 | Rotation |
| 2 | 大臂 | Rotation2 |
| 3 | 小臂 | Rotation3 |
| 4 | 腕部俯仰 | Rotation4 |
| 5 | 腕部旋转 | Rotation5 |
| 6 | 夹爪 | Rotation6 |

数字输入不会触发键盘关节控制。空值、超出范围或超过一位小数的输入会阻止整组执行。
此面板仅控制仿真；连接真实机械臂时暂停，真实控制使用独立的单关节面板。
运动按模型关节轴执行；当前是关节运动学展示，不包含碰撞检测、动力学或真实舵机标定。

## 真实机械臂：位置反馈与单关节控制

本地网页通过 `/hardware-ws` → 本地 Python 进程 → 官方 `FTServo_Python.sms_sts` → URT-2 访问 STS3215。
无需浏览器 Web Serial 权限；适用于当前 Ubuntu / Codex 内置浏览器。旧的 SCS 字节翻转、4字节位置写入、键盘直接控制和自动恢复到旧目标的路径已移除。

### 启动与连接

在当前目录运行 `npm run dev`，打开 `http://localhost:5173/`。`npm run preview` 也加载本地硬件服务；仅部署 `dist/` 静态文件不会连接串口。

- 默认使用 `~/anaconda3/envs/arm-servo/bin/python`，不存在时使用 `python3`；环境需要 `pyserial`。
- 默认从本课程根目录 `SDK/ftservo-wiki/sdk/FTServo_Python` 导入官方 SDK。
- 默认查找唯一的 `/dev/serial/by-id/*USB_Single_Serial*`，1 Mbps，使用 `sg dialout` 继承用户已有的串口权限。用户必须已经加入 dialout 组；程序不执行 sudo、不修改设备权限。
- 可在启动 Vite 前设置 `GENKI_SERVO_PYTHON`、`GENKI_SERVO_SDK`、`GENKI_SERVO_PORT` 覆盖路径。
- 必须已有课程根目录 `hardware_calibration/servo1_calibration_status.json` 至 `servo6_calibration_status.json`。连接时只读核对型号777、各ID、保存的零位偏移、断电验证记录。
- 服务只接受 localhost / 127.0.0.1 的同源页面，每次只允许一个页面操作设备。

接好7V外接电源、支撑机械臂后，点击“连接并读取实物”。此操作不写舵机寄存器、不启用扭矩；每50ms尝试发起一轮六舵机读取，目标20Hz；前一轮未结束时跳过，不并发访问串口。实际刷新率取决于串口响应，网页显示实测Hz、一轮读取耗时及累计读取异常次数（鼠标停留可看最近原因）。用户控制请求优先于下一轮采样，等待当前串口事务结束后执行，不与读取交错。表格显示实际角度、原始值、电压和扭矩，模型跟随实际反馈。用手移动前确认扭矩关闭，支撑大臂，避免跌落或强行推转。

原始值2048对应已标定关节零位，4096计数为360°。根据用户手动观察，本机默认1～5号相对编码器反向，6号保持正向；此默认方向用于反馈角度和模型显示，也预选在方向下拉框中。角度带 `*` 表示尚未应用本次会话的控制方向；启用控制前仍须点击“应用方向 / 行程”，显示默认值不会自动授予运动权限。显示实际测量值时不按模型通用±90°偷偷截断，也不改写实物零位。

### 逐关节确认与控制

1. 展开“单关节调试与控制”，选择关节。先在扭矩关闭时向关节正方向轻移，观察原始值增减，选择正方向并“应用方向 / 行程”；该操作只保存本次会话配置，不写舵机。
2. 没有确认实测行程时，不勾选行程确认。可在已确认小幅空间无障碍、支撑稳后启用**一个**关节，可用±0.5°点动，也可填写绝对目标角度后点击“执行输入角度”；两种入口共用限制：每次相对实测角度最多变化1°，累计目标限制在启用位置±2°，包括编码器量化后的实际目标。夹爪正向必须是张开，负角度目标始终拒绝。
3. “启用选中关节”会先重新读取当前位置，拒绝其他舵机已开启扭矩的情况；依次设置临时转矩上限150/1000、加速度5、速度60，然后以**实时当前位置**作为首个2字节位置目标。STS写入目标位置可能自动开启扭矩，所以首个目标绝不能是历史目标或0。15%是寄存器限制比例，不是已标定夹持力，也不保证能托住大臂；持续提供支撑。
4. 输入目标表示相对标定零位的绝对角度，不是转动增量：例如当前−9.1°，输入−8.6°，约向正向移动0.5°。只编辑输入框不会发出指令，点击执行才发送。实测确认方向和安全行程后，填写最小/最大角度并勾选确认。角度范围须落在模型±90°以内，夹爪为0°～已确认最大开度。允许输入单关节目标，每次相对实测角度最多1°。没有绕圈取模、无整臂同步或自动归零。
5. 网页继续显示**实际反馈**，目标输入不会伪装成已到位状态。停止目标会读取当前角度并请求保持；不自动关闭扭矩。关闭扭矩需要明确勾选已支撑，并向六个舵机发出关闭命令。

真实连接期间禁用仿真角度、键盘与逆解动作，这些入口不会写真实舵机。方向/行程每次新串口连接重新确认，不从浏览器自动恢复控制权限。

### 故障与限制

- 反馈超过750ms、回复缺失、舵机状态异常或供电不在6～7.4V时拒绝运动；写入失败不盲重试、不自动回到历史位置。故障后可能仍有扭矩，需要检查实物、支撑后明确关闭。
- 页面失联或心跳超过3秒，本地服务尝试停止当前目标并断开串口，保留保持扭矩以免自动坠落。浏览器刷新、Vite热重载或进程退出不会自动重新启用或恢复运动。
- 软件停止依赖通信，**不是硬件急停**。串口或进程故障时不能保证停止；准备断开外接电源，并注意断电后关节失去保持力。
- 未实现碰撞检测、力反馈或负载下电源能力验证。模型±90°不是实物行程；闭合零位也不是可以继续施力顶住的目标。
- 同一串口不能同时由网页服务、其他SDK脚本或官方调试软件占用。测试后需断开网页连接，才能用其他程序访问。

### 验证

```bash
npm test
npm run build
~/anaconda3/envs/arm-servo/bin/python -B -m unittest discover -s tests -p test_servo_worker.py -v
```

Node测试覆盖只读连接、反馈转换、方向/范围验证、单关节点动、夹爪负角度拒绝、陈旧/异常反馈、停止、释放及同源/单控制端限制。Python测试使用模拟舵机验证2字节位置写入、临时限制设置顺序、禁止EEPROM写入；不打开串口、不运动实物。
实物验证范围为网页连接读取、六舵机显示、模型跟随测量数据和持续扭矩关闭；运动路径仅做模拟测试，真实试动需要另行操作。

2026-11-16本机只读测速：原约5Hz，20Hz设置实测19.90Hz（600帧/约30秒），平均读取4.46ms。40Hz设置可达到约39.67Hz，但测试中有校验失败及短暂低电压读数；20Hz测试中也出现6号5.2V读数。因此当前默认20Hz，测速不等于供电/通信已完全稳定，开启实物运动前需另行核查。异常帧不更新模型，不放宽原有状态/电压检查。
