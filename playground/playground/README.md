# Bambot Player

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
此面板仅控制仿真；连接真实机械臂时暂停此面板，以免影响原有基于相对位移的硬件控制。
运动按模型关节轴执行；当前是关节运动学展示，不包含碰撞检测、动力学或真实舵机标定。

## Real Robot Control

The application now supports controlling real robot arms with Feetech SCS servo motors (ID 1-6) using the Web Serial API. When connected to a real robot:

1. Keyboard controls will simultaneously move both the virtual and real robot
2. Robot movement speed can be adjusted using the speed slider
3. The real robot connection can be toggled using the "Connect Real Robot" button in the control panel

### How it Works

The system uses a relative movement approach:
1. When connecting, it reads the current positions of all servos 
2. Keyboard commands apply relative position changes rather than absolute positions
3. This ensures the real robot responds properly regardless of its initial position

### Connection Requirements

- Chrome or Edge browser that supports Web Serial API
- USB-to-Serial adapter connected to the robot's servo bus
- Servo IDs configured from 1 to 6 (matching the joint numbers)
- Fixed baudrate: 1,000,000 bps
- Fixed protocol: SCS (1)

### Usage

1. Open the application in a supported browser
2. Click "Connect Real Robot" in the control panel
3. Select the appropriate serial port when prompted
4. Use keyboard controls (Q/A, W/S, etc.) to move both virtual and real robots
