# GenkiArm A4 MuJoCo 场景

本目录是基于当前实机照片和实物尺寸搭建的 MuJoCo 原型。目标是先跑通
「A4 纸上随机放物体 → 机械臂抓取 → 放进纸盒」的场景，再迁移到 Isaac Sim。

## 运行

交互式 3D 窗口（本机有显示器时）：

```bash
conda activate mujoco
python sim_mujoco/view_scene.py
```

只渲染图片（无显示器）：

```bash
conda activate mujoco
MUJOCO_GL=egl python sim_mujoco/render_scene.py --camera front
```

依赖：`mujoco`, `numpy`, `Pillow`。无显示器时使用 EGL；本机已测试
`mujoco 4.1.0 + RTX 4060 Ti 16GB` 渲染。

## 场景参数（米）

- 工作台：0.84 × 0.60 m
- A4：0.297 × 0.210 × 0.0015 m，横向摆放
- A4 左边在底座左边外侧约 0.040 m（两根手指，手指按 20 mm）
- A4 下边距底座前边约 0.020 m（一根手指）
- A4 横向中心约 (0.0725, 0.185) m
- 纸盒：外约 0.100 × 0.100 × 0.060 m，壁厚 0.002 m，开口朝上，中心约 (0.43, 0.125)
- 小球：直径 0.040 m，质量 10 g
- U 盘：Kioxia TransMemory U301，51.4 × 21.4 × 8.4 mm（含盖），约 8 g
- 透明胶：晨光 18 mm × 30 y；实测外径 50 mm、内径 26 mm、宽 18 mm，半透明蓝色
- 前视相机：A4 上方约 0.62 m 俯视，640 × 480
- 腕部相机：夹爪坐标系内，480 × 640（当前位置仍需标定）

## 每次只放一个物体

`render_scene.py` 和 `view_scene.py` 支持 `--object ball|usb|tape`。未被选中的物体会被移到远离桌面的位置，因此桌面上实际只有一个物体。

```bash
python sim_mujoco/view_scene.py --object tape
python sim_mujoco/render_scene.py --object usb --camera front
```

## 脚本单物体抓放

```bash
python sim_mujoco/scripted_pick.py --object ball
python sim_mujoco/scripted_pick.py --object usb
python sim_mujoco/scripted_pick.py --object tape
```

三物体抓放序列总览：

```bash
python sim_mujoco/render_grasp_examples.py
# -> sim_mujoco/renders/grasp_examples.png
```

该脚本会完成：移动到物体上方 → 下降 → 闭合夹爪 → 抬升 → 移到盒子上方 → 放置。

**注意：** 目前物理夹持仍未调通，脚本用运动学保持和运动学放置来先产出可视化演示，不是完整的接触物理抓取。这样做是为了先建立数据流程；物理夹持还要继续调。

## 当前状态

- 场景可加载、可无头渲染；机器人 URDF 的 6 个视觉 STL 已导入
- 第 1–5 轴为铰链，第 6 轴改为夹爪开合滑轨；夹爪为两指近似
- 物体为自由刚体，纸盒/桌面/A4 有碰撞
- 三个物体：小球（蓝色）、U 盘（黑色）、透明胶（蓝色环）；纸巾不再参与
- 小球已能稳定落在 A4 上；透明胶为 57/25/18 mm 环形视觉网格
- **自动抓取还没有调通**：两指能接触小球，但抬升时小球会滑脱；下一步继续调夹持接触/摩擦，再生成演示
- URDF 原本只有 visual，没有 collision/inertial；这里用简化碰撞盒补上
- 迁移 Isaac Sim 时，场景参数、物体尺寸、动作定义和数据结构可复用，但仍需
  URDF→USD、材质/物理参数、相机标定和渲染域随机化

## 尺寸来源

- Kioxia U301：<https://www.kioxia.com.cn/zh-cn/personal/usb-flash-drive/transmemory-u301.html>
- 晨光 18 mm × 30 y 透明胶：<https://btb.nbdeli.com/Goods/ItemDetail_153076259_40.htm>
- 纸巾单张规格参考（包装尺寸为估算）：<https://mall.ec.chng.com.cn/item?productId=21300145>
