# MuJoCo / Isaac Sim

## MuJoCo 场景

文件：

```text
playground/playground/sim_mujoco/genkiarm_scene.xml
playground/playground/sim_mujoco/objects.py
playground/playground/sim_mujoco/view_scene.py
playground/playground/sim_mujoco/scripted_pick.py
playground/playground/sim_mujoco/render_grasp_examples.py
```

环境：

```bash
conda activate mujoco
python playground/playground/sim_mujoco/view_scene.py --object ball
python playground/playground/sim_mujoco/view_scene.py --object tape
```

只渲染：

```bash
MUJOCO_GL=egl python playground/playground/sim_mujoco/render_scene.py --object ball --camera front
```

## 场景参数

- A4：210×297mm，横向
- A4 左边在底座左缘外约 40mm，下边距底座前缘约 20mm
- 纸盒：约 100×100×60mm，壁厚 2mm
- 小球：40mm
- 透明胶：外径 50mm、内径 26mm、宽 18mm
- 小球/透明胶每次只激活一个；另一个移动到远处
- U 盘、纸巾已移除

## 当前限制

- URDF 是 **visual-only**：没有 collision/inertial
- 仿真里补了简化碰撞盒和两指滑轨
- 透明胶视觉是环，碰撞体还是实心圆柱
- **物理夹持没有调稳**：小球会滑脱/被挤飞
- `scripted_pick.py` 的抬升/入盒是运动学保持/放置，不是接触抓取
- 渲染图 `renders/grasp_examples.png` 是流程示意，不是成功抓取证据

## Isaac Sim

未安装。官方建议 32GB RAM / 50GB 磁盘 / 16GB VRAM；本机 15GB RAM 不满足。  
云 A800 方案曾准备，但因数据/base 传输失败暂停，见 `docs/SETUP.md`。
