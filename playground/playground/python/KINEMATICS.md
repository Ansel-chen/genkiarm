# 用齐次变换矩阵计算六关节正运动学

`kinematics.py` 输入按 1～6 号排列的六个关节角度，输出活动手指指尖在 **URDF 底座 `Base` 坐标系**中的 `(x, y, z)`。
这是纯离线几何计算，无需启动网页、WebSocket 或连接真实机械臂。

浏览器现在也直接复用此代码：Vite 通过常驻的 `kinematics_worker.py` 调用 `forward_kinematics`，
在右上角显示当前指尖 XYZ（mm）。青色圆点取自同一个 `fingertip_offset`，附着在活动手指上跟随运动。
显示使用 Base 坐标系，不把前端显示变换混入 Python 正解；数值在运动时约 10 Hz 更新。

## 直接运行

在项目目录 `playground/playground` 中运行，Python 环境需要 NumPy：

```bash
python3 -m pip install -r python/requirements.txt

# 六个角度，单位为度；默认输出米
python3 python/kinematics.py 0 0 0 0 0 0

# 输出毫米
python3 python/kinematics.py 30 -20 40 -20 30 15 --unit mm

# 查看每个关节的初始变换、关节旋转和累计矩阵
python3 python/kinematics.py 0 0 0 0 0 0 --unit mm --explain

# 输出完整 T_Base_tip 矩阵
python3 python/kinematics.py 30 -20 40 -20 30 15 --matrix
```

`--explain` 将推导过程写到 stderr，最终坐标 JSON 写到 stdout，便于保存：

```bash
python3 python/kinematics.py 0 0 0 0 0 0 --explain > result.json 2> matrices.txt
```

默认指尖定义下，六个角度全为 0° 时，坐标约为：

```text
x = -12.770044 mm
y =   2.288132 mm
z = 515.005061 mm
```

输入 `[30, -20, 40, -20, 30, 15]` 时约为 `(5.166413, -10.392811, 501.810480) mm`。

## 在其他 Python 程序中调用

将本目录加入模块搜索路径，或把调用程序放到本目录中：

```python
import sys
sys.path.insert(0, "/home/chen/项目/黑马机械臂/视频资料/代码/urdf_learn/playground/playground/python")

from kinematics import forward_kinematics, forward_transform

angles = [30, -20, 40, -20, 30, 15]

x, y, z = forward_kinematics(angles)             # 默认米
print(x, y, z)

x_mm, y_mm, z_mm = forward_kinematics(angles, unit="mm")
print(x_mm, y_mm, z_mm)

T = forward_transform(angles)                   # 4×4 矩阵，平移列始终为米
print(T)
```

输入必须是六个有限数字，各自范围为 -90°～90°，顺序和前端一致。
接口会拒绝非法输入，不会悄悄截断角度。计算保留输入小数；WebSocket 会将角度取整到 0.1°，与前端对比时应使用页面实际显示的角度。

## 先明确坐标系与末端点

计算沿着模型的父子链进行：

```text
Base → Rotation → Rotation2 → Rotation3 → Rotation4 → Rotation5 → Rotation6 → 指尖
        1号底座     2号大臂     3号小臂     4号腕俯仰    5号腕旋转    6号手指
```

- 输入是各自关节相对初始姿态的角度，不是末端在世界中的朝向。
- 原点是 URDF 的 `Base` link 原点；不保证是底板几何中心或地面中心。
- XYZ 使用模型原始坐标轴，在当前直立姿态中 Z 为高度方向。前端为了显示还旋转了整个模型、放大 15 倍并调整了摆放高度，这些显示变换不参与本计算。
- 内部所有长度采用米，输出可以选择米或毫米。
- 输出描述当前 URDF 的理想几何，不包含实物安装误差、齿隙或标定补偿。

**6 号关节原点和指尖是两个不同的位置。**
只连乘六个关节矩阵，得到的是 `zhua` 手指 link 原点；还要加上手指的局部长度/偏移，才能计算指尖。
否则 6 号关节绕自己的原点转动时，算出的“末端位置”会不变。

当前 URDF 没有定义 `finger_tip` 标记，只有 `zhua` 及其 `meshes/FFF.stl`。
默认实现采用明确的几何约定：将手指网格变换到 `zhua` 坐标系后，取 **局部 Z 最高处 1 微米范围内的顶点，其包围框中心**作为指尖代表点。
当前模型得到的局部偏移约为：

```text
tip_offset_m = (0.000165453443, 0.015488131903, 0.087005086243)
```

这是从网格估计的活动手指顶端点，**不是实测标定点，也不是两指之间的夹持中心**。
以后确定了实际工具中心或指尖标记，可以直接覆盖，数值始终用米：

```python
# 例子：取 zhua 原点沿局部 Z 方向 90 mm 的点
xyz = forward_kinematics(angles, tip_offset=[0, 0, 0.09], unit="mm")

# 只查看 6 号关节 / zhua 原点的位置
joint6_xyz = forward_kinematics(angles, tip_offset=[0, 0, 0], unit="mm")
```

```bash
python3 python/kinematics.py 0 0 0 0 0 0 --tip-offset 0 0 0.09 --unit mm
```

默认指尖读取依赖本仓库的 URDF 与 STL 文件。此教学实现支持本模型的二进制 STL、六个指定旋转关节及 X/Y/Z 正向转轴，不是任意机器人模型的通用解析器。

## 第一步：把平移写成 4×4 矩阵

局部坐标点写成列向量：

```text
p = [x, y, z, 1]ᵀ
```

增加最后一个 1，使平移可以通过矩阵乘法统一计算：

```text
                [1  0  0  dx]
D(dx,dy,dz) =   [0  1  0  dy]
                [0  0  1  dz]
                [0  0  0   1]
```

例如 `D(0, 0, 0.118)` 表示沿当前父坐标系 Z 轴移动 118 mm。

## 第二步：把关节旋转也写成 4×4 矩阵

以绕 Y 轴为例，`c = cos(q)`、`s = sin(q)`：

```text
        [ c  0  s  0]
Ry(q) = [ 0  1  0  0]
        [-s  0  c  0]
        [ 0  0  0  1]
```

`rotation_x`、`rotation_y`、`rotation_z` 函数分别显式列出了三个基础旋转矩阵。
三角函数使用弧度，输入角度先由 `np.deg2rad` 转换。

每个关节还包含安装时固定的初始朝向 `origin rpy`，按 URDF 顺序写成：

```text
R_origin = Rz(yaw) @ Ry(pitch) @ Rx(roll)
```

## 第三步：每个关节先安装，再施加关节角度

单个关节的局部变换是：

```text
T_parent_child = D(origin.xyz) @ R_origin @ R_axis(q)
```

`@` 是 NumPy 的矩阵乘法。列向量放在最右侧，右侧的矩阵先作用于点。
这里 `origin` 将关节坐标系安放到父 link 中，而 `R_axis(q)` 描述关节绕自身局部轴的运动。

本项目的六个矩阵具体为（长度单位米，q 已转换为弧度）：

```text
T1 = D(-0.013, 0,       0.0265) @ Ry(-1.57) @ Rx(q1)
T2 = D( 0.081, 0,       0     ) @ Ry( 1.57) @ Ry(q2)
T3 = D( 0,     0,       0.118 )             @ Ry(q3)
T4 = D( 0,     0,       0.118 )             @ Ry(q4)
T5 = D( 0,     0,       0.0635)             @ Rz(q5)
T6 = D( 0,    -0.0132,  0.021 )             @ Rx(q6)
```

这些参数由程序直接从 `public/URDF/genkiarm.urdf` 读取，避免另抄一套连杆长度。
尤其注意模型初始姿态写的是 `1.57`，没有擅自替换成更精确的 `π/2`，这样才能与当前前端一致。

## 第四步：沿机械臂顺序累乘，再乘指尖偏移

```text
T_Base_zhua = T1 @ T2 @ T3 @ T4 @ T5 @ T6
T_Base_tip  = T_Base_zhua @ D(tip_x, tip_y, tip_z)
```

代码核心对应：

```python
total = np.eye(4)
for joint, angle in zip(joints, angles_in_radians):
    origin = translation(*joint.xyz) @ rpy_rotation(*joint.rpy)
    rotation = axis_rotation(joint.axis, angle)
    total = total @ origin @ rotation

tip_transform = total @ translation(*tip_offset)
x, y, z = tip_transform[:3, 3]
```

累计矩阵每一列的含义是：

```text
             [ r11  r12  r13  x ]
T_Base_tip = [ r21  r22  r23  y ]
             [ r31  r32  r33  z ]
             [  0    0    0   1 ]
```

左上角 3×3 是末端坐标系的方向，最后一列前三个数就是末端原点（这里选为指尖）的位置。
也可以将 `T_Base_zhua` 乘以 `[tip_x, tip_y, tip_z, 1]ᵀ`，得到同样的指尖 XYZ。

矩阵顺序必须保持：父关节转动会改变后面所有平移的空间方向，不能把连杆长度全部相加后再单独旋转末端。

## 验证

```bash
python3 -m unittest discover -s tests -p 'test_kinematics.py' -v
```

测试包括零角度的独立几何公式、单位换算、末端偏移、6 号关节影响、非法输入、±90°端点及旋转矩阵性质。
此外使用本项目安装的 `urdf-loader` 中实际的 `URDFJoint` 四元数实现，在 Node.js 中独立构造同一条关节链，
对照 107 组姿态/末端点组合，其中含 100 组固定随机种子的随机角度；XYZ 差异小于 `1e-12 m`。
这验证了矩阵计算与模型实现的一致性，不等同于实物精度标定。
