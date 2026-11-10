# 迭代逼近逆运动学：目标 XYZ → 六关节角度

`inverse_kinematics.py` 复用已有的矩阵正解 `kinematics.py`，通过迭代逼近找到一组六关节近似角度。
只依赖已安装的 NumPy，不需要 SciPy 或额外的机器人库，也不需要启动浏览器。

输入是 **URDF Base 坐标系下的指尖 XYZ**；指尖定义与正解相同，默认使用活动手指 STL 的前端代表点。
坐标不包含前端显示的整体旋转、15 倍缩放或摆放高度调整。指尖定义和矩阵正解见 [KINEMATICS.md](KINEMATICS.md)。

## 快速运行

在项目目录 `playground/playground` 中执行：

```bash
# 目标 (100, 50, 350) mm，默认允许误差 1 mm
python3 python/inverse_kinematics.py 100 50 350 --unit mm

# 使用米输入，表示相同目标
python3 python/inverse_kinematics.py 0.1 0.05 0.35

# 只需要 2 mm 的近似精度
python3 python/inverse_kinematics.py 100 50 350 --unit mm --tolerance 2

# 从指定的当前关节角度开始求解（角度单位始终是度）
python3 python/inverse_kinematics.py 100 50 350 --unit mm --initial 0 -20 40 20 0 0

# 查看每一步的误差变化
python3 python/inverse_kinematics.py 100 50 350 --unit mm --explain

# 提高单起点迭代次数和额外重试次数
python3 python/inverse_kinematics.py 100 50 350 --unit mm --max-iterations 500 --restarts 10
```

默认参数下，示例目标的一次实际输出为：

```text
success: true
angles_deg:
[-4.040998, -25.423161, 37.880005, 63.713730, -11.570333, -44.749709]
actual_xyz: [99.995333, 49.998527, 349.995680] mm
error: 0.006527 mm
iterations: 11
```

输出角度保留完整浮点精度，上面仅为便于阅读而缩短小数。算法在误差第一次满足容差时停止；
这里恰好小于 0.01 mm，不代表每个目标都会达到这么小的误差，也不代表实物精度。

## 在 Python 中调用

把项目 `python` 目录加入模块搜索路径后：

```python
from inverse_kinematics import inverse_kinematics
from kinematics import forward_kinematics

result = inverse_kinematics(
    [100, 50, 350],
    unit="mm",
    tolerance=1.0,
    initial_angles=[0, 0, 0, 0, 0, 0],
)

print("是否达到容差：", result["success"])
print("求得角度：", result["angles_deg"])
print("实际指尖位置：", result["actual_xyz"])
print("误差：", result["error"], result["unit"])

if result["success"]:
    # 将求得角度代回正解，独立检查到达位置。
    xyz = forward_kinematics(result["angles_deg"], unit="mm")
    print(xyz)
```

也可以用前一次求解的结果作为下一次初值，追踪相邻目标：

```python
first = inverse_kinematics([100, 50, 350], unit="mm")
if first["success"]:
    second = inverse_kinematics(
        [102, 50, 350], unit="mm",
        initial_angles=first["angles_deg"],
        restarts=0,
    )
```

这有助于保持相近姿态，但不保证最小关节变化。`restarts=0` 可以避免失败后切换到其他起点；
此时若 `success=False`，应由调用程序决定下一步，而不是把失败结果视为已经完成追踪。

## 迭代逼近的核心过程

### 1. 先猜一组角度，用正解计算当前指尖位置

```python
q = 初始角度
current_xyz = forward_kinematics(q)
error = target_xyz - current_xyz
```

误差大小是三维欧氏距离：

```text
distance = sqrt(ex² + ey² + ez²)
```

当它小于或等于容差时，就返回当前角度，不必追求绝对精确的零误差。

### 2. 轻轻拨动每个关节，看看指尖会往哪里移动

每次只把某一个关节前后扰动 0.1°，重新做正解：

```text
第 i 个关节对 XYZ 的影响 ≈ [p(q + h·ei) - p(q - h·ei)] / (2h)
```

六个关节分别计算后得到 **3×6 数值雅可比矩阵 J**：

```text
    [∂x/∂q1  ∂x/∂q2  ...  ∂x/∂q6]
J = [∂y/∂q1  ∂y/∂q2  ...  ∂y/∂q6]
    [∂z/∂q1  ∂z/∂q2  ...  ∂z/∂q6]
```

每一列描述“这个关节转一点点，指尖 XYZ 会怎样变”。
内部关节角度换算成弧度，J 的单位为米/弧度。关节已经在限位处时，只向允许方向扰动，并按实际扰动距离计算差分。

### 3. 根据误差，计算一小步角度调整

在当前姿态附近，用线性近似：

```text
J @ delta_q ≈ error
```

这里采用阻尼最小二乘：

```text
delta_q = J.T @ solve(J @ J.T + damping² * I, error)
```

`I` 是 3×3 单位矩阵，`solve` 是解线性方程组。阻尼项帮助处理机械臂伸直等数值困难的姿态，
避免在局部变化很小时求出过大的调整量。它只计算“下一小步”，后续仍需要重新计算正解和雅可比。

如果某个关节已经触及限位且这一步还要求它向外转，就临时固定它，使用其他关节重新计算本步调整。

### 4. 小步试走，只有误差下降才接受

- 默认每次迭代，每个关节最多改变 8°。
- 新角度始终限制在 URDF 限位与 -90°～90° 的交集内。
- 如果试走后误差没有降低，把本次步长减半，再试更小的一步。
- 如果仍无法改善，本起点停止，尝试另一个初始姿态。
- 所有起点中找到的最好角度会被保留。

简化后的整体逻辑：

```python
for 每个初始姿态:
    for 每次迭代:
        current_xyz = 正解(q)
        error = target_xyz - current_xyz
        if norm(error) <= tolerance:
            return 成功结果
        J = 微小拨动六个关节得到的数值雅可比
        delta_q = 阻尼最小二乘(J, error)
        q = 在限位内尝试一小步，并检查误差是否变小
return 失败状态及搜索到的最好近似解
```

这种“正解、误差、雅可比、更新初值、再算正解”的教学背景，可参考
[Modern Robotics 第 6.2 节：数值逆运动学](https://modernrobotics.northwestern.edu/nu-gm-book-resource/6-2-numerical-inverse-kinematics-part-1-of-2/)。
本实现使用位置误差并增加阻尼、步长回退、限位处理和多起点，未实现该教材的完整位姿逆解。

## 参数和返回值

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `unit` / `--unit` | `m` | 目标、实际位置、误差和容差的长度单位，可选 `mm` |
| `tolerance` / `--tolerance` | 1 mm | 省略时，无论 unit 都为 1 mm；显式指定时跟随 unit |
| `initial_angles` / `--initial` | 六个 0° | 第一次尝试的初始角度 |
| `max_iterations` / `--max-iterations` | 300 | 每个起点最多更新次数 |
| `restarts` / `--restarts` | 6 | 第一次之外最多再尝试多少个随机起点 |
| `damping` / `--damping` | 0.01 | 阻尼参数，内部采用米/弧度制 |
| `max_step_deg` / `--max-step` | 8° | 一次迭代每个关节的最大变化 |
| `random_seed` / `--random-seed` | 0 | 重试起点的固定随机种子，便于复现 |
| `tip_offset` / `--tip-offset` | 与正解相同 | 自定义手指局部取点，始终以米传入 |
| `record_history` / `--explain` | 关闭 | Python 返回逐步误差，CLI 在 stderr 打印 |

`iterations` 是所有已尝试起点的更新次数之和，最多为 `(restarts + 1) * max_iterations`。
`attempts` 是实际尝试数量；`best_attempt` 指最终最好结果来自哪个起点。
`angles_deg`、`actual_xyz`、`error` 始终对应同一组最终最好角度，可直接用正解复核。

当没有达到容差时，返回 `success=False`、`reason="tolerance_not_met"`，同时保留最好的近似结果。
这可能来自目标不可达、初值不合适、陷入局部最小值或迭代次数不足；**不能把失败当成“已证明目标不可达”**，
也不能保证返回点是整个工作空间中全局最近的点。

CLI 正常收敛退出码为 0，未达到容差为 2，非法输入或计算异常为 1；成功和未收敛时 stdout 均返回结果 JSON。

## 使用范围

### 可选固定关节与浏览器演示

Python 接口现支持 `fixed_angles`，使用 1～6 的整数关节编号，数值为度：

```python
result = inverse_kinematics([100, 50, 350], unit="mm", fixed_angles={6: 0})
```

这会保持 6 号夹爪开合角为 0°，固定值覆盖初始猜测中相应关节的值；固定角度必须满足限位。
命令行目前没有额外的固定关节参数，可从 Python API 或浏览器操作。
未传 `fixed_angles` 时仍保留原来的六关节求解行为。

浏览器现在支持输入 XYZ 并平滑前往，以及“锁定指尖并运行”。默认模式是“夹爪朝向绕动”，原来的摆臂演示可单独选择。
`fixed_tip_motion.py` 中的 `plan_fixed_tip_orientation` 让 4、5 号关节在角度空间中走闭合椭圆，
同时固定 6 号开合角，剩余 1、2、3 号关节用逆解补偿位置。所有关节都是真实计算的运动，没有单独旋转显示模型。
角度轨迹形如 `q4=q4_start±A(1-cos(t))`、`q5=q5_start+B sin(t)`，取样 97 个姿态并校验段内插值。
优先 A=20°、B=50°，根据限位和可解性缩小；每个闭合周期约 8 秒，首尾使用完全相同的角度防止累计漂移。
额外用旋转矩阵计算相对初始朝向的最大旋转角，以及手指局部 Z 方向的最大夹角，确保实际朝向发生可见变化。
这里的闭合循环不等于单关节完整 360° 旋转，也不等于指尖方向在单位球面上转满一圈。

固定指尖规划代码在 `fixed_tip_motion.py`：逐步给 2 号大臂一个小变化，同时固定 6 号开合，
其余四个关节用逆解补偿位置。每个姿态都从上一个解开始，不进行随机跳转。
可行的去程被原路倒序，形成重复播放的闭合路径，初始大臂活动幅度优先 6°，不足时缩小。
同时检查相邻帧之间的四分点、中点和末端；规划取样误差上限 0.2 mm，播放时实时监控 0.5 mm 停止阈值。
不约束末端朝向，全伸直、奇异位形或限位附近可能无法找到足够的活动空间。

### 通用限制

- 六关节只约束 XYZ 三个位置量，可能有多组角度解，不保证找回生成目标时的那组角度。
- 默认六个关节都参与，包括 6 号活动手指，因此手指开合和末端朝向可能改变。
- 初始角度会影响求得的姿态，多起点只提高找到解的机会，不保证全局最优或最小运动量。
- 程序只计算角度，不会自动把结果发送到浏览器或真实机械臂，也不检查途中碰撞。
- 内部没有将角度取整；现有 WebSocket 会四舍五入到 0.1°，发送后误差可能略有变化。要判断发送后的效果，应将实际取整角度代回正解。
- 指尖点和模型尺寸仍沿用正解中的几何约定，没有实物标定补偿。

## 测试

```bash
python3 -m unittest discover -s tests -p 'test_inverse_kinematics.py' -v
```

测试通过正解回代检查位置误差与限位，覆盖随机可达目标、端点目标、正确初值、单位与容差、
自定义指尖、数值雅可比、迭代次数不足、远超工作范围的目标及 CLI 退出码。
