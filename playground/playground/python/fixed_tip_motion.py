"""固定指尖位置、改变大臂姿态的局部冗余运动演示。"""

import numpy as np

from inverse_kinematics import inverse_kinematics
from kinematics import forward_kinematics


def plan_fixed_tip_motion(angles_deg):
    """保持 6 号开合角不变，驱动 2 号大臂，其他关节补偿 XYZ。

    预先验证路径和段内插值取样；不可行时减小幅度或返回活动受限。
    输出往返闭合路径，浏览器可重复播放。这里不约束末端朝向。
    """
    target = np.asarray(forward_kinematics(angles_deg, unit="mm"))  # 同时校验初始角度。
    initial = np.asarray(angles_deg, dtype=float)
    for amplitude in (6.0, 3.0, 1.5):
        for direction in (1, -1):
            if not -90 <= initial[1] + direction * amplitude <= 90:
                continue
            path = [initial.tolist()]
            errors = [0.0]
            q = initial.copy()
            feasible = True
            for index in range(1, 25):
                progress = (1 - np.cos(np.pi * index / 24)) / 2
                driven = float(initial[1] + direction * amplitude * progress)
                result = inverse_kinematics(
                    target, unit="mm", initial_angles=q, tolerance=0.03,
                    fixed_angles={2: driven, 6: float(initial[5])},
                    max_iterations=25, restarts=0, damping=0.001, max_step_deg=2,
                )
                next_q = np.asarray(result["angles_deg"])
                if not result["success"] or np.max(np.abs(next_q - q)) > 4:
                    feasible = False
                    break
                # 浏览器在相邻姿态间线性插值；额外验证每段四分点和中点。
                for alpha in (0.25, 0.5, 0.75, 1.0):
                    sample = q + alpha * (next_q - q)
                    error = float(np.linalg.norm(np.asarray(forward_kinematics(sample, unit="mm")) - target))
                    errors.append(error)
                    if error > 0.2:
                        feasible = False
                        break
                if not feasible:
                    break
                path.append(next_q.tolist())
                q = next_q
            if feasible:
                frames = path + path[-2::-1]
                return {"available": True, "target_xyz_mm": target.tolist(), "frames": frames,
                        "duration_s": 4.0, "amplitude_deg": amplitude,
                        "max_sampled_error_mm": max(errors), "fixed_joint": 6,
                        "message": "已规划保持指尖位置的大臂往返动作。"}
    return {"available": False, "target_xyz_mm": target.tolist(), "frames": [],
            "message": "当前位置接近伸直、奇异位形或关节限位，未找到足够幅度的固定指尖摆臂路径。请先前往较弯曲的姿态。"}
