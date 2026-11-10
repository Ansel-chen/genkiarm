"""固定指尖位置、改变大臂姿态的局部冗余运动演示。"""

import numpy as np

from inverse_kinematics import inverse_kinematics
from kinematics import fingertip_offset, forward_kinematics, forward_transform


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


def plan_fixed_tip_orientation(angles_deg):
    """指尖钉在一点，驱动腕部俯仰/旋转的闭合椭圆，其他关节补偿 XYZ。

    保持 6 号开合角不变。这是限位内的朝向循环，不是舵机连续 360° 自转。
    """
    target = np.asarray(forward_kinematics(angles_deg, unit="mm"))
    initial = np.asarray(angles_deg, dtype=float)
    initial_rotation = forward_transform(initial)[:3, :3]
    preferred = -1 if initial[3] >= 0 else 1

    def position_error(q):
        return float(np.linalg.norm(np.asarray(forward_kinematics(q, unit="mm")) - target))

    for tilt, roll in ((20.0, 50.0), (15.0, 35.0), (10.0, 25.0), (6.0, 15.0)):
        if abs(initial[4]) + roll > 90:
            continue
        for direction in (preferred, -preferred):
            if not -90 <= initial[3] + direction * 2 * tilt <= 90:
                continue
            path = [initial.tolist()]
            q = initial.copy()
            max_error = 0.0
            feasible = True
            for index in range(1, 97):
                phase = 2 * np.pi * index / 96
                pitch = float(initial[3] + direction * tilt * (1 - np.cos(phase)))
                rotation = float(initial[4] + roll * np.sin(phase))
                result = inverse_kinematics(
                    target, unit="mm", initial_angles=q, tolerance=0.02,
                    fixed_angles={4: pitch, 5: rotation, 6: float(initial[5])},
                    max_iterations=30, restarts=0, damping=0.001, max_step_deg=2,
                )
                next_q = np.asarray(result["angles_deg"])
                if not result["success"] or np.max(np.abs(next_q - q)) > 5:
                    feasible = False
                    break
                if index == 96:
                    # 完成一圈后回到同一组关节角度，避免重复循环产生漂移。
                    if np.max(np.abs(next_q - initial)) > 0.2:
                        feasible = False
                        break
                    next_q = initial.copy()
                for alpha in (0.25, 0.5, 0.75, 1.0):
                    error = position_error(q + alpha * (next_q - q))
                    max_error = max(max_error, error)
                    if error > 0.2:
                        feasible = False
                        break
                if not feasible:
                    break
                path.append(next_q.tolist())
                q = next_q
            if not feasible:
                continue
            orientation_changes = []
            direction_changes = []
            for frame in path:
                rotation = forward_transform(frame)[:3, :3]
                cosine = (np.trace(initial_rotation.T @ rotation) - 1) / 2
                orientation_changes.append(float(np.rad2deg(np.arccos(np.clip(cosine, -1, 1)))))
                cosine = initial_rotation[:, 2] @ rotation[:, 2]
                direction_changes.append(float(np.rad2deg(np.arccos(np.clip(cosine, -1, 1)))))
            # 验证真的改变了夹爪朝向与指向，而不只是在内部微调关节。
            if max(orientation_changes) < 12 or max(direction_changes) < 2:
                continue
            return {
                "available": True, "motion": "orientation", "target_xyz_mm": target.tolist(),
                "tip_offset_m": list(fingertip_offset()), "frames": path, "duration_s": 8.0,
                "wrist_pitch_travel_deg": 2 * tilt, "wrist_roll_amplitude_deg": roll,
                "max_orientation_change_deg": max(orientation_changes),
                "max_direction_change_deg": max(direction_changes),
                "max_sampled_error_mm": max_error, "fixed_joint": 6,
                "message": "已规划指尖固定、夹爪朝向闭合绕动轨迹。",
            }
    return {"available": False, "motion": "orientation", "target_xyz_mm": target.tolist(), "frames": [],
            "message": "当前位置未找到足够幅度的固定指尖朝向循环，可能接近伸直、奇异位形或腕部限位。请先前往较弯曲的姿态。"}
