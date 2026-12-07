"""迭代逆运动学：输入 Base 坐标系目标 XYZ，近似求解六关节角度。

数值雅可比 + 阻尼最小二乘，仅依赖 NumPy 和已有的矩阵正运动学。
只约束指尖位置，不约束末端朝向，不包含运动路径或碰撞规划。
"""

import argparse
import json
import math
from numbers import Integral, Real
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from kinematics import DEFAULT_URDF, fingertip_offset, forward_kinematics, load_joint_chain


def _numbers(values, count, name):
    try:
        values = list(values)
    except TypeError as error:
        raise ValueError(f"{name} 需要 {count} 个有限数字。") from error
    if (len(values) != count or any(isinstance(value, (bool, np.bool_)) or not isinstance(value, Real)
                                  or not math.isfinite(value) for value in values)):
        raise ValueError(f"{name} 需要 {count} 个有限数字。")
    return np.asarray(values, dtype=float)


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} 必须是大于零的有限数字。")


def numerical_jacobian(position, q, lower, upper):
    """轻微改变一个关节，观察 XYZ 的变化；J 的单位为米/弧度。

    中心差分步长为 0.1°；在关节限位处，自动使用可行区间内的单侧差分。
    position 是接收六弧度角、返回三维米坐标的函数。
    """
    jacobian = np.zeros((3, 6))
    h = math.radians(0.1)
    for index in range(6):
        left, right = q.copy(), q.copy()
        left[index] = max(lower[index], q[index] - h)
        right[index] = min(upper[index], q[index] + h)
        width = right[index] - left[index]
        if width > 1e-15:
            jacobian[:, index] = (position(right) - position(left)) / width
    return jacobian


def _damped_step(jacobian, error, q, lower, upper, damping):
    """Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e；用 solve 解方程，避免显式求逆。"""
    working = jacobian.copy()
    for _ in range(7):
        delta = working.T @ np.linalg.solve(working @ working.T + damping ** 2 * np.eye(3), error)
        # 已经碰到限位且还想向外走的关节，本次固定，交给其他关节补偿。
        blocked = (((q <= lower + 1e-10) & (delta < 0))
                   | ((q >= upper - 1e-10) & (delta > 0)))
        blocked &= np.any(working != 0, axis=0)
        if not np.any(blocked):
            return delta
        working[:, blocked] = 0
    return delta


def gamepad_step(angles_deg, delta_mm, joint_limits_deg, offsets_deg, line_xyz_mm=None):
    """One local Cartesian step with bounded joint travel and reduced motion near limits."""
    q = np.deg2rad(_numbers(angles_deg, 6, "angles"))
    delta = _numbers(delta_mm, 3, "delta_mm")
    limits = np.deg2rad(np.asarray(joint_limits_deg, dtype=float))
    lower, upper = limits.T.copy()
    lower[5] = upper[5] = q[5]

    def position(radians):
        return np.asarray(forward_kinematics(np.rad2deg(radians), unit="mm", enforce_limits=False))

    origin = position(q)
    distance = float(np.linalg.norm(delta))
    anchor = origin if line_xyz_mm is None else _numbers(line_xyz_mm, 3, "line_xyz_mm")
    if distance == 0:
        return {"angles_deg": angles_deg, "xyz_mm": origin.tolist(), "line_xyz_mm": anchor.tolist(),
                "error_mm": 0., "limited": False}

    # A measured encoder tick can be outside a software limit. Estimate the
    # derivative at that actual pose and only accept candidates that return inside.
    overshot = (q < lower) | (q > upper)
    jacobian = numerical_jacobian(position, q, np.minimum(lower, q), np.maximum(upper, q))
    direction = delta / distance
    lateral = np.eye(3) - np.outer(direction, direction)
    # Keep the other axes along the line selected when this direction was pressed.
    offset = lateral @ (origin - anchor)
    error = delta - offset * .5
    metric = np.eye(3) + 3*lateral
    working, error = metric @ jacobian, metric @ error
    guess = _damped_step(working, error, q, lower, upper, damping=35)
    room = np.where(guess >= 0, upper - q, q - lower)
    weights = np.clip(room / math.radians(10), 0.10, 1.0)
    weights[5] = 0
    step = weights * _damped_step(working * weights, error, q, lower, upper, damping=35)
    largest = np.max(np.abs(step))
    if largest > math.radians(1.2):
        step *= math.radians(1.2) / largest
    counts_per_degree = 4096 / 360
    base_counts = np.asarray(offsets_deg) * counts_per_degree
    lo = np.ceil(np.rad2deg(limits[:,0])*counts_per_degree + base_counts - 1e-9)
    hi = np.floor(np.rad2deg(limits[:,1])*counts_per_degree + base_counts + 1e-9)
    for fraction in (1., .5, .25):
        candidate = q + fraction * step
        if np.any(overshot & ((candidate < lower) | (candidate > upper))):
            continue
        goal = np.rad2deg(np.clip(candidate, lower, upper))
        counts = np.clip(np.floor(goal*counts_per_degree + base_counts + .5), lo, hi)
        goal = (counts - base_counts) / counts_per_degree
        # The controller handles gripper rounding independently of translation.
        goal[5] = angles_deg[5]
        xyz = position(np.deg2rad(goal))
        move = xyz - origin
        forward = float(move @ direction)
        deviation = np.linalg.norm(lateral @ (xyz - anchor))
        if forward >= max(.02, distance*.10) and deviation <= max(.75, np.linalg.norm(offset) - .01):
            return {"angles_deg": goal.tolist(), "xyz_mm": xyz.tolist(), "line_xyz_mm": anchor.tolist(),
                    "error_mm": float(np.linalg.norm(move - delta)), "limited": False}
    return {"angles_deg": angles_deg, "xyz_mm": origin.tolist(), "line_xyz_mm": anchor.tolist(),
            "error_mm": distance, "limited": True}


def inverse_kinematics(target_xyz, *, initial_angles=None, unit="m", tolerance=None,
                       max_iterations=300, restarts=6, damping=0.01, max_step_deg=8.0,
                       tip_offset=None, urdf_path=DEFAULT_URDF, random_seed=0,
                       record_history=False, fixed_angles=None, joint_limits_deg=None):
    """返回结果字典，angles_deg 是六个角度；success 表示位置误差达到容差。

    target_xyz、actual_xyz、error、tolerance 使用 unit（m 或 mm）。
    tolerance=None 时默认 1 mm，与 unit 无关。initial_angles 始终使用度。
    restarts 是第一次尝试之外的额外起点次数，0 表示只从给定初值求解。
    tip_offset 与正解一致，始终使用米；失败时仍返回搜索到的最佳近似解。
    fixed_angles 可按 1～6 号指定固定角度，例如 {6: 0} 保持夹爪开合。
    """
    if unit not in ("m", "mm"):
        raise ValueError("unit 只能是 'm' 或 'mm'。")
    scale = 1000.0 if unit == "mm" else 1.0
    target = _numbers(target_xyz, 3, "target_xyz") / scale
    if tolerance is None:
        tolerance_m = 0.001
    else:
        _positive(tolerance, "tolerance")
        tolerance_m = tolerance / scale
    for value, name, minimum in [(max_iterations, "max_iterations", 1), (restarts, "restarts", 0),
                                  (random_seed, "random_seed", 0)]:
        if isinstance(value, bool) or not isinstance(value, Integral) or value < minimum:
            raise ValueError(f"{name} 必须是不小于 {minimum} 的整数。")
    _positive(damping, "damping")
    _positive(max_step_deg, "max_step_deg")
    specs = load_joint_chain(urdf_path)
    if joint_limits_deg is None:
        lower = np.maximum(-math.pi / 2, [joint.lower for joint in specs])
        upper = np.minimum(math.pi / 2, [joint.upper for joint in specs])
    else:
        limits = [_numbers(pair, 2, "joint_limits_deg") for pair in joint_limits_deg]
        if len(limits) != 6:
            raise ValueError("joint_limits_deg 需要六组角度范围。")
        lower = np.deg2rad([pair[0] for pair in limits])
        upper = np.deg2rad([pair[1] for pair in limits])
    if np.any(lower > upper):
        raise ValueError("关节角度范围无效。")
    start = _numbers([0] * 6 if initial_angles is None else initial_angles, 6, "initial_angles")
    start = np.deg2rad(start)
    if np.any(start < lower - 1e-12) or np.any(start > upper + 1e-12):
        raise ValueError("initial_angles 超出关节限位。")
    start = np.clip(start, lower, upper)
    if fixed_angles is not None:
        if not isinstance(fixed_angles, dict):
            raise ValueError("fixed_angles 必须是 {关节编号: 角度} 字典。")
        for number, value in fixed_angles.items():
            if isinstance(number, bool) or not isinstance(number, Integral) or not 1 <= number <= 6:
                raise ValueError("固定关节编号必须是 1～6 的整数。")
            angle = math.radians(float(_numbers([value], 1, "固定角度")[0]))
            index = int(number) - 1
            if not lower[index] <= angle <= upper[index]:
                raise ValueError("固定角度超出关节限位。")
            lower[index] = upper[index] = start[index] = angle
    offset = _numbers(fingertip_offset(urdf_path) if tip_offset is None else tip_offset, 3, "tip_offset")

    def position(q):
        return np.asarray(forward_kinematics(np.rad2deg(q), tip_offset=offset, urdf_path=urdf_path, enforce_limits=joint_limits_deg is None))

    rng = np.random.default_rng(random_seed)
    starts = [start] + [rng.uniform(lower, upper) for _ in range(restarts)]
    max_step = math.radians(max_step_deg)
    best_q, best_xyz, best_error = start.copy(), position(start), float("inf")
    best_attempt = 1
    iterations = 0
    history = []
    success = False

    for attempt, initial in enumerate(starts, 1):
        q = initial.copy()
        for iteration in range(max_iterations + 1):
            xyz = position(q)
            error = target - xyz
            distance = float(np.linalg.norm(error))
            if record_history:
                history.append({"attempt": attempt, "iteration": iteration, "error": distance * scale})
            if distance < best_error:
                best_q, best_xyz, best_error = q.copy(), xyz.copy(), distance
                best_attempt = attempt
            if distance <= tolerance_m:
                success = True
                break
            if iteration == max_iterations:
                break

            jacobian = numerical_jacobian(position, q, lower, upper)
            delta = _damped_step(jacobian, error, q, lower, upper, damping)
            largest = float(np.max(np.abs(delta)))
            if largest > max_step:
                delta *= max_step / largest
            iterations += 1

            # 试走一步：只有误差下降才接受；不合适就把这一步缩小。
            accepted = False
            for fraction in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125):
                candidate = np.clip(q + fraction * delta, lower, upper)
                candidate_error = float(np.linalg.norm(target - position(candidate)))
                if candidate_error < distance - 1e-14:
                    q = candidate
                    accepted = True
                    break
            if not accepted:
                break  # 本起点陷入停滞；继续换起点，并保留之前的最好结果。
        if success:
            break

    result = {
        "success": success,
        "reason": "converged" if success else "tolerance_not_met",
        "angles_deg": np.rad2deg(best_q).tolist(),
        "target_xyz": (target * scale).tolist(),
        "actual_xyz": (best_xyz * scale).tolist(),
        "error": best_error * scale,
        "unit": unit,
        "tolerance": tolerance_m * scale,
        "iterations": iterations,
        "attempts": attempt,
        "best_attempt": best_attempt,
        "reference_frame": "Base",
        "tip_offset_m": offset.tolist(),
    }
    if record_history:
        result["history"] = history
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", nargs=3, type=float, metavar=("X", "Y", "Z"), help="目标指尖坐标")
    parser.add_argument("--unit", choices=("m", "mm"), default="m", help="目标、输出和容差的长度单位，默认米")
    parser.add_argument("--initial", nargs=6, type=float, help="六个初始角度（度），默认全零")
    parser.add_argument("--tolerance", type=float, help="允许的位置误差，单位与 --unit 一致；默认 1 mm")
    parser.add_argument("--max-iterations", type=int, default=300, help="每个起点最多迭代次数，默认 300")
    parser.add_argument("--restarts", type=int, default=6, help="额外起点数量，默认 6；0 表示不重试")
    parser.add_argument("--damping", type=float, default=0.01, help="阻尼系数（内部米/弧度制），默认 0.01")
    parser.add_argument("--max-step", type=float, default=8.0, help="单次更新每个关节最大变化角度，默认 8 度")
    parser.add_argument("--random-seed", type=int, default=0, help="多起点随机种子，默认 0，可复现")
    parser.add_argument("--tip-offset", nargs=3, type=float, help="自定义手指局部偏移，始终为米")
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--explain", action="store_true", help="在 stderr 打印各次尝试的迭代误差")
    args = parser.parse_args()
    try:
        result = inverse_kinematics(args.target, unit=args.unit, initial_angles=args.initial,
                                   tolerance=args.tolerance, max_iterations=args.max_iterations,
                                   restarts=args.restarts, damping=args.damping, max_step_deg=args.max_step,
                                   tip_offset=args.tip_offset, urdf_path=args.urdf,
                                   random_seed=args.random_seed, record_history=args.explain)
        for item in result.pop("history", []):
            print(f"起点 {item['attempt']} / 迭代 {item['iteration']}: 误差 {item['error']:.6f} {args.unit}", file=sys.stderr)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result["success"]:
            print("未达到容差，已返回本次搜索的最佳近似角度；不代表证明目标不可达。", file=sys.stderr)
            return 2
        return 0
    except (OSError, ValueError, ET.ParseError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"逆运动学计算失败：{error}\n")


if __name__ == "__main__":
    sys.exit(main())
