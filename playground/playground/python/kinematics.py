"""六关节正运动学：4×4 平移/旋转矩阵连乘，输出 Base 坐标系下的活动手指指尖。

输入关节角度使用度，内部长度使用米。无需启动浏览器或 WebSocket。
完整推导、指尖定义和使用示例见本目录 KINEMATICS.md。
"""

import argparse
from dataclasses import dataclass
from functools import lru_cache
import json
import math
from numbers import Real
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

DEFAULT_URDF = Path(__file__).resolve().parents[1] / "public/URDF/genkiarm.urdf"
JOINT_NAMES = ("Rotation", "Rotation2", "Rotation3", "Rotation4", "Rotation5", "Rotation6")


def translation(x, y, z):
    """平移矩阵：把局部原点放到父坐标系的 (x, y, z)。"""
    return np.array([[1, 0, 0, x],
                     [0, 1, 0, y],
                     [0, 0, 1, z],
                     [0, 0, 0, 1]], dtype=float)


def rotation_x(angle):
    """绕局部 X 轴旋转，angle 单位为弧度。"""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0],
                     [0, s, c, 0], [0, 0, 0, 1]], dtype=float)


def rotation_y(angle):
    """绕局部 Y 轴旋转，angle 单位为弧度。"""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0],
                     [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)


def rotation_z(angle):
    """绕局部 Z 轴旋转，angle 单位为弧度。"""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0],
                     [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def rpy_rotation(roll, pitch, yaw):
    """URDF 的初始姿态：Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    return rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)


def axis_rotation(axis, angle):
    """本模型仅使用 X、Y、Z 正方向转轴，直接选对应的基础旋转矩阵。"""
    rotations = {(1.0, 0.0, 0.0): rotation_x,
                 (0.0, 1.0, 0.0): rotation_y,
                 (0.0, 0.0, 1.0): rotation_z}
    try:
        return rotations[tuple(axis)](angle)
    except KeyError as error:
        raise ValueError(f"当前教学实现只支持本模型的 X/Y/Z 正向转轴，实际为 {axis}。") from error


def _triple(element, attribute, default=(0.0, 0.0, 0.0)):
    values = tuple(float(v) for v in element.get(attribute, "").split()) if element is not None else ()
    values = values or default
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError(f"URDF 的 {attribute} 必须是三个有限数字。")
    return values


@dataclass(frozen=True)
class JointSpec:
    name: str
    xyz: tuple
    rpy: tuple
    axis: tuple
    lower: float
    upper: float


@lru_cache(maxsize=8)
def load_joint_chain(urdf_path=DEFAULT_URDF):
    """直接读取模型，保留 origin 中的 1.57 原值，不擅自替换成 π/2。"""
    root = ET.parse(urdf_path).getroot()
    chain = []
    parent_link = "Base"
    for name in JOINT_NAMES:
        joint = root.find(f"joint[@name='{name}']")
        if joint is None or joint.get("type") != "revolute":
            raise ValueError(f"缺少本模型所需的旋转关节 {name}。")
        if joint.find("parent").get("link") != parent_link:
            raise ValueError(f"{name} 不在预期的 Base → zhua 串联链中。")
        parent_link = joint.find("child").get("link")
        limit = joint.find("limit")
        chain.append(JointSpec(name, _triple(joint.find("origin"), "xyz"),
                               _triple(joint.find("origin"), "rpy"),
                               _triple(joint.find("axis"), "xyz", (1.0, 0.0, 0.0)),
                               float(limit.get("lower")), float(limit.get("upper"))))
    if parent_link != "zhua":
        raise ValueError("六关节链末端必须为活动手指 zhua。")
    return tuple(chain)


@lru_cache(maxsize=8)
def fingertip_offset(urdf_path=DEFAULT_URDF):
    """约定指尖点：手指网格局部 Z 最高端面顶点包围框的中心，单位米。

    这是本模型的几何取点约定，不是经过实物标定的夹持中心。
    """
    root = ET.parse(urdf_path).getroot()
    visual = root.find("link[@name='zhua']/visual")
    mesh = visual.find("geometry/mesh") if visual is not None else None
    if mesh is None:
        raise ValueError("zhua 没有手指网格，请通过 tip_offset 指定末端点。")
    mesh_path = Path(urdf_path).resolve().parent / mesh.get("filename")
    raw = mesh_path.read_bytes()
    if len(raw) < 84:
        raise ValueError("手指网格必须为二进制 STL。")
    count = struct.unpack_from("<I", raw, 80)[0]
    if not count or len(raw) != 84 + count * 50:
        raise ValueError("手指网格不是受支持的二进制 STL，请指定 tip_offset。")
    dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    vertices = np.frombuffer(raw, dtype=dtype, count=count, offset=84)["vertices"].reshape(-1, 3).astype(float)
    vertices *= _triple(mesh, "scale", (1.0, 1.0, 1.0))
    origin = visual.find("origin")  # 与前端一致，仅读取 visual 直属的 origin。
    mesh_transform = translation(*_triple(origin, "xyz")) @ rpy_rotation(*_triple(origin, "rpy"))
    vertices = (mesh_transform[:3, :3] @ vertices.T).T + mesh_transform[:3, 3]
    cap = vertices[vertices[:, 2] >= vertices[:, 2].max() - 1e-6]
    return tuple(float(v) for v in (cap.min(axis=0) + cap.max(axis=0)) / 2)


def _finite_values(values, count, label):
    try:
        values = list(values)
    except TypeError as error:
        raise ValueError(f"{label} 需要 {count} 个有限数字。") from error
    if (len(values) != count or any(isinstance(v, (bool, np.bool_)) or not isinstance(v, Real)
                                  or not math.isfinite(v) for v in values)):
        raise ValueError(f"{label} 需要 {count} 个有限数字，不能传字符串或布尔值。")
    return np.asarray(values, dtype=float)


def joint_transforms(angles_deg, *, urdf_path=DEFAULT_URDF, enforce_limits=True):
    """返回每个关节的初始、运动、局部及相对 Base 的累计变换矩阵。"""
    angles = _finite_values(angles_deg, 6, "angles_deg")
    if enforce_limits and np.any(np.abs(angles) > 90):
        raise ValueError("六个关节角度都必须在 -90～90 度之间。")
    total = np.eye(4)
    steps = []
    for joint, angle in zip(load_joint_chain(urdf_path), np.deg2rad(angles)):
        if enforce_limits and not joint.lower - 1e-12 <= angle <= joint.upper + 1e-12:
            raise ValueError(f"{joint.name} 超出 URDF 关节限位。")
        # 1. 放置关节原点；2. 应用安装时的初始朝向；3. 绕自身转轴旋转。
        origin = translation(*joint.xyz) @ rpy_rotation(*joint.rpy)
        rotation = axis_rotation(joint.axis, angle)
        local = origin @ rotation
        # 4. 接到已经计算好的上游关节之后，不能交换矩阵顺序。
        total = total @ local
        steps.append({"name": joint.name, "origin": origin, "rotation": rotation,
                      "local": local, "base": total.copy()})
    return steps


def forward_transform(angles_deg, *, tip_offset=None, urdf_path=DEFAULT_URDF, enforce_limits=True):
    """返回 4×4 的 T_Base_tip；旋转无量纲，平移列单位为米。"""
    steps = joint_transforms(angles_deg, urdf_path=urdf_path, enforce_limits=enforce_limits)
    offset = _finite_values(fingertip_offset(urdf_path) if tip_offset is None else tip_offset, 3, "tip_offset")
    # 6 号关节原点 → 真正选定的指尖点，还需要最后这一次局部平移。
    return steps[-1]["base"] @ translation(*offset)


def forward_kinematics(angles_deg, *, unit="m", tip_offset=None, urdf_path=DEFAULT_URDF, enforce_limits=True):
    """输入 [q1,...,q6]（度），输出指尖 (x,y,z)，默认米，可选 unit='mm'。

    tip_offset 是相对于 zhua 坐标系的三维局部偏移，始终以米传入。
    """
    if unit not in ("m", "mm"):
        raise ValueError("unit 只能是 'm' 或 'mm'。")
    transform = forward_transform(angles_deg, tip_offset=tip_offset, urdf_path=urdf_path, enforce_limits=enforce_limits)
    scale = 1000 if unit == "mm" else 1
    return tuple(float(v) for v in transform[:3, 3] * scale)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles", nargs=6, type=float, metavar="ANGLE", help="按 1～6 号顺序的六个角度（度）")
    parser.add_argument("--unit", choices=("m", "mm"), default="m", help="输出长度单位，默认 m")
    parser.add_argument("--tip-offset", nargs=3, type=float, metavar=("X", "Y", "Z"), help="自定义 zhua 局部末端偏移，单位始终是米")
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF, help="本模型的 URDF 文件路径")
    parser.add_argument("--matrix", action="store_true", help="额外输出完整 T_Base_tip 矩阵（平移单位米）")
    parser.add_argument("--explain", action="store_true", help="在 stderr 逐步打印六个关节的矩阵计算")
    args = parser.parse_args()
    try:
        transform = forward_transform(args.angles, tip_offset=args.tip_offset, urdf_path=args.urdf)
        xyz = transform[:3, 3] * (1000 if args.unit == "mm" else 1)
        offset = fingertip_offset(args.urdf) if args.tip_offset is None else args.tip_offset
        result = {"reference_frame": "Base", "point": "finger_tip" if args.tip_offset is None else "custom_tip",
                  "unit": args.unit, "xyz": dict(zip(("x", "y", "z"), xyz.tolist())),
                  "tip_offset_m": list(offset)}
        if args.matrix:
            result["transform_base_to_tip_m"] = transform.tolist()
        if args.explain:
            for step in joint_transforms(args.angles, urdf_path=args.urdf):
                print(f"\n{step['name']}：初始安装变换 / 关节旋转 / 累计 T_Base_joint", file=sys.stderr)
                for key in ("origin", "rotation", "base"):
                    print(np.array2string(step[key], precision=6, suppress_small=True), file=sys.stderr)
            print(f"\n最后乘上指尖平移 Trans{tuple(offset)}，得到 T_Base_tip：\n{transform}", file=sys.stderr)
        print(json.dumps(result, ensure_ascii=False, indent=2))
    except (OSError, ValueError, ET.ParseError) as error:
        parser.exit(1, f"正运动学计算失败：{error}\n")


if __name__ == "__main__":
    main()
