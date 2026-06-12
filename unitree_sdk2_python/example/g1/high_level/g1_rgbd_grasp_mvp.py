#!/usr/bin/env python3
"""RGB-D guided G1 right-arm grasp MVP.

By default this script only plans from an offline TUM RGB-D frame and prints
the object, pregrasp, grasp, and lift targets. Hardware motion requires
``--execute-arm`` or ``--execute-hand`` plus ``--yes``.
"""

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from g1_right_arm_body_ik_example import (
    ArmSdkController,
    DEFAULT_BASE_LINK_IN_PELVIS_RPY,
    DEFAULT_BASE_LINK_IN_PELVIS_XYZ,
    G1JointIndex,
    JOINT_LIMITS,
    JOINT_NAMES,
    arm_sdk_joints,
    format_joint_delta_table,
    format_joint_table,
    matrix_to_rpy,
    model_to_motor_q,
    motor_to_model_q,
    right_arm_joints,
    right_hand_pose,
    solve_position_ik,
    target_to_pelvis_frame,
    validate_target,
)

HANDS_DIR = Path(__file__).resolve().parents[1] / "hands"
if str(HANDS_DIR) not in sys.path:
    sys.path.insert(0, str(HANDS_DIR))

from rh56e2_hand_only import write_hand_pose  # noqa: E402
from rh56e2_modbus_move_once import read_state as read_modbus_state  # noqa: E402
from rh56e2_modbus_probe import ModbusTcpClient  # noqa: E402

try:
    from g1_inspire_grasp_once import (  # noqa: E402
        INSPIRE_JOINTS,
        RIGHT_HAND,
        InspireStateReader,
        move_pose,
        print_hand_state,
        publish_pose,
        state_positions,
    )
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher  # noqa: E402
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_  # noqa: E402
except Exception:  # pragma: no cover - DDS deps may be absent off robot.
    INSPIRE_JOINTS = []
    RIGHT_HAND = slice(0, 6)
    InspireStateReader = None
    move_pose = None
    print_hand_state = None
    publish_pose = None
    state_positions = None
    ChannelFactoryInitialize = None
    ChannelPublisher = None
    MotorCmds_ = None


TUM_DEPTH_FACTOR = 5000.0
DEFAULT_EXTRINSIC = Path("config/rgbd_grasp_camera_to_base.example.json")


@dataclass
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float
    depth_factor: float


@dataclass
class RgbdFrame:
    rgb_path: Path
    depth_path: Path
    color_bgr: np.ndarray
    depth_m: np.ndarray
    intrinsics: CameraIntrinsics


@dataclass
class TargetEstimate:
    pixel_uv: np.ndarray
    camera_xyz: np.ndarray
    depth_median: float
    valid_depth_count: int
    yaw_image_rad: float
    bbox_xywh: Tuple[int, int, int, int]


@dataclass
class ExtrinsicConfig:
    frame_id: str
    target_frame: str
    translation_xyz: np.ndarray
    rotation_rpy: np.ndarray
    approach_axis_camera: np.ndarray
    workspace: Dict[str, float]

    @property
    def base_from_camera(self) -> np.ndarray:
        transform = np.eye(4)
        transform[:3, :3] = rotation_matrix_from_rpy(self.rotation_rpy)
        transform[:3, 3] = self.translation_xyz
        return transform


@dataclass
class GraspPlan:
    object_base: np.ndarray
    approach_dir_base: np.ndarray
    pregrasp_base: np.ndarray
    grasp_base: np.ndarray
    lift_base: np.ndarray
    image_yaw_rad: float


@dataclass
class IkMove:
    name: str
    target_base: np.ndarray
    target_pelvis: np.ndarray
    q_motor: np.ndarray
    reached: np.ndarray
    reached_rpy: np.ndarray
    residual: float
    iterations: int
    success: bool
    duration: float


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Plan and optionally execute a conservative RGB-D guided G1 grasp.")
    parser.add_argument("network_interface", nargs="?", help="DDS network interface, e.g. eth0")
    parser.add_argument("--dataset-dir", default="d455_tum_rgbd_1280x720", help="TUM RGB-D dataset directory")
    parser.add_argument("--metadata", default=None, help="metadata.json path. Defaults to DATASET/metadata.json")
    parser.add_argument("--rgb", default=None, help="RGB image path. Defaults to association selection")
    parser.add_argument("--depth", default=None, help="Depth image path. Defaults to association selection")
    parser.add_argument("--association-index", type=int, default=-1, help="Association row to use. Default: latest")
    parser.add_argument("--pixel", nargs=2, type=float, metavar=("U", "V"), help="Object center pixel")
    parser.add_argument("--bbox", nargs=4, type=int, metavar=("X", "Y", "W", "H"), help="Object ROI")
    parser.add_argument("--window", type=int, default=31, help="Odd pixel window around --pixel")
    parser.add_argument("--min-depth", type=float, default=0.15, help="Minimum valid depth in meters")
    parser.add_argument("--max-depth", type=float, default=3.0, help="Maximum valid depth in meters")
    parser.add_argument("--camera-to-base-config", default=str(DEFAULT_EXTRINSIC), help="JSON extrinsic config")
    parser.add_argument("--allow-placeholder-extrinsic", action="store_true", help="Allow example extrinsic for execution")
    parser.add_argument("--pregrasp-distance", type=float, default=0.10, help="Back off before grasp, meters")
    parser.add_argument("--palm-offset", type=float, default=0.04, help="Palm target offset from object center, meters")
    parser.add_argument("--lift-distance", type=float, default=0.04, help="Lift distance after closing, meters")
    parser.add_argument("--target-frame", choices=("base_link", "body", "pelvis", "map"), default="base_link")
    parser.add_argument("--base-link-in-pelvis-xyz", nargs=3, type=float, default=DEFAULT_BASE_LINK_IN_PELVIS_XYZ)
    parser.add_argument("--base-link-in-pelvis-rpy", nargs=3, type=float, default=DEFAULT_BASE_LINK_IN_PELVIS_RPY)
    parser.add_argument("--joint-signs", nargs=7, type=float, default=(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0))
    parser.add_argument("--arm-dof", type=int, choices=(5, 7), default=7)
    parser.add_argument("--tolerance", type=float, default=0.025)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--approach-duration", type=float, default=2.0)
    parser.add_argument("--lift-duration", type=float, default=2.0)
    parser.add_argument("--max-joint-speed", type=float, default=0.45)
    parser.add_argument("--max-joint-delta", type=float, default=1.50)
    parser.add_argument("--allow-large-motion", action="store_true")
    parser.add_argument("--kp", type=float, default=40.0)
    parser.add_argument("--kd", type=float, default=1.5)
    parser.add_argument("--hold-after-hand", type=float, default=1.0)
    parser.add_argument("--execute-arm", action="store_true", help="Send right-arm commands")
    parser.add_argument("--execute-hand", action="store_true", help="Send hand commands")
    parser.add_argument("--verify-hand-only", action="store_true", help="Only probe/read the selected hand interface")
    parser.add_argument("--hand-interface", choices=("none", "modbus", "dds"), default="none")
    parser.add_argument("--hand-ip", default="192.168.124.210")
    parser.add_argument("--hand-port", type=int, default=6000)
    parser.add_argument("--hand-unit-id", type=int, default=1)
    parser.add_argument("--hand-timeout", type=float, default=2.0)
    parser.add_argument("--hand-speed", type=int, default=200)
    parser.add_argument("--hand-force", type=int, default=200)
    parser.add_argument("--hand-hold", type=float, default=1.0)
    parser.add_argument("--hand-open-angle", nargs=6, type=int, default=[700, 700, 700, 700, 700, 700])
    parser.add_argument("--hand-grasp-angle", nargs=6, type=int, default=[0, 0, 0, 0, 0, 0])
    parser.add_argument("--dds-open-q", type=float, default=1.0)
    parser.add_argument("--dds-grasp-q", type=float, default=0.0)
    parser.add_argument("--dds-rate", type=float, default=50.0)
    parser.add_argument("--dds-state-timeout", type=float, default=3.0)
    parser.add_argument("--no-prompt", action="store_true")
    parser.add_argument("--yes", action="store_true", help="Confirm the robot and hand have clear space")
    return parser.parse_args()


def load_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def load_intrinsics(metadata_path: Path) -> CameraIntrinsics:
    metadata = load_json(metadata_path)
    intr = metadata["color_intrinsics_for_aligned_depth"]
    return CameraIntrinsics(
        width=int(intr["width"]),
        height=int(intr["height"]),
        fx=float(intr["fx"]),
        fy=float(intr["fy"]),
        ppx=float(intr["ppx"]),
        ppy=float(intr["ppy"]),
        depth_factor=float(metadata.get("tum_depth_factor", TUM_DEPTH_FACTOR)),
    )


def association_paths(dataset_dir: Path, index: int) -> Tuple[Path, Path]:
    rows: List[Tuple[str, str]] = []
    with (dataset_dir / "associations.txt").open("r", encoding="utf-8") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) >= 4:
                rows.append((parts[1], parts[3]))
    if not rows:
        raise RuntimeError(f"no associations found in {dataset_dir / 'associations.txt'}")
    rgb_rel, depth_rel = rows[index]
    return dataset_dir / rgb_rel, dataset_dir / depth_rel


def load_rgbd(args: argparse.Namespace) -> RgbdFrame:
    dataset_dir = Path(args.dataset_dir)
    metadata_path = Path(args.metadata) if args.metadata else dataset_dir / "metadata.json"
    intrinsics = load_intrinsics(metadata_path)
    if args.rgb and args.depth:
        rgb_path = Path(args.rgb)
        depth_path = Path(args.depth)
    elif args.rgb or args.depth:
        raise RuntimeError("--rgb and --depth must be supplied together")
    else:
        rgb_path, depth_path = association_paths(dataset_dir, args.association_index)

    color_bgr = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
    depth_raw = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
    if color_bgr is None:
        raise RuntimeError(f"failed to read RGB image: {rgb_path}")
    if depth_raw is None:
        raise RuntimeError(f"failed to read depth image: {depth_path}")
    if depth_raw.ndim != 2:
        raise RuntimeError(f"expected single-channel depth image, got shape {depth_raw.shape}")
    if color_bgr.shape[:2] != depth_raw.shape[:2]:
        raise RuntimeError(f"RGB/depth shape mismatch: {color_bgr.shape[:2]} vs {depth_raw.shape[:2]}")
    return RgbdFrame(rgb_path, depth_path, color_bgr, depth_raw.astype(np.float32) / intrinsics.depth_factor, intrinsics)


def clamp_bbox(x: int, y: int, w: int, h: int, width: int, height: int) -> Tuple[int, int, int, int]:
    x0 = max(0, min(width - 1, x))
    y0 = max(0, min(height - 1, y))
    x1 = max(x0 + 1, min(width, x + max(1, w)))
    y1 = max(y0 + 1, min(height, y + max(1, h)))
    return x0, y0, x1 - x0, y1 - y0


def bbox_from_pixel(pixel: Sequence[float], window: int, width: int, height: int) -> Tuple[int, int, int, int]:
    half = max(1, int(window) // 2)
    return clamp_bbox(int(round(pixel[0])) - half, int(round(pixel[1])) - half, 2 * half + 1, 2 * half + 1, width, height)


def estimate_image_yaw(us: np.ndarray, vs: np.ndarray) -> float:
    if len(us) < 6:
        return 0.0
    pts = np.column_stack((us.astype(np.float64), vs.astype(np.float64)))
    pts -= np.mean(pts, axis=0)
    cov = pts.T @ pts / max(len(pts) - 1, 1)
    _, eigvecs = np.linalg.eigh(cov)
    axis = eigvecs[:, 1]
    return float(math.atan2(axis[1], axis[0]))


def estimate_target(frame: RgbdFrame, args: argparse.Namespace) -> TargetEstimate:
    height, width = frame.depth_m.shape
    if args.bbox:
        bbox = clamp_bbox(args.bbox[0], args.bbox[1], args.bbox[2], args.bbox[3], width, height)
    elif args.pixel:
        bbox = bbox_from_pixel(args.pixel, args.window, width, height)
    else:
        raise RuntimeError("supply --pixel U V or --bbox X Y W H for the first MVP")

    x, y, bw, bh = bbox
    roi = frame.depth_m[y : y + bh, x : x + bw]
    valid = np.isfinite(roi) & (roi >= args.min_depth) & (roi <= args.max_depth)
    if int(np.count_nonzero(valid)) < 5:
        raise RuntimeError(f"not enough valid depth samples in bbox {bbox}")

    local_vs, local_us = np.nonzero(valid)
    depths = roi[valid].astype(np.float64)
    median_depth = float(np.median(depths))
    keep = np.abs(depths - median_depth) <= max(0.02, 0.06 * median_depth)
    if int(np.count_nonzero(keep)) >= 5:
        local_us = local_us[keep]
        local_vs = local_vs[keep]
        depths = depths[keep]

    us = local_us.astype(np.float64) + x
    vs = local_vs.astype(np.float64) + y
    weights = 1.0 / np.maximum(depths, 1e-6)
    u_mean = float(np.average(us, weights=weights))
    v_mean = float(np.average(vs, weights=weights))
    z = float(np.median(depths))
    intr = frame.intrinsics
    camera_xyz = np.array([(u_mean - intr.ppx) * z / intr.fx, (v_mean - intr.ppy) * z / intr.fy, z], dtype=float)
    return TargetEstimate(np.array([u_mean, v_mean]), camera_xyz, z, int(len(depths)), estimate_image_yaw(us, vs), bbox)


def rotation_matrix_from_rpy(rpy: Sequence[float]) -> np.ndarray:
    roll, pitch, yaw = [float(v) for v in rpy]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def transform_point(transform: np.ndarray, point_xyz: Sequence[float]) -> np.ndarray:
    point_h = np.ones(4)
    point_h[:3] = np.asarray(point_xyz, dtype=float)
    return (transform @ point_h)[:3]


def load_extrinsic(path: Path) -> ExtrinsicConfig:
    data = load_json(path)
    for key in ("translation_xyz_m", "rotation_rpy_rad"):
        if len(data.get(key, [])) != 3:
            raise RuntimeError(f"{path} must contain {key} with 3 values")
    if len(data.get("optical_approach_axis", [])) != 3:
        raise RuntimeError(f"{path} must contain optical_approach_axis with 3 values")
    if data.get("target_frame", "base_link") != "base_link":
        raise RuntimeError("this MVP expects camera extrinsics in base_link")
    return ExtrinsicConfig(
        frame_id=str(data.get("frame_id", "camera")),
        target_frame=str(data.get("target_frame", "base_link")),
        translation_xyz=np.asarray(data["translation_xyz_m"], dtype=float),
        rotation_rpy=np.asarray(data["rotation_rpy_rad"], dtype=float),
        approach_axis_camera=np.asarray(data.get("optical_approach_axis", [0.0, 0.0, 1.0]), dtype=float),
        workspace={k: float(v) for k, v in data.get("workspace_base_link", {}).items()},
    )


def make_grasp_plan(target: TargetEstimate, extrinsic: ExtrinsicConfig, args: argparse.Namespace) -> GraspPlan:
    transform = extrinsic.base_from_camera
    object_base = transform_point(transform, target.camera_xyz)
    approach = transform[:3, :3] @ extrinsic.approach_axis_camera
    norm = float(np.linalg.norm(approach))
    if norm < 1e-6:
        raise RuntimeError("approach axis is near zero")
    approach /= norm
    grasp = object_base - approach * args.palm_offset
    pregrasp = object_base - approach * (args.pregrasp_distance + args.palm_offset)
    lift = grasp.copy()
    lift[2] += args.lift_distance
    return GraspPlan(object_base, approach, pregrasp, grasp, lift, target.yaw_image_rad)


def validate_workspace(point: np.ndarray, workspace: Dict[str, float], label: str) -> None:
    for axis, value, lower, upper in (
        ("x", point[0], workspace.get("x_min"), workspace.get("x_max")),
        ("y", point[1], workspace.get("y_min"), workspace.get("y_max")),
        ("z", point[2], workspace.get("z_min"), workspace.get("z_max")),
    ):
        if lower is not None and value < lower:
            raise RuntimeError(f"{label} {axis}={value:.3f} below workspace minimum {lower:.3f}")
        if upper is not None and value > upper:
            raise RuntimeError(f"{label} {axis}={value:.3f} above workspace maximum {upper:.3f}")


def validate_hand_args(args: argparse.Namespace) -> None:
    if args.hand_interface == "none" and (args.execute_hand or args.verify_hand_only):
        raise RuntimeError("--hand-interface must be modbus or dds for hand actions")
    if not (0 <= args.hand_speed <= 1000 and 0 <= args.hand_force <= 1000):
        raise RuntimeError("Modbus hand speed/force must be in 0..1000")
    if any(value < 0 or value > 1000 for value in args.hand_open_angle + args.hand_grasp_angle):
        raise RuntimeError("Modbus hand angle values must be in 0..1000")
    if not (0.0 <= args.dds_open_q <= 1.0 and 0.0 <= args.dds_grasp_q <= 1.0):
        raise RuntimeError("DDS q values must be in 0..1")


def check_common_safety(args: argparse.Namespace, extrinsic_path: Path) -> None:
    if bool(args.pixel) == bool(args.bbox):
        raise RuntimeError("supply exactly one of --pixel U V or --bbox X Y W H")
    if args.execute_arm and not args.yes:
        raise RuntimeError("refusing arm motion without --yes")
    if args.execute_hand and not args.yes:
        raise RuntimeError("refusing hand motion without --yes")
    if args.execute_arm and extrinsic_path.name.endswith(".example.json") and not args.allow_placeholder_extrinsic:
        raise RuntimeError("refusing arm motion with example extrinsic; provide calibrated --camera-to-base-config")
    if args.window < 3:
        raise RuntimeError("--window must be at least 3")
    if args.min_depth <= 0 or args.max_depth <= args.min_depth:
        raise RuntimeError("invalid depth range")
    if args.pregrasp_distance <= 0 or args.palm_offset < 0 or args.lift_distance < 0:
        raise RuntimeError("invalid grasp distance parameters")
    if min(args.duration, args.approach_duration, args.lift_duration) <= 0:
        raise RuntimeError("motion durations must be positive")
    if args.max_joint_speed <= 0 or args.max_joint_delta <= 0:
        raise RuntimeError("joint speed and delta limits must be positive")
    if args.hold_after_hand < 0 or args.hand_hold <= 0 or args.dds_rate <= 0:
        raise RuntimeError("invalid hand timing parameters")
    validate_hand_args(args)


def solve_ik_moves(plan: GraspPlan, args: argparse.Namespace, waist_q: np.ndarray, seed: Optional[np.ndarray]) -> List[IkMove]:
    signs = np.where(np.asarray(args.joint_signs, dtype=float) >= 0.0, 1.0, -1.0)
    joints = right_arm_joints(args.arm_dof)
    targets = [
        ("pregrasp", plan.pregrasp_base, args.duration),
        ("grasp", plan.grasp_base, args.approach_duration),
        ("lift", plan.lift_base, args.lift_duration),
    ]
    moves: List[IkMove] = []
    current_seed = seed
    for name, base_target, duration in targets:
        pelvis_target, _ = target_to_pelvis_frame(
            base_target,
            args.target_frame,
            args.base_link_in_pelvis_xyz,
            args.base_link_in_pelvis_rpy,
        )
        validate_target(pelvis_target)
        ik = solve_position_ik(pelvis_target, waist_q, joints, signs, current_seed, args.tolerance)
        pose = right_hand_pose(ik.q_model, waist_q, joints)
        moves.append(
            IkMove(
                name,
                base_target,
                pelvis_target,
                model_to_motor_q(ik.q_model, signs),
                ik.reached,
                matrix_to_rpy(pose[:3, :3]),
                ik.residual,
                ik.iterations,
                ik.success,
                duration,
            )
        )
        current_seed = ik.q_model
    return moves


def validate_ik_moves(moves: Sequence[IkMove], joints: Sequence[int]) -> None:
    for move in moves:
        if not move.success:
            raise RuntimeError(f"{move.name} IK did not meet tolerance: residual={move.residual:.4f} m")
        for joint, value in zip(joints, move.q_motor):
            if joint in JOINT_LIMITS:
                lo, hi = JOINT_LIMITS[joint]
                if value < lo or value > hi:
                    raise RuntimeError(f"{move.name} {JOINT_NAMES[joint]}={value:.3f} outside [{lo:.3f}, {hi:.3f}]")


def print_plan_summary(frame: RgbdFrame, target: TargetEstimate, extrinsic: ExtrinsicConfig, plan: GraspPlan) -> None:
    print(f"rgb: {frame.rgb_path}")
    print(f"depth: {frame.depth_path}")
    print(f"target_pixel_uv: {np.array2string(target.pixel_uv, precision=1)}")
    print(f"target_depth_median: {target.depth_median:.3f} m from {target.valid_depth_count} samples")
    print(f"target_camera_xyz: {np.array2string(target.camera_xyz, precision=3)}")
    print(f"camera_frame: {extrinsic.frame_id} -> {extrinsic.target_frame}")
    print(f"object_base_link: {np.array2string(plan.object_base, precision=3)}")
    print(f"approach_dir_base_link: {np.array2string(plan.approach_dir_base, precision=3)}")
    print(f"pregrasp_base_link: {np.array2string(plan.pregrasp_base, precision=3)}")
    print(f"grasp_base_link: {np.array2string(plan.grasp_base, precision=3)}")
    print(f"lift_base_link: {np.array2string(plan.lift_base, precision=3)}")
    print(f"image_major_axis_yaw: {math.degrees(plan.image_yaw_rad):.1f} deg")


def print_ik_summary(moves: Sequence[IkMove], joints: Sequence[int]) -> None:
    for move in moves:
        print(f"\n{move.name}:")
        print(f"  base_link target: {np.array2string(move.target_base, precision=3)}")
        print(f"  pelvis target: {np.array2string(move.target_pelvis, precision=3)}")
        print(f"  reached: {np.array2string(move.reached, precision=3)}")
        print(f"  reached RPY: {np.array2string(move.reached_rpy, precision=3)}")
        print(f"  IK residual: {move.residual:.4f} m after {move.iterations} iterations")
        print(format_joint_table(joints, move.q_motor))


def modbus_hand_namespace(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        ip=args.hand_ip,
        port=args.hand_port,
        unit_id=args.hand_unit_id,
        timeout=args.hand_timeout,
        speed=args.hand_speed,
        force=args.hand_force,
        hold=args.hand_hold,
        read_before=False,
        read_after=True,
    )


def verify_modbus_hand(args: argparse.Namespace) -> None:
    print(f"modbus_connect: {args.hand_ip}:{args.hand_port}")
    with ModbusTcpClient(args.hand_ip, args.hand_port, args.hand_timeout, args.hand_unit_id) as client:
        print("TCP connected")
        read_modbus_state(client, "current")


def ensure_dds_available() -> None:
    if InspireStateReader is None or ChannelPublisher is None or MotorCmds_ is None:
        raise RuntimeError("DDS Inspire dependencies are unavailable")


def dds_current_q(args: argparse.Namespace) -> np.ndarray:
    ensure_dds_available()
    if args.network_interface:
        ChannelFactoryInitialize(0, args.network_interface)
    else:
        ChannelFactoryInitialize(0)
    reader = InspireStateReader()
    reader.init()
    state = reader.wait(args.dds_state_timeout)
    if state is None:
        raise RuntimeError("no rt/inspire/state received; is dfx_inspire_service running?")
    q = np.clip(state_positions(state), 0.0, 1.0)
    print("current DDS hand state:")
    print_hand_state(q)
    return q


def run_dds_hand(args: argparse.Namespace, label: str, q_value: float) -> None:
    q_start = dds_current_q(args)
    q_goal = q_start.copy()
    q_goal[RIGHT_HAND] = q_value
    publisher = ChannelPublisher("rt/inspire/cmd", MotorCmds_)
    publisher.Init()
    print(f"dds_hand_{label}: joints={INSPIRE_JOINTS}, target_q={q_goal.tolist()}")
    move_pose(publisher, q_start, q_goal, args.hand_hold, args.dds_rate)
    publish_pose(publisher, q_goal, args.hold_after_hand, args.dds_rate)


def verify_hand(args: argparse.Namespace) -> None:
    if args.hand_interface == "modbus":
        verify_modbus_hand(args)
    elif args.hand_interface == "dds":
        dds_current_q(args)
    else:
        print("hand_interface: none")


def open_hand(args: argparse.Namespace) -> None:
    if args.hand_interface == "modbus":
        write_hand_pose(modbus_hand_namespace(args), list(args.hand_open_angle), "open")
    elif args.hand_interface == "dds":
        run_dds_hand(args, "open", args.dds_open_q)


def close_hand(args: argparse.Namespace) -> None:
    if args.hand_interface == "modbus":
        write_hand_pose(modbus_hand_namespace(args), list(args.hand_grasp_angle), "grasp")
    elif args.hand_interface == "dds":
        run_dds_hand(args, "grasp", args.dds_grasp_q)


def move_arm_sequence(
    controller: ArmSdkController,
    args: argparse.Namespace,
    moves: Sequence[IkMove],
    current_q: np.ndarray,
    current_positions: Dict[int, float],
) -> None:
    joints = right_arm_joints(args.arm_dof)
    previous_q = current_q
    for move in moves:
        deltas = np.abs(move.q_motor[: len(previous_q)] - previous_q)
        max_delta = float(np.max(deltas)) if len(deltas) else 0.0
        requested_speed = max_delta / max(move.duration, 1e-6)
        if max_delta > args.max_joint_delta and not args.allow_large_motion:
            print(format_joint_delta_table(joints, previous_q, move.q_motor), file=sys.stderr)
            raise RuntimeError(f"{move.name} max joint delta {max_delta:.3f} rad exceeds {args.max_joint_delta:.3f}")
        runtime = max(move.duration, max_delta / max(args.max_joint_speed, 1e-3))
        goal_positions = {joint: float(value) for joint, value in zip(joints, move.q_motor)}
        if requested_speed > args.max_joint_speed:
            print(
                f"arm_move_{move.name}: requested speed {requested_speed:.3f} rad/s exceeds "
                f"{args.max_joint_speed:.3f}; extending duration to {runtime:.2f}s"
            )
        else:
            print(f"arm_move_{move.name}: duration={runtime:.2f}s")
        controller.move_to(goal_positions, runtime, hold_time=0.0, kp=args.kp, kd=args.kd, release=False)
        current_positions.update(goal_positions)
        previous_q = move.q_motor


def release_arm(controller: ArmSdkController, args: argparse.Namespace) -> None:
    try:
        hold_positions = controller.current_positions(arm_sdk_joints(args.arm_dof))
        controller.release(hold_positions, args.kp, args.kd, release_time=1.0)
        print("arm_sdk released.")
    except Exception as exc:
        print(f"Failed to release arm_sdk cleanly: {exc}", file=sys.stderr)


def maybe_prompt(args: argparse.Namespace) -> None:
    if not args.no_prompt:
        print("WARNING: robot motion may run. Confirm clear workspace and reachable E-stop.")
        input("Press Enter to continue, or Ctrl-C to abort...")


def main() -> int:
    args = parse_args()
    extrinsic_path = Path(args.camera_to_base_config)
    try:
        check_common_safety(args, extrinsic_path)
    except RuntimeError as exc:
        print(f"Refusing command: {exc}", file=sys.stderr)
        return 2

    if args.verify_hand_only:
        try:
            verify_hand(args)
        except Exception as exc:
            print(f"Hand verification failed: {exc}", file=sys.stderr)
            return 3
        return 0

    controller: Optional[ArmSdkController] = None
    try:
        frame = load_rgbd(args)
        target = estimate_target(frame, args)
        extrinsic = load_extrinsic(extrinsic_path)
        plan = make_grasp_plan(target, extrinsic, args)
        for label, point in (
            ("object", plan.object_base),
            ("pregrasp", plan.pregrasp_base),
            ("grasp", plan.grasp_base),
            ("lift", plan.lift_base),
        ):
            validate_workspace(point, extrinsic.workspace, label)

        waist_q = np.zeros(3)
        seed = None
        current_q = np.zeros(len(right_arm_joints(args.arm_dof)))
        current_positions: Dict[int, float] = {}
        if args.execute_arm:
            controller = ArmSdkController(args.network_interface, args.arm_dof, control_dt=0.02)
            controller.init()
            current_positions = controller.current_positions(arm_sdk_joints(args.arm_dof))
            joints = right_arm_joints(args.arm_dof)
            current_q = np.array([current_positions[joint] for joint in joints])
            signs = np.where(np.asarray(args.joint_signs, dtype=float) >= 0.0, 1.0, -1.0)
            seed = motor_to_model_q(current_q, signs)
            waist_q = np.array(
                [
                    current_positions[G1JointIndex.WaistYaw],
                    current_positions[G1JointIndex.WaistRoll],
                    current_positions[G1JointIndex.WaistPitch],
                ]
            )

        moves = solve_ik_moves(plan, args, waist_q, seed)
        joints = right_arm_joints(args.arm_dof)
        validate_ik_moves(moves, joints)
        print_plan_summary(frame, target, extrinsic, plan)
        print_ik_summary(moves, joints)

        if not args.execute_arm and not args.execute_hand:
            print("\nDry run only. Add --execute-arm and/or --execute-hand with --yes to command hardware.")
            return 0

        maybe_prompt(args)
        if args.execute_hand:
            print("Step 1: opening hand.")
            open_hand(args)
        if args.execute_arm:
            assert controller is not None
            print("Step 2: moving through pregrasp, grasp, and lift.")
            move_arm_sequence(controller, args, moves, current_q, current_positions)
        if args.execute_hand:
            print("Step 3: closing hand at grasp/lift target.")
            close_hand(args)
            if args.hold_after_hand > 0.0:
                time.sleep(args.hold_after_hand)
        print("Done.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted by user.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"RGB-D grasp failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if controller is not None:
            release_arm(controller, args)


if __name__ == "__main__":
    sys.exit(main())
