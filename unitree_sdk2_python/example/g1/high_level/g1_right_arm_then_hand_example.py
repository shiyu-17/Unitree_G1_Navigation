#!/usr/bin/env python3
"""Move only the G1 right arm to a body-frame target, then control only the hand.

Sequence:
1. Open the RH56E2 hand.
2. Move only the right arm to the requested IK target with rt/arm_sdk.
3. Hold the arm at the target.
4. Send one RH56E2 Modbus TCP hand command while the arm remains held.
5. Return the right arm to its initial pose.
"""

import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Dict, Iterable, Optional

import numpy as np

from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map

from g1_right_arm_body_ik_example import (
    ArmSdkController,
    G1JointIndex,
    JOINT_LIMITS,
    JOINT_NAMES,
    DEFAULT_BASE_LINK_IN_PELVIS_RPY,
    DEFAULT_BASE_LINK_IN_PELVIS_XYZ,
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


PROTECTED_JOINT_NAMES = {
    0: "LeftHipPitch",
    1: "LeftHipRoll",
    2: "LeftHipYaw",
    3: "LeftKnee",
    4: "LeftAnklePitch",
    5: "LeftAnkleRoll",
    6: "RightHipPitch",
    7: "RightHipRoll",
    8: "RightHipYaw",
    9: "RightKnee",
    10: "RightAnklePitch",
    11: "RightAnkleRoll",
    12: "WaistYaw",
    13: "WaistRoll",
    14: "WaistPitch",
}
PROTECTED_JOINTS = list(PROTECTED_JOINT_NAMES.keys())
class ProtectedBodyMoved(RuntimeError):
    pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Move right arm to an IK target, hold it, then command only the RH56E2 hand."
    )
    parser.add_argument("network_interface", nargs="?", help="DDS network interface, e.g. eth0")
    parser.add_argument(
        "--target",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        default=(0.30, -0.20, 0.10),
        help="Right hand target in --target-frame, meters. x forward, y left, z up for base_link/body.",
    )
    parser.add_argument(
        "--target-frame",
        choices=("base_link", "body", "pelvis", "map"),
        default="base_link",
        help="Frame of --target.",
    )
    parser.add_argument(
        "--base-link-in-pelvis-xyz",
        nargs=3,
        type=float,
        default=DEFAULT_BASE_LINK_IN_PELVIS_XYZ,
        metavar=("X", "Y", "Z"),
        help="Approximate navigation base_link origin expressed in URDF pelvis frame.",
    )
    parser.add_argument(
        "--base-link-in-pelvis-rpy",
        nargs=3,
        type=float,
        default=DEFAULT_BASE_LINK_IN_PELVIS_RPY,
        metavar=("R", "P", "Y"),
        help="Approximate base_link orientation in pelvis frame.",
    )
    parser.add_argument(
        "--joint-signs",
        nargs=7,
        type=float,
        default=(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0),
        metavar=("SP", "SR", "SY", "EL", "WR", "WP", "WY"),
        help="Motor sign calibration for right arm joints: motor_q = sign * model_q.",
    )
    parser.add_argument("--arm-dof", type=int, choices=(5, 7), default=7, help="Use 5-DOF or 7-DOF G1 arm layout.")
    parser.add_argument("--tolerance", type=float, default=0.025, help="IK position tolerance in meters.")
    parser.add_argument("--duration", type=float, default=4.0, help="Minimum arm motion duration in seconds.")
    parser.add_argument("--max-joint-speed", type=float, default=0.45, help="Maximum planned joint speed in rad/s.")
    parser.add_argument("--max-joint-delta", type=float, default=2.80, help="Reject execution above this joint delta.")
    parser.add_argument("--allow-large-motion", action="store_true", help="Disable max-joint-delta rejection.")
    parser.add_argument("--kp", type=float, default=40.0, help="Arm joint position kp.")
    parser.add_argument("--kd", type=float, default=1.5, help="Arm joint position kd.")
    parser.add_argument("--hold-after-hand", type=float, default=2.0, help="Seconds to keep holding after hand command.")
    parser.add_argument("--return-duration", type=float, default=4.0, help="Seconds to return the arm to its initial pose.")
    parser.add_argument("--keep-arm-enabled", action="store_true", help="Deprecated; arm_sdk is always released on exit.")
    parser.add_argument(
        "--protected-joint-threshold",
        type=float,
        default=0.05,
        help="Abort if any leg, waist, or left-arm joint moves more than this many radians.",
    )
    parser.add_argument("--disable-body-guard", action="store_true", help="Do not abort when protected joints move.")
    parser.add_argument("--no-prompt", action="store_true", help="Do not ask for confirmation before execution.")

    parser.add_argument("--hand-ip", default="192.168.124.210", help="RH56E2 hand IP.")
    parser.add_argument("--hand-port", type=int, default=6000, help="RH56E2 Modbus TCP port.")
    parser.add_argument("--hand-unit-id", type=int, default=1, help="Modbus unit id.")
    parser.add_argument("--hand-timeout", type=float, default=2.0, help="TCP timeout in seconds.")
    parser.add_argument("--hand-speed", type=int, default=250, help="Hand speed, 0..1000.")
    parser.add_argument("--hand-force", type=int, default=250, help="Hand force, 0..1000.")
    parser.add_argument("--hand-hold", type=float, default=2.0, help="Seconds to wait after angle command.")
    parser.add_argument("--hand-read-before", action="store_true", help="Read hand state before moving.")
    parser.add_argument("--hand-read-after", action="store_true", help="Read hand state after moving.")
    parser.add_argument("--skip-initial-hand-open", action="store_true", help="Do not open the hand before arm motion.")
    parser.add_argument(
        "--hand-angle",
        type=int,
        nargs=6,
        default=None,
        metavar=("A0", "A1", "A2", "A3", "A4", "A5"),
        help="Six hand angle values in 0..1000.",
    )
    parser.add_argument("--hand-open", action="store_true", help="Send open preset [700]*6 after arm reaches target.")
    parser.add_argument("--hand-grasp", action="store_true", help="Send grasp preset [0]*6 after arm reaches target.")
    parser.add_argument("--yes", action="store_true", help="Confirm the arm and hand have clear space.")
    return parser.parse_args()


def validate_hand_args(args: argparse.Namespace) -> None:
    if args.hand_speed < 0 or args.hand_speed > 1000:
        raise ValueError("--hand-speed must be in 0..1000.")
    if args.hand_force < 0 or args.hand_force > 1000:
        raise ValueError("--hand-force must be in 0..1000.")
    if args.hand_hold < 0:
        raise ValueError("--hand-hold cannot be negative.")
    if args.return_duration <= 0:
        raise ValueError("--return-duration must be positive.")
    selected = sum([args.hand_angle is not None, args.hand_open, args.hand_grasp])
    if selected != 1:
        raise ValueError("Use exactly one of --hand-angle, --hand-open, or --hand-grasp.")


def hand_command_args(args: argparse.Namespace) -> argparse.Namespace:
    if args.hand_open:
        angle = [700, 700, 700, 700, 700, 700]
        label = "open"
    elif args.hand_grasp:
        angle = [0, 0, 0, 0, 0, 0]
        label = "grasp"
    else:
        angle = args.hand_angle
        label = "custom"

    if any(value < 0 or value > 1000 for value in angle):
        raise ValueError("All hand angle values must be in 0..1000.")

    return argparse.Namespace(
        ip=args.hand_ip,
        port=args.hand_port,
        unit_id=args.hand_unit_id,
        timeout=args.hand_timeout,
        speed=args.hand_speed,
        force=args.hand_force,
        hold=args.hand_hold,
        read_before=args.hand_read_before,
        read_after=args.hand_read_after,
        angle=angle,
        label=label,
    )


def initial_open_hand_args(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        ip=args.hand_ip,
        port=args.hand_port,
        unit_id=args.hand_unit_id,
        timeout=args.hand_timeout,
        speed=args.hand_speed,
        force=args.hand_force,
        hold=args.hand_hold,
        read_before=args.hand_read_before,
        read_after=False,
    )


def hold_arm_until_stopped(
    controller: ArmSdkController,
    hold_positions: Dict[int, float],
    kp: float,
    kd: float,
    stop_event: threading.Event,
    guard: Optional["BodyMotionGuard"],
    errors: list,
) -> None:
    try:
        while not stop_event.is_set():
            if guard is not None:
                guard.check()
            controller.write_arm_command(hold_positions, kp, kd, 1.0)
            time.sleep(controller.control_dt)
    except Exception as exc:
        errors.append(exc)
        stop_event.set()


class BodyMotionGuard:
    def __init__(
        self,
        controller: ArmSdkController,
        protected_joints: Iterable[int],
        threshold: float,
    ) -> None:
        self.controller = controller
        self.protected_joints = list(protected_joints)
        self.threshold = threshold
        self.initial_positions = controller.current_positions(self.protected_joints)

    def check(self) -> None:
        current_positions = self.controller.current_positions(self.protected_joints)
        for joint in self.protected_joints:
            delta = abs(current_positions[joint] - self.initial_positions[joint])
            if delta > self.threshold:
                name = PROTECTED_JOINT_NAMES.get(joint, f"joint_{joint}")
                raise ProtectedBodyMoved(
                    f"{name} moved {delta:.4f} rad, threshold is {self.threshold:.4f} rad"
                )


def move_joints_to(
    controller: ArmSdkController,
    joint_goals: Dict[int, float],
    duration: float,
    kp: float,
    kd: float,
    guard: Optional[BodyMotionGuard],
) -> None:
    controlled_joints = list(joint_goals.keys())
    start_positions = controller.current_positions(controlled_joints)

    start_time = time.monotonic()
    next_tick = start_time
    while True:
        now = time.monotonic()
        elapsed = now - start_time
        ratio = min(max(elapsed / duration, 0.0), 1.0)
        ratio = ratio * ratio * (3.0 - 2.0 * ratio)
        targets = {
            joint: start_positions[joint] + ratio * (joint_goals[joint] - start_positions[joint])
            for joint in controlled_joints
        }
        if guard is not None:
            guard.check()
        controller.write_arm_command(targets, kp, kd, 1.0)
        if elapsed >= duration:
            break
        next_tick += controller.control_dt
        time.sleep(max(0.0, next_tick - time.monotonic()))


def raise_if_hold_failed(errors: list) -> None:
    if errors:
        raise errors[0]


def release_arm_sdk_safely(
    _controller: ArmSdkController,
    _hold_positions: Dict[int, float],
    _kp: float,
    _kd: float,
) -> None:
    try:
        arm_action_client = G1ArmActionClient()
        arm_action_client.SetTimeout(10.0)
        arm_action_client.Init()
        code = arm_action_client.ExecuteAction(action_map["release arm"])
        if code == 0:
            print("arm released with official action client.")
        else:
            print(f"Official release arm action returned code {code}.", file=sys.stderr)
    except Exception as exc:
        print(f"Failed to release arm with official action client: {exc}", file=sys.stderr)


def main() -> int:
    args = parse_args()
    if not args.yes:
        print("Refusing to move without --yes.", file=sys.stderr)
        return 1
    try:
        validate_hand_args(args)
        if args.protected_joint_threshold <= 0:
            raise ValueError("--protected-joint-threshold must be positive.")
    except ValueError as exc:
        print(f"Refusing hand command: {exc}", file=sys.stderr)
        return 2

    target = np.asarray(args.target, dtype=float)
    signs = np.asarray(args.joint_signs, dtype=float)
    signs = np.where(signs >= 0.0, 1.0, -1.0)
    right_goal_joints = right_arm_joints(args.arm_dof)

    try:
        pelvis_target, base_link_target = target_to_pelvis_frame(
            target=target,
            target_frame=args.target_frame,
            base_link_in_pelvis_xyz=args.base_link_in_pelvis_xyz,
            base_link_in_pelvis_rpy=args.base_link_in_pelvis_rpy,
        )
        validate_target(pelvis_target)
        hand_args = hand_command_args(args)
    except (RuntimeError, ValueError) as exc:
        print(f"Refusing target/hand command: {exc}", file=sys.stderr)
        return 2

    controller = ArmSdkController(args.network_interface, args.arm_dof, control_dt=0.02)
    controller.init()
    waist_joints = [G1JointIndex.WaistYaw, G1JointIndex.WaistRoll, G1JointIndex.WaistPitch]
    state_joints = right_goal_joints + waist_joints
    current_positions = controller.current_positions(state_joints)
    guard = None
    if not args.disable_body_guard:
        guard = BodyMotionGuard(controller, PROTECTED_JOINTS, args.protected_joint_threshold)
        print(
            "Body guard enabled: legs, waist, and left arm must stay within "
            f"{args.protected_joint_threshold:.3f} rad of their initial positions."
        )
    current_motor_q = np.array([current_positions[joint] for joint in right_goal_joints])
    current_model_seed = motor_to_model_q(current_motor_q, signs)
    current_waist_q = np.array(
        [
            current_positions[G1JointIndex.WaistYaw],
            current_positions[G1JointIndex.WaistRoll],
            current_positions[G1JointIndex.WaistPitch],
        ]
    )

    ik = solve_position_ik(
        target=pelvis_target,
        waist_q=current_waist_q,
        joint_indices=right_goal_joints,
        signs=signs,
        seed=current_model_seed,
        tolerance=args.tolerance,
    )
    right_goal_q = model_to_motor_q(ik.q_model, signs)
    reached_pose = right_hand_pose(ik.q_model, current_waist_q, right_goal_joints)
    reached_rpy = matrix_to_rpy(reached_pose[:3, :3])

    print(f"Input target ({args.target_frame}):", np.array2string(target, precision=3))
    if base_link_target is not None:
        print("Base_link-frame target:", np.array2string(base_link_target, precision=3))
    print("Pelvis-frame IK target:", np.array2string(pelvis_target, precision=3))
    print("URDF reached position:", np.array2string(ik.reached, precision=3))
    print("URDF reached RPY:", np.array2string(reached_rpy, precision=3))
    print(f"IK residual: {ik.residual:.4f} m after {ik.iterations} iterations ({ik.message})")
    print("Right arm command:")
    print(format_joint_table(right_goal_joints, right_goal_q))

    if not ik.success:
        print("Refusing execution because IK did not meet tolerance.", file=sys.stderr)
        return 3

    for joint, value in zip(right_goal_joints, right_goal_q):
        if joint in JOINT_LIMITS:
            lo, hi = JOINT_LIMITS[joint]
            if value < lo or value > hi:
                print(
                    f"Refusing execution: {JOINT_NAMES[joint]}={value:.3f} outside [{lo:.3f}, {hi:.3f}]",
                    file=sys.stderr,
                )
                return 4

    deltas = np.abs(right_goal_q[: len(current_motor_q)] - current_motor_q)
    max_delta = float(np.max(deltas)) if len(deltas) else 0.0
    if max_delta > args.max_joint_delta and not args.allow_large_motion:
        print(
            f"Refusing execution: max joint delta {max_delta:.3f} rad exceeds "
            f"--max-joint-delta {args.max_joint_delta:.3f}.",
            file=sys.stderr,
        )
        print("Joint deltas:", file=sys.stderr)
        print(format_joint_delta_table(right_goal_joints, current_motor_q, right_goal_q), file=sys.stderr)
        return 5

    duration = max(args.duration, max_delta / max(args.max_joint_speed, 1e-3))
    return_positions = {joint: float(value) for joint, value in zip(right_goal_joints, current_motor_q)}
    if not args.no_prompt:
        print("WARNING: hand will open first, right arm will move, hand will move while right arm is held, then right arm will return.")
        input("Press Enter to continue, or Ctrl-C to abort...")

    goal_positions = {joint: float(value) for joint, value in zip(right_goal_joints, right_goal_q)}
    stop_event = threading.Event()
    hold_thread = None
    hold_errors = []
    exit_code = 0
    released = False
    try:
        if not args.skip_initial_hand_open:
            print("Step 1/4: opening hand before arm motion.")
            open_args = initial_open_hand_args(args)
            write_hand_pose(open_args, [700, 700, 700, 700, 700, 700], "initial_open")

        print("Step 2/4: moving right arm only to target; hand remains unchanged.")
        move_joints_to(controller, goal_positions, duration, args.kp, args.kd, guard)

        stop_event.clear()
        hold_thread = threading.Thread(
            target=hold_arm_until_stopped,
            args=(controller, goal_positions, args.kp, args.kd, stop_event, guard, hold_errors),
            name="hold_right_arm_target",
            daemon=True,
        )
        hold_thread.start()

        print("Step 3/4: right arm is held at target; sending hand command.")
        write_hand_pose(hand_args, hand_args.angle, hand_args.label)
        raise_if_hold_failed(hold_errors)
        if args.hold_after_hand > 0.0:
            print(f"Holding arm after hand command for {args.hold_after_hand:.1f}s.")
            hold_end = time.monotonic() + args.hold_after_hand
            while time.monotonic() < hold_end:
                raise_if_hold_failed(hold_errors)
                time.sleep(0.05)

        stop_event.set()
        if hold_thread is not None:
            hold_thread.join(timeout=1.0)
            hold_thread = None
        raise_if_hold_failed(hold_errors)

        print("Step 4/4: returning right arm to initial pose; hand remains unchanged.")
        move_joints_to(controller, return_positions, args.return_duration, args.kp, args.kd, guard)
    except ProtectedBodyMoved as exc:
        print(f"Protected body motion detected: {exc}", file=sys.stderr)
        print("Returning right arm to initial pose and stopping.", file=sys.stderr)
        stop_event.set()
        if hold_thread is not None:
            hold_thread.join(timeout=1.0)
            hold_thread = None
        try:
            move_joints_to(controller, return_positions, args.return_duration, args.kp, args.kd, None)
        finally:
            release_arm_sdk_safely(controller, return_positions, args.kp, args.kd)
            released = True
        return 6
    except KeyboardInterrupt:
        print("Interrupted by user.", file=sys.stderr)
        exit_code = 130
    finally:
        stop_event.set()
        if hold_thread is not None:
            hold_thread.join(timeout=1.0)
        if not released:
            release_arm_sdk_safely(controller, return_positions, args.kp, args.kd)

    if exit_code == 0:
        print("Done.")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
