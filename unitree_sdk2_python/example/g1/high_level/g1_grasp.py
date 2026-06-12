import argparse
import math
import sys
import threading
import time

import numpy as np
from scipy.optimize import least_squares

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.utils.crc import CRC

from rh56e2_modbus_move_once import write_registers
from rh56e2_modbus_probe import ModbusTcpClient, REG, fmt


RIGHT_ARM = [
    ("right_shoulder_pitch", 22),
    ("right_shoulder_roll", 23),
    ("right_shoulder_yaw", 24),
    ("right_elbow", 25),
    ("right_wrist_roll", 26),
    ("right_wrist_pitch", 27),
    ("right_wrist_yaw", 28),
]

LEFT_ARM = [
    ("left_shoulder_pitch", 15),
    ("left_shoulder_roll", 16),
    ("left_shoulder_yaw", 17),
    ("left_elbow", 18),
    ("left_wrist_roll", 19),
    ("left_wrist_pitch", 20),
    ("left_wrist_yaw", 21),
]

ARM_SDK_ENABLE_JOINT = 29

RIGHT_ARM_CHAIN = [
    ([0.0039563, -0.10021, 0.23778], [-0.27931, 5.4949e-05, 0.00019159], [0, 1, 0], [-3.0892, 2.6704]),
    ([0, -0.038, -0.013831], [0.27925, 0, 0], [1, 0, 0], [-2.2515, 1.5882]),
    ([0, -0.00624, -0.1032], [0, 0, 0], [0, 0, 1], [-2.618, 2.618]),
    ([0.015783, 0, -0.080518], [0, 0, 0], [0, 1, 0], [-1.0472, 2.0944]),
    ([0.100, -0.00188791, -0.010], [0, 0, 0], [1, 0, 0], [-1.972222054, 1.972222054]),
    ([0.038, 0, 0], [0, 0, 0], [0, 1, 0], [-1.614429558, 1.614429558]),
    ([0.046, 0, 0], [0, 0, 0], [0, 0, 1], [-1.614429558, 1.614429558]),
]

PALM_FIXED_XYZ = np.array([0.0415, -0.003, 0.0])


def rotx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    return rotz(yaw) @ roty(pitch) @ rotx(roll)


def axis_angle(axis, q):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(q), math.sin(q)
    c1 = 1.0 - c
    return np.array(
        [
            [c + x * x * c1, x * y * c1 - z * s, x * z * c1 + y * s],
            [y * x * c1 + z * s, c + y * y * c1, y * z * c1 - x * s],
            [z * x * c1 - y * s, z * y * c1 + x * s, c + z * z * c1],
        ]
    )


def transform(xyz, rot):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = xyz
    return t


def fk(q):
    t = np.eye(4)
    for qi, (xyz, rpy, axis, _) in zip(q, RIGHT_ARM_CHAIN):
        t = t @ transform(np.array(xyz), rpy_matrix(rpy))
        t = t @ transform(np.zeros(3), axis_angle(axis, qi))
    t = t @ transform(PALM_FIXED_XYZ, np.eye(3))
    return t


def palm_position(q):
    return fk(q)[:3, 3]


def solve_ik(q_start, target_xyz):
    lower = np.array([limit[0] for _, _, _, limit in RIGHT_ARM_CHAIN])
    upper = np.array([limit[1] for _, _, _, limit in RIGHT_ARM_CHAIN])
    q_start = np.clip(q_start, lower, upper)

    def residual(q):
        return np.concatenate([palm_position(q) - target_xyz, 0.03 * (q - q_start)])

    result = least_squares(
        residual,
        q_start,
        bounds=(lower, upper),
        xtol=1e-5,
        ftol=1e-5,
        gtol=1e-5,
        max_nfev=300,
    )
    error = np.linalg.norm(palm_position(result.x) - target_xyz)
    return result.x, error, result


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


class LowStateReader:
    def __init__(self):
        self.low_state = None

    def init(self):
        self.subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.subscriber.Init(self.handler, 10)

    def handler(self, msg: LowState_):
        self.low_state = msg

    def wait(self):
        while self.low_state is None:
            time.sleep(0.02)
        return self.low_state


def joint_positions(low_state, joints):
    return np.array([low_state.motor_state[index].q for _, index in joints])


def write_group(cmd, joints, q_values, kp, kd):
    for (_, index), q in zip(joints, q_values):
        cmd.motor_cmd[index].tau = 0.0
        cmd.motor_cmd[index].q = float(q)
        cmd.motor_cmd[index].dq = 0.0
        cmd.motor_cmd[index].kp = kp
        cmd.motor_cmd[index].kd = kd


def rh56e2_write_hand_pose(args, angle, label):
    speed = [args.hand_speed] * 6
    force = [args.hand_force] * 6

    print(f"right_hand_connect: {args.hand_ip}:{args.hand_port}")
    with ModbusTcpClient(args.hand_ip, args.hand_port, args.hand_timeout, args.hand_unit_id) as client:
        print(f"right_hand_speedSet: {fmt(speed)}")
        write_registers(client, REG["speedSet"], speed)
        time.sleep(0.2)
        print(f"right_hand_forceSet: {fmt(force)}")
        write_registers(client, REG["forceSet"], force)
        time.sleep(0.2)
        print(f"right_hand_angleSet_{label}: {fmt(angle)}")
        write_registers(client, REG["angleSet"], angle)
    print(f"right_hand_{label}_done")


def main():
    parser = argparse.ArgumentParser(
        description="Move G1 right hand to one IK target, hold 10s, return, then stop."
    )
    parser.add_argument("interface", help="Network interface connected to the robot, e.g. enx68da73a54ce1")
    parser.add_argument("--x", type=float, required=True, help="Target palm x in torso_link frame, meters.")
    parser.add_argument("--y", type=float, required=True, help="Target palm y in torso_link frame, meters.")
    parser.add_argument("--z", type=float, required=True, help="Target palm z in torso_link frame, meters.")
    parser.add_argument("--move-duration", type=float, default=4.0, help="Seconds to move to the target.")
    parser.add_argument("--hold-duration", type=float, default=10.0, help="Seconds to hold at the target.")
    parser.add_argument("--return-duration", type=float, default=4.0, help="Seconds to return to start.")
    parser.add_argument("--kp", type=float, default=35.0, help="Right arm position gain.")
    parser.add_argument("--kd", type=float, default=1.2, help="Right arm damping gain.")
    parser.add_argument("--hold-kp", type=float, default=60.0, help="Left arm hold gain.")
    parser.add_argument("--hold-kd", type=float, default=1.5, help="Left arm hold damping.")
    parser.add_argument("--no-hand-grasp", action="store_true", help="Only move the right arm; do not close the RH56E2 hand.")
    parser.add_argument("--hand-ip", default="192.168.124.210", help="Right RH56E2 Modbus TCP IP.")
    parser.add_argument("--hand-port", type=int, default=6000, help="Right RH56E2 Modbus TCP port.")
    parser.add_argument("--hand-unit-id", type=int, default=1, help="Right RH56E2 Modbus unit id.")
    parser.add_argument("--hand-timeout", type=float, default=2.0, help="Right RH56E2 Modbus TCP timeout.")
    parser.add_argument("--hand-speed", type=int, default=250, help="Right hand grasp speed, 0..1000.")
    parser.add_argument("--hand-force", type=int, default=250, help="Right hand grasp force, 0..1000.")
    parser.add_argument(
        "--hand-open-angle",
        type=int,
        nargs=6,
        default=[700, 700, 700, 700, 700, 700],
        metavar=("A0", "A1", "A2", "A3", "A4", "A5"),
        help="Right hand pre-open angle command, six values in 0..1000.",
    )
    parser.add_argument(
        "--hand-grasp-angle",
        type=int,
        nargs=6,
        default=[0, 0, 0, 0, 0, 0],
        metavar=("A0", "A1", "A2", "A3", "A4", "A5"),
        help="Right hand grasp angle command, six values in 0..1000.",
    )
    parser.add_argument("--yes", action="store_true", help="Confirm the robot is stable and the arm has clear space.")
    args = parser.parse_args()

    if not args.yes:
        raise SystemExit("Refusing to move without --yes.")

    ChannelFactoryInitialize(0, args.interface)
    reader = LowStateReader()
    reader.init()
    low_state = reader.wait()

    q_right_start = joint_positions(low_state, RIGHT_ARM)
    q_left_hold = joint_positions(low_state, LEFT_ARM)

    target = np.array([args.x, args.y, args.z], dtype=float)
    q_right_goal, error, result = solve_ik(q_right_start, target)

    print(f"current_palm_xyz: {palm_position(q_right_start).tolist()}")
    print(f"target_palm_xyz: {target.tolist()}")
    print(f"solved_palm_xyz: {palm_position(q_right_goal).tolist()}")
    print(f"position_error_m: {error:.4f}")
    print(f"ik_success: {result.success}, message: {result.message}")
    if error > 0.03:
        raise SystemExit("IK error is too large; refusing to move.")

    if not args.no_hand_grasp:
        rh56e2_write_hand_pose(args, args.hand_open_angle, "open")
        time.sleep(1.5)

    publisher = ChannelPublisher("rt/arm_sdk", LowCmd_)
    publisher.Init()
    cmd = unitree_hg_msg_dds__LowCmd_()
    crc = CRC()

    start_time = time.monotonic()
    total = args.move_duration + args.hold_duration + args.return_duration
    dt = 0.02
    next_tick = start_time
    grasp_thread = None
    grasp_started = False
    grasp_error = []

    while True:
        now = time.monotonic()
        elapsed = now - start_time
        if elapsed > total:
            break

        if now < next_tick:
            time.sleep(min(next_tick - now, 0.005))
            continue
        next_tick += dt

        if elapsed < args.move_duration:
            r = smoothstep(elapsed / args.move_duration)
            q_right = (1.0 - r) * q_right_start + r * q_right_goal
        elif elapsed < args.move_duration + args.hold_duration:
            q_right = q_right_goal
            if not args.no_hand_grasp and not grasp_started:
                grasp_started = True

                def run_grasp():
                    try:
                        rh56e2_write_hand_pose(args, args.hand_grasp_angle, "grasp")
                    except Exception as exc:
                        grasp_error.append(exc)
                        print(f"right_hand_grasp_failed: {exc}", file=sys.stderr)

                grasp_thread = threading.Thread(target=run_grasp, name="right_hand_grasp", daemon=True)
                grasp_thread.start()
        else:
            t_return = elapsed - args.move_duration - args.hold_duration
            r = smoothstep(t_return / args.return_duration)
            q_right = (1.0 - r) * q_right_goal + r * q_right_start

        cmd.motor_cmd[ARM_SDK_ENABLE_JOINT].q = 1.0
        write_group(cmd, LEFT_ARM, q_left_hold, args.hold_kp, args.hold_kd)
        write_group(cmd, RIGHT_ARM, q_right, args.kp, args.kd)
        cmd.crc = crc.Crc(cmd)
        publisher.Write(cmd)

    if grasp_thread is not None:
        grasp_thread.join(timeout=max(args.hand_timeout + 1.0, 3.0))
    if grasp_error:
        raise SystemExit(f"Right hand grasp failed: {grasp_error[0]}")

    for i in range(50):
        ratio = 1.0 - (i + 1) / 50.0
        cmd.motor_cmd[ARM_SDK_ENABLE_JOINT].q = ratio
        write_group(cmd, LEFT_ARM, q_left_hold, args.hold_kp * ratio, args.hold_kd * ratio)
        write_group(cmd, RIGHT_ARM, q_right_start, args.kp * ratio, args.kd * ratio)
        cmd.crc = crc.Crc(cmd)
        publisher.Write(cmd)
        time.sleep(dt)

    print("Done!")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
