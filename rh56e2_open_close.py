#!/usr/bin/env python3
"""Open or close the RH56E2 hand over Modbus TCP."""

import argparse
import sys
import time
from types import SimpleNamespace

from rh56e2_hand_only import write_hand_pose


DEFAULT_OPEN_ANGLE = [1000, 1000, 1000, 1000, 1000, 0]
DEFAULT_CLOSE_ANGLE = [0, 0, 0, 0, 0, 400]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Control only the RH56E2 hand open/close motion.")
    parser.add_argument(
        "action",
        choices=("open", "close", "open-close", "close-open"),
        help="Hand action to run.",
    )
    parser.add_argument("--ip", default="192.168.124.210", help="RH56E2 hand IP.")
    parser.add_argument("--port", type=int, default=6000, help="RH56E2 Modbus TCP port.")
    parser.add_argument("--unit-id", type=int, default=1, help="Modbus unit id.")
    parser.add_argument("--timeout", type=float, default=2.0, help="TCP timeout in seconds.")
    parser.add_argument("--speed", type=int, default=200, help="Hand speed, 0..1000.")
    parser.add_argument("--force", type=int, default=1000, help="Hand force, 0..1000.")
    parser.add_argument("--hold", type=float, default=2.0, help="Seconds to hold after each command.")
    parser.add_argument("--pause", type=float, default=0.5, help="Pause between two actions.")
    parser.add_argument(
        "--open-angle",
        type=int,
        nargs=6,
        default=DEFAULT_OPEN_ANGLE,
        metavar=("A0", "A1", "A2", "A3", "A4", "A5"),
        help="Open angle values. Order: pinky ring middle index thumb_bend thumb_rotation.",
    )
    parser.add_argument(
        "--close-angle",
        type=int,
        nargs=6,
        default=DEFAULT_CLOSE_ANGLE,
        metavar=("A0", "A1", "A2", "A3", "A4", "A5"),
        help="Close angle values. Order: pinky ring middle index thumb_bend thumb_rotation.",
    )
    parser.add_argument("--read-before", action="store_true", help="Read hand state before the first command.")
    parser.add_argument("--read-after", action="store_true", help="Read hand state after the last command.")
    parser.add_argument("--yes", action="store_true", help="Confirm the hand has clear space.")
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> int:
    if not args.yes:
        print("Refusing to move the hand without --yes.", file=sys.stderr)
        return 1
    if args.speed < 0 or args.speed > 1000 or args.force < 0 or args.force > 1000:
        print("Refusing hand command: speed/force must be in 0..1000.", file=sys.stderr)
        return 2
    if args.hold < 0 or args.pause < 0:
        print("Refusing hand command: hold/pause cannot be negative.", file=sys.stderr)
        return 2
    if any(value < 0 or value > 1000 for value in args.open_angle + args.close_angle):
        print("Refusing hand command: all angle values must be in 0..1000.", file=sys.stderr)
        return 2
    return 0


def make_hand_args(args: argparse.Namespace, read_before: bool, read_after: bool) -> SimpleNamespace:
    return SimpleNamespace(
        ip=args.ip,
        port=args.port,
        unit_id=args.unit_id,
        timeout=args.timeout,
        speed=args.speed,
        force=args.force,
        hold=args.hold,
        read_before=read_before,
        read_after=read_after,
    )


def action_sequence(args: argparse.Namespace):
    if args.action == "open":
        return [("open", args.open_angle)]
    if args.action == "close":
        return [("close", args.close_angle)]
    if args.action == "open-close":
        return [("open", args.open_angle), ("close", args.close_angle)]
    return [("close", args.close_angle), ("open", args.open_angle)]


def main() -> int:
    args = parse_args()
    error_code = validate_args(args)
    if error_code:
        return error_code

    sequence = action_sequence(args)
    for index, (label, angle) in enumerate(sequence):
        read_before = args.read_before and index == 0
        read_after = args.read_after and index == len(sequence) - 1
        print(f"hand_action: {label}, angle={angle}")
        write_hand_pose(make_hand_args(args, read_before, read_after), list(angle), label)
        if index != len(sequence) - 1:
            time.sleep(args.pause)

    return 0


if __name__ == "__main__":
    sys.exit(main())
