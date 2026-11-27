#!/usr/bin/env python3
"""Minimal hello-world Fairino example using airo-robots.

This script intentionally does very little:
- Connect to the controller
- Print current joints and TCP position
- Optionally jog one joint by a small amount

Examples:
  python hello_fairino_minimal.py --ip-address 192.168.58.2
  python hello_fairino_minimal.py --ip-address 192.168.58.2 --do-motion
"""

from __future__ import annotations

import argparse
import math
import time

from airo_robots.manipulators.hardware.fairino import Fairino


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Minimal Fairino hello-world script.")
    parser.add_argument("--ip-address", default="192.168.58.2", help="Controller IP address")
    parser.add_argument("--do-motion", action="store_true", help="If set, perform one small joint jog")
    parser.add_argument("--joint-index", type=int, choices=[1, 2, 3, 4, 5, 6], default=6, help="Joint to jog")
    parser.add_argument("--joint-delta-deg", type=float, default=5.0, help="Jog magnitude in degrees")
    parser.add_argument("--joint-speed", type=float, default=0.15, help="Joint speed in rad/s")
    parser.add_argument(
        "--reset-before-motion",
        action="store_true",
        help="Reset controller errors before sending the motion command.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    joint_i = args.joint_index - 1

    with Fairino(args.ip_address) as robot:
        print(f"Connected to {args.ip_address}")

        joints = robot.get_joint_configuration()
        tcp_pose = robot.get_tcp_pose()

        print("Joints [rad]:", joints)
        print("TCP position [m]:", tcp_pose[:3, 3])

        if not args.do_motion:
            print("No motion requested. Use --do-motion to jog one joint.")
            return

        target = joints.copy()
        target[joint_i] += math.radians(args.joint_delta_deg)

        print(
            f"Jogging joint {args.joint_index} by +{args.joint_delta_deg:.2f} deg "
            f"at {args.joint_speed:.2f} rad/s..."
        )
        if args.reset_before_motion:
            robot.robot.ResetAllError()
            time.sleep(0.2)

        robot.move_to_joint_configuration(target, joint_speed=args.joint_speed).wait(timeout=10.0)
        print("Done.")


if __name__ == "__main__":
    main()
