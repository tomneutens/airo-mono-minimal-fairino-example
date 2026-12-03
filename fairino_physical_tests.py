#!/usr/bin/env python3
"""Physical hardware test suite for Fairino via airo-robots.

These tests are intended for real robot validation, not simulation.
Each test is small and can be run independently.
"""

from __future__ import annotations

import argparse
import math
import time
from typing import Callable

import numpy as np
from airo_robots.manipulators.hardware.fairino import Fairino


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run physical Fairino API tests.")
    parser.add_argument("--ip-address", default="192.168.58.2", help="Fairino controller IP")
    parser.add_argument(
        "--tests",
        default="all",
        help=(
            "Comma-separated list of tests to run: "
            "state,joint,linear,fkik,freedrive,payload,tcp-offset,all"
        ),
    )
    parser.add_argument("--joint-index", type=int, choices=[1, 2, 3, 4, 5, 6], default=6)
    parser.add_argument("--joint-delta-deg", type=float, default=5.0, help="Joint jog size in deg")
    parser.add_argument("--joint-speed", type=float, default=0.15, help="Joint speed in rad/s")
    parser.add_argument("--linear-delta-mm", type=float, default=20.0, help="Linear jog size in mm (Z axis)")
    parser.add_argument("--linear-speed", type=float, default=0.03, help="Linear speed in m/s")
    parser.add_argument("--hold-seconds", type=float, default=1.5, help="Pause at target before returning")
    parser.add_argument("--freedrive-seconds", type=float, default=5.0, help="Freedrive dwell duration")
    parser.add_argument("--continue-on-fail", action="store_true", help="Continue suite after a failed test")
    parser.add_argument("--reset-before-motion", action="store_true", help="Reset controller errors before move tests")
    return parser.parse_args()


def _print_header(name: str) -> None:
    print("\n" + "=" * 72)
    print(f"TEST: {name}")
    print("=" * 72)


def _reset_if_requested(robot: Fairino, enabled: bool) -> None:
    if enabled:
        robot.robot.ResetAllError()
        time.sleep(0.2)


def test_state(robot: Fairino, _: argparse.Namespace) -> None:
    joints = robot.get_joint_configuration()
    tcp_pose = robot.get_tcp_pose()

    if joints.shape != (6,):
        raise RuntimeError(f"Expected 6 joints, got shape {joints.shape}")
    if tcp_pose.shape != (4, 4):
        raise RuntimeError(f"Expected 4x4 TCP pose, got shape {tcp_pose.shape}")

    print("Joints [rad]:", np.round(joints, 4))
    print("TCP position [m]:", np.round(tcp_pose[:3, 3], 4))


def test_joint_jog(robot: Fairino, args: argparse.Namespace) -> None:
    _reset_if_requested(robot, args.reset_before_motion)

    joint_i = args.joint_index - 1
    start = robot.get_joint_configuration()
    target = start.copy()
    target[joint_i] += math.radians(args.joint_delta_deg)

    robot.move_to_joint_configuration(target, joint_speed=args.joint_speed).wait(timeout=12.0)

    after = robot.get_joint_configuration()
    measured = math.degrees(float(after[joint_i] - start[joint_i]))
    print(f"Joint {args.joint_index} commanded delta: +{args.joint_delta_deg:.2f} deg")
    print(f"Joint {args.joint_index} measured delta: {measured:+.2f} deg")

    time.sleep(args.hold_seconds)

    _reset_if_requested(robot, args.reset_before_motion)
    robot.move_to_joint_configuration(start, joint_speed=args.joint_speed).wait(timeout=12.0)


def test_linear_jog(robot: Fairino, args: argparse.Namespace) -> None:
    _reset_if_requested(robot, args.reset_before_motion)

    start = robot.get_tcp_pose()
    target = start.copy()
    target[2, 3] += args.linear_delta_mm / 1000.0

    robot.move_linear_to_tcp_pose(target, linear_speed=args.linear_speed).wait(timeout=15.0)
    after = robot.get_tcp_pose()

    commanded_mm = args.linear_delta_mm
    measured_mm = (after[2, 3] - start[2, 3]) * 1000.0
    print(f"Linear Z commanded delta: +{commanded_mm:.1f} mm")
    print(f"Linear Z measured delta: {measured_mm:+.1f} mm")

    time.sleep(args.hold_seconds)

    _reset_if_requested(robot, args.reset_before_motion)
    robot.move_linear_to_tcp_pose(start, linear_speed=args.linear_speed).wait(timeout=15.0)


def test_fk_ik_consistency(robot: Fairino, _: argparse.Namespace) -> None:
    q = robot.get_joint_configuration()
    pose = robot.forward_kinematics(q)
    q_ik = robot.inverse_kinematics(pose, q)

    if q_ik is None:
        raise RuntimeError("IK returned None for FK pose of current joint configuration")

    err_deg = np.degrees(np.linalg.norm(q_ik - q))
    print(f"FK->IK roundtrip joint-space L2 error: {err_deg:.3f} deg")


def test_freedrive(robot: Fairino, args: argparse.Namespace) -> None:
    print("Entering freedrive. You can gently move the arm now.")
    robot.start_freedrive()
    try:
        time.sleep(max(args.freedrive_seconds, 0.1))
    finally:
        robot.stop_freedrive()
    print("Freedrive exited.")


def test_payload(robot: Fairino, _: argparse.Namespace) -> None:
    # Zero payload/CoG is a safe baseline write test.
    robot.set_payload(0.0, np.zeros(3, dtype=float))
    print("Payload API call completed (mass=0.0kg, CoG=[0,0,0]m).")


def test_tcp_offset(robot: Fairino, _: argparse.Namespace) -> None:
    # Identity offset in tool frame should be a no-op, useful as API write sanity test.
    robot.set_tcp_offset(np.eye(4, dtype=float))
    print("TCP offset API call completed (identity transform).")


def _expand_tests(raw: str) -> list[str]:
    tokens = [t.strip().lower() for t in raw.split(",") if t.strip()]
    if not tokens:
        return ["all"]
    if "all" in tokens:
        return ["state", "fkik", "joint", "linear", "payload", "tcp-offset"]
    return tokens


def run() -> int:
    args = parse_args()

    available: dict[str, Callable[[Fairino, argparse.Namespace], None]] = {
        "state": test_state,
        "joint": test_joint_jog,
        "linear": test_linear_jog,
        "fkik": test_fk_ik_consistency,
        "freedrive": test_freedrive,
        "payload": test_payload,
        "tcp-offset": test_tcp_offset,
    }

    selected = _expand_tests(args.tests)
    unknown = [t for t in selected if t not in available]
    if unknown:
        print(f"Unknown test name(s): {unknown}")
        print(f"Available tests: {sorted(available.keys())} or 'all'")
        return 2

    failures: list[str] = []

    with Fairino(args.ip_address) as robot:
        print(f"Connected to {args.ip_address}")
        for name in selected:
            _print_header(name)
            try:
                available[name](robot, args)
                print(f"PASS: {name}")
            except Exception as exc:
                print(f"FAIL: {name}: {exc}")
                failures.append(name)
                if not args.continue_on_fail:
                    break

    print("\n" + "-" * 72)
    if failures:
        print(f"Completed with failures: {failures}")
        return 1
    print("All selected tests passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
