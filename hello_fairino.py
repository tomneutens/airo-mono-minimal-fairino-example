#!/usr/bin/env python3
"""Hello-world control script for a Fairino arm via airo-robots.

This script is intentionally conservative:
- It always connects and prints the current robot state.
- It only executes motion when --do-motion is explicitly provided.

Examples:
  python hello_fairino.py --ip-address 192.168.58.2
  python hello_fairino.py --ip-address 192.168.58.2 --do-motion
"""

from __future__ import annotations

import argparse
import math
import time
from typing import Any

import numpy as np
from airo_robots.manipulators.hardware.fairino import Fairino


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Fairino hello-world script using airo-robots.")
    parser.add_argument(
        "--ip-address",
        default="192.168.58.2",
        help="IP address of the Fairino controller (default: 192.168.58.2)",
    )
    parser.add_argument(
        "--do-motion",
        action="store_true",
        help="If set, perform a small positive then return motion on joint 6.",
    )
    parser.add_argument(
        "--joint-speed",
        type=float,
        default=0.2,
        help="Joint speed in rad/s for optional motion (default: 0.2)",
    )
    parser.add_argument(
        "--joint-delta-deg",
        type=float,
        default=12.0,
        help="Test motion amplitude in degrees for the selected joint (default: 12.0).",
    )
    parser.add_argument(
        "--joint6-delta-deg",
        type=float,
        default=None,
        help="Deprecated alias for --joint-delta-deg. If provided, it overrides --joint-delta-deg.",
    )
    parser.add_argument(
        "--joint-index",
        type=int,
        choices=[1, 2, 3, 4, 5, 6],
        default=6,
        help="Which joint to jog (1-6, default: 6).",
    )
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=2.0,
        help="Time to hold at target before returning (default: 2.0).",
    )
    parser.add_argument(
        "--skip-return",
        action="store_true",
        help="Do not return to the start pose after the test motion.",
    )
    parser.add_argument(
        "--skip-prepare-motion",
        action="store_true",
        help="Skip auto mode + enable preflight before moving.",
    )
    parser.add_argument(
        "--connect-warmup-seconds",
        type=float,
        default=1.5,
        help="Seconds to wait after connecting before first command (default: 1.5).",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=8,
        help="Retry attempts for flaky SDK/controller calls (default: 8).",
    )
    return parser.parse_args()


def _safe_call(fn: Any, *args: Any) -> Any:
    try:
        return fn(*args)
    except Exception:
        return None


def _print_controller_state(robot: Fairino) -> None:
    sdk = robot.robot

    emergency = _safe_call(sdk.GetRobotEmergencyStopState)
    safety_stop = _safe_call(sdk.GetSafetyStopState)
    error_code = _safe_call(sdk.GetRobotErrorCode)
    realtime = _safe_call(sdk.GetRobotRealTimeState)

    print("Controller diagnostics:")
    print(f"- GetRobotEmergencyStopState: {emergency}")
    print(f"- GetSafetyStopState: {safety_stop}")
    print(f"- GetRobotErrorCode: {error_code}")

    if isinstance(realtime, tuple) and len(realtime) == 2 and realtime[0] == 0:
        state = realtime[1]
        mode = getattr(state, "robot_mode", "?")
        robot_state = getattr(state, "robot_state", "?")
        enabled = getattr(state, "rbt_enable_state", "?")
        collision = getattr(state, "collisionState", "?")
        safety0 = getattr(state, "safety_stop0_state", "?")
        safety1 = getattr(state, "safety_stop1_state", "?")
        main_code = getattr(state, "main_code", "?")
        sub_code = getattr(state, "sub_code", "?")
        print(
            "- realtime: "
            f"robot_mode={mode} (0=auto,1=manual), "
            f"rbt_enable_state={enabled}, "
            f"robot_state={robot_state}, "
            f"collisionState={collision}, "
            f"safety_stop0_state={safety0}, "
            f"safety_stop1_state={safety1}, "
            f"main_code={main_code}, sub_code={sub_code}"
        )
    else:
        print(f"- GetRobotRealTimeState: {realtime}")


def _prepare_for_motion(robot: Fairino) -> None:
    sdk = robot.robot
    mode_result = _safe_call(sdk.Mode, 0)
    enable_result = _safe_call(sdk.RobotEnable, 1)
    print(f"Preflight: Mode(0) -> {mode_result}, RobotEnable(1) -> {enable_result}")


def _read_error_codes(robot: Fairino) -> tuple[int, int] | None:
    result = _safe_call(robot.robot.GetRobotErrorCode)
    if isinstance(result, tuple) and len(result) == 2 and result[0] == 0:
        codes = result[1]
        if isinstance(codes, (list, tuple)) and len(codes) >= 2:
            try:
                return int(codes[0]), int(codes[1])
            except Exception:
                return None
    return None


def _clear_faults_if_any(robot: Fairino, attempts: int) -> None:
    codes = _read_error_codes(robot)
    if codes is None:
        return
    if codes == (0, 0):
        return

    print(f"Controller fault detected (main,sub)={codes}. Calling ResetAllError()...")
    _retry_until_zero_int_result("ResetAllError()", lambda: robot.robot.ResetAllError(), attempts=attempts)
    time.sleep(0.2)
    new_codes = _read_error_codes(robot)
    print(f"Error codes after reset: {new_codes}")


def _force_clear_faults(robot: Fairino, attempts: int) -> None:
    _retry_until_zero_int_result("ResetAllError()", lambda: robot.robot.ResetAllError(), attempts=attempts)
    time.sleep(0.2)


def _retry(label: str, fn: Any, attempts: int, sleep_s: float = 0.25) -> Any:
    last_exc: Exception | None = None
    for i in range(1, attempts + 1):
        try:
            return fn()
        except Exception as exc:  # noqa: BLE001 - intentionally catches transient SDK failures
            last_exc = exc
            if i < attempts:
                time.sleep(sleep_s)
    raise RuntimeError(f"{label} failed after {attempts} attempts: {last_exc}")


def _retry_until_zero_int_result(label: str, fn: Any, attempts: int, sleep_s: float = 0.25) -> int:
    last_result: Any = None
    for i in range(1, attempts + 1):
        try:
            result = fn()
            last_result = result
            if isinstance(result, int) and result == 0:
                return result
        except Exception:
            pass
        if i < attempts:
            time.sleep(sleep_s)
    raise RuntimeError(f"{label} did not return 0 after {attempts} attempts; last result: {last_result}")


def _speed_to_percentage(joint_speed_rad_s: float) -> int:
    # FR3 nominal max joint speed in airo-robots is pi rad/s (180 deg/s).
    return max(1, min(100, math.ceil((100.0 * joint_speed_rad_s) / math.pi)))


def _fallback_movej_with_active_tool(
    robot: Fairino,
    target_joints_rad: np.ndarray,
    joint_speed_rad_s: float,
    timeout_s: float = 10.0,
) -> None:
    sdk = robot.robot

    rt = sdk.GetRobotRealTimeState()
    if not (isinstance(rt, tuple) and len(rt) == 2 and rt[0] == 0):
        raise RuntimeError(f"GetRobotRealTimeState failed: {rt}")

    state = rt[1]
    tool = int(getattr(state, "tool", 0) or 0)
    user = int(getattr(state, "user", 0) or 0)
    vel = _speed_to_percentage(joint_speed_rad_s)

    target_deg = np.degrees(np.asarray(target_joints_rad, dtype=float)).tolist()

    # Build a consistent MoveJ command point from the same joint target.
    # This avoids controller-side "joint command point" mismatches.
    fk_ret = sdk.GetForwardKin(target_deg)
    if isinstance(fk_ret, tuple) and len(fk_ret) >= 7 and int(fk_ret[0]) == 0:
        desc_pos = [float(fk_ret[1]), float(fk_ret[2]), float(fk_ret[3]), float(fk_ret[4]), float(fk_ret[5]), float(fk_ret[6])]
    else:
        desc_pos = [0.0] * 6

    print(f"Fallback MoveJ with active tool/user: tool={tool}, user={user}, vel={vel}%")
    error_code = sdk.MoveJ(
        target_deg,
        tool,
        user,
        desc_pos=desc_pos,
        vel=vel,
        acc=0.0,
        ovl=100.0,
        blendT=-1.0,
    )
    if error_code != 0:
        raise RuntimeError(f"Fallback MoveJ failed with error code {error_code}")

    deadline = time.time() + timeout_s
    while time.time() < deadline:
        motion_done = sdk.GetRobotMotionDone()
        if isinstance(motion_done, tuple) and len(motion_done) == 2 and motion_done[0] == 0 and int(motion_done[1]) == 1:
            return
        time.sleep(0.05)

    raise RuntimeError("Fallback MoveJ timed out waiting for motion completion")


def main() -> None:
    args = parse_args()
    joint_delta_deg = args.joint6_delta_deg if args.joint6_delta_deg is not None else args.joint_delta_deg
    joint_i = args.joint_index - 1

    with Fairino(args.ip_address) as robot:
        if args.connect_warmup_seconds > 0:
            print(f"Waiting {args.connect_warmup_seconds:.1f}s for SDK/controller warm-up...")
            time.sleep(args.connect_warmup_seconds)

        print(f"Connected to Fairino at {args.ip_address}")

        joints = _retry("get_joint_configuration", robot.get_joint_configuration, attempts=args.retries)
        tcp_pose = _retry("get_tcp_pose", robot.get_tcp_pose, attempts=args.retries)

        print("Current joint configuration [rad]:")
        print(joints)
        print("Current TCP position [m]:")
        print(tcp_pose[:3, 3])

        if not args.do_motion:
            print("No motion executed. Re-run with --do-motion to move the arm.")
            return

        _print_controller_state(robot)
        if not args.skip_prepare_motion:
            _retry_until_zero_int_result("Mode(0)", lambda: robot.robot.Mode(0), attempts=args.retries)
            _retry_until_zero_int_result("RobotEnable(1)", lambda: robot.robot.RobotEnable(1), attempts=args.retries)
            _clear_faults_if_any(robot, attempts=args.retries)
            _prepare_for_motion(robot)
            _print_controller_state(robot)

        target = joints.copy()
        target[joint_i] += math.radians(joint_delta_deg)

        start_joint_deg = math.degrees(float(joints[joint_i]))
        print(f"Executing +{joint_delta_deg:.2f} degree motion on joint {args.joint_index}...")
        _force_clear_faults(robot, attempts=args.retries)
        _retry(
            "movej_consistent_command_point(send)",
            lambda: _fallback_movej_with_active_tool(robot, target, args.joint_speed, timeout_s=10.0),
            attempts=args.retries,
        )

        joints_after = _retry("get_joint_configuration(after)", robot.get_joint_configuration, attempts=args.retries)
        after_joint_deg = math.degrees(float(joints_after[joint_i]))
        delta_deg = after_joint_deg - start_joint_deg
        print(
            f"Measured joint{args.joint_index} change: start={start_joint_deg:.3f} deg, "
            f"after={after_joint_deg:.3f} deg, delta={delta_deg:.3f} deg"
        )

        if args.hold_seconds > 0:
            print(f"Holding target pose for {args.hold_seconds:.1f}s...")
            time.sleep(args.hold_seconds)

        if args.skip_return:
            print("Skipping return move (--skip-return set).")
            print("Motion complete.")
            return

        print("Returning to start configuration...")
        _force_clear_faults(robot, attempts=args.retries)
        _retry(
            "movej_consistent_command_point(return)",
            lambda: _fallback_movej_with_active_tool(robot, joints, args.joint_speed, timeout_s=10.0),
            attempts=args.retries,
        )

        print("Motion complete.")


if __name__ == "__main__":
    main()
