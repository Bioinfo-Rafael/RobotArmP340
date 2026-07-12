#!/usr/bin/env python3
"""Guarded small-range motion test for ultraArm P340.

This script never moves the robot unless --execute is provided and the user
types YES after the safety checklist. After confirmation, the first motion is
always go_zero(); the small joint test runs only after homing completes.
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import signal
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import serial
from serial.tools import list_ports


DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
API_CALL_TIMEOUT = 5.0
GO_ZERO_TIMEOUT = 30.0
DEFAULT_DELTA_DEG = 5.0
MAX_DELTA_DEG = 5.0
DEFAULT_SPEED = 10
MAX_FIRST_TEST_SPEED = 20
DEFAULT_HOLD_SECONDS = 3.0
PROJECT_DIR = Path(__file__).resolve().parents[1]
LOG_DIR = PROJECT_DIR / "logs"


class RobotApiTimeout(TimeoutError):
    pass


def make_log_path(prefix: str) -> Path:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return LOG_DIR / f"{prefix}_{stamp}.log"


class Reporter:
    def __init__(self, log_path: Path) -> None:
        self.log_path = log_path

    def emit(self, message: str, **fields: Any) -> None:
        print(message)
        record = {
            "time": datetime.now().isoformat(timespec="seconds"),
            "message": message,
            **fields,
        }
        with self.log_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")


class AlarmTimeout:
    def __init__(self, seconds: float):
        self.seconds = seconds
        self.enabled = False
        self.old_handler = None

    def __enter__(self):
        if hasattr(signal, "SIGALRM") and threading.current_thread() is threading.main_thread():
            self.enabled = True
            self.old_handler = signal.getsignal(signal.SIGALRM)

            def handler(signum, frame):  # noqa: ARG001
                raise RobotApiTimeout(f"Robot API call timed out after {self.seconds:.1f}s")

            signal.signal(signal.SIGALRM, handler)
            signal.setitimer(signal.ITIMER_REAL, self.seconds)
        return self

    def __exit__(self, exc_type, exc, traceback):  # noqa: ANN001
        if self.enabled:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.signal(signal.SIGALRM, self.old_handler)
        return False


def call_with_timeout(func: Callable[[], Any], seconds: float) -> Any:
    if hasattr(signal, "SIGALRM") and threading.current_thread() is threading.main_thread():
        with AlarmTimeout(seconds):
            return func()

    result_queue: queue.Queue[tuple[str, Any]] = queue.Queue(maxsize=1)

    def runner() -> None:
        try:
            result_queue.put(("ok", func()))
        except BaseException as exc:  # noqa: BLE001
            result_queue.put(("err", exc))

    thread = threading.Thread(target=runner, daemon=True)
    thread.start()
    thread.join(seconds)
    if thread.is_alive():
        raise RobotApiTimeout(f"Robot API call timed out after {seconds:.1f}s")
    status, value = result_queue.get()
    if status == "err":
        raise value
    return value


def port_exists(port: str) -> bool:
    devices = {port_info.device for port_info in list_ports.comports()}
    if port in devices:
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def import_robot_bits():
    try:
        from pymycobot.robot_info import RobotLimit
        from pymycobot.ultraArmP340 import ultraArmP340
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError("Could not import installed pymycobot ultraArmP340 API.") from exc

    limits = RobotLimit.robot_limit.get("ultraArmP340")
    if not limits:
        raise RuntimeError("Installed pymycobot has no ultraArmP340 limit table.")
    return ultraArmP340, limits


def close_robot(robot: Any) -> None:
    serial_port = getattr(robot, "_serial_port", None)
    if serial_port is not None:
        try:
            if getattr(serial_port, "is_open", False):
                serial_port.close()
                return
        except Exception:
            pass
    close = getattr(robot, "close", None)
    if callable(close):
        try:
            close()
        except Exception:
            pass


def stop_if_possible(reporter: Reporter, robot: Any) -> None:
    for method_name in ("set_jog_stop", "stop", "pause"):
        method = getattr(robot, method_name, None)
        if callable(method):
            try:
                reporter.emit(f"Attempting stop command: {method_name}")
                call_with_timeout(method, API_CALL_TIMEOUT)
                reporter.emit(f"Stop command completed: {method_name}")
            except Exception as exc:  # noqa: BLE001
                reporter.emit(f"Stop command failed: {method_name}", error=repr(exc))
            return
    reporter.emit("No explicit stop command was found in installed API.")


def validate_motion_args(delta: float, speed: int, joint: int, limits: dict[str, Any]) -> None:
    if delta <= 0 or delta > MAX_DELTA_DEG:
        raise ValueError(f"--delta must be > 0 and <= {MAX_DELTA_DEG} degrees.")
    if speed < 1 or speed > MAX_FIRST_TEST_SPEED:
        raise ValueError(f"--speed must be in 1..{MAX_FIRST_TEST_SPEED} for the first test.")
    if joint not in limits["joint_id"]:
        raise ValueError(f"--joint must be one of {limits['joint_id']}.")


def choose_target(current: float, joint: int, delta: float, limits: dict[str, Any]) -> float:
    idx = limits["joint_id"].index(joint)
    low = float(limits["angles_min"][idx])
    high = float(limits["angles_max"][idx])
    plus = current + delta
    minus = current - delta
    if low <= plus <= high:
        return round(plus, 2)
    if low <= minus <= high:
        return round(minus, 2)
    raise ValueError(
        f"Cannot move joint {joint} by {delta} degrees within limits {low}..{high} from {current}."
    )


def print_safety_checklist(joint: int, delta: float, speed: int) -> bool:
    print()
    print("Safety confirmation required before any motion:")
    print("  - No people or objects are around the arm.")
    print("  - Cables will not snag.")
    print("  - The end effector will not collide with anything.")
    print("  - Emergency stop or power-off is immediately possible.")
    print()
    print("Planned first motion: power_on() then go_zero().")
    print(f"After go_zero(): move joint {joint} by up to {delta} deg at speed {speed}, then return.")
    print()
    answer = input("Type YES to execute this small low-speed motion test: ")
    return answer == "YES"


def read_angles(reporter: Reporter, robot: Any) -> list[float]:
    method = getattr(robot, "get_angles_info", None)
    if not callable(method):
        raise RuntimeError("Installed API has no get_angles_info method.")
    angles = call_with_timeout(method, API_CALL_TIMEOUT)
    reporter.emit("Current joint angles read.", angles=angles)
    if not isinstance(angles, list) or not angles:
        raise RuntimeError(f"Could not read current joint angles: {angles!r}")
    return [float(value) for value in angles]


def log_state(reporter: Reporter, robot: Any, label: str) -> dict[str, Any]:
    state: dict[str, Any] = {}
    for method_name in ("get_angles_info", "get_coords_info", "is_moving_end"):
        method = getattr(robot, method_name, None)
        if callable(method):
            try:
                state[method_name] = call_with_timeout(method, API_CALL_TIMEOUT)
            except Exception as exc:  # noqa: BLE001
                state[method_name] = f"failed: {exc!r}"
    angles = state.get("get_angles_info", "-")
    coords = state.get("get_coords_info", "-")
    moving_end = state.get("is_moving_end", "-")
    reporter.emit(
        f"{label} angles={angles}, coords={coords}, moving_end={moving_end}",
        state=state,
    )
    return state


def home_robot_first(reporter: Reporter, robot: Any) -> None:
    power_on = getattr(robot, "power_on", None)
    go_zero = getattr(robot, "go_zero", None)
    if not callable(power_on):
        raise RuntimeError("Installed API has no power_on method required before go_zero.")
    if not callable(go_zero):
        raise RuntimeError("Installed API has no go_zero method.")

    reporter.emit("Calling power_on() before mandatory go_zero().")
    call_with_timeout(power_on, API_CALL_TIMEOUT)
    time.sleep(1.0)
    reporter.emit("Calling mandatory go_zero() before small motion test.")
    call_with_timeout(go_zero, GO_ZERO_TIMEOUT)
    time.sleep(2.0)
    log_state(reporter, robot, "State after mandatory go_zero().")


def warn_if_virtual_only(reporter: Reporter, state: dict[str, Any], joint: int, expected: float) -> None:
    angles = state.get("get_angles_info")
    if not isinstance(angles, list) or joint - 1 >= len(angles):
        reporter.emit("Could not verify reported angle after command.", joint=joint, expected=expected)
        return

    actual = float(angles[joint - 1])
    if abs(actual - expected) <= 0.5:
        reporter.emit(
            "Controller reported the requested joint angle. If the arm did not physically move, check motor power, servo lock, and homing requirements.",
            joint=joint,
            expected=expected,
            reported=actual,
        )
    else:
        reporter.emit(
            "Controller did not report the requested joint angle.",
            joint=joint,
            expected=expected,
            reported=actual,
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Guarded first motion test for ultraArm P340."
    )
    parser.add_argument("--port", required=True, help="Serial port. Required for safety.")
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--joint", type=int, default=1)
    parser.add_argument("--delta", type=float, default=DEFAULT_DELTA_DEG)
    parser.add_argument("--speed", type=int, default=DEFAULT_SPEED)
    parser.add_argument("--hold-seconds", type=float, default=DEFAULT_HOLD_SECONDS)
    parser.add_argument(
        "--power-on",
        action="store_true",
        help="Compatibility option; power_on() is now always called before mandatory go_zero().",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually move the robot after the YES safety confirmation.",
    )
    args = parser.parse_args()

    log_path = make_log_path("safe_motion_test")
    reporter = Reporter(log_path)
    reporter.emit("Safe motion test script started.", log_file=str(log_path))

    try:
        robot_class, limits = import_robot_bits()
        validate_motion_args(args.delta, args.speed, args.joint, limits)
    except Exception as exc:  # noqa: BLE001
        reporter.emit("Motion test configuration is invalid.", error=repr(exc))
        return 2

    reporter.emit("Installed ultraArmP340 limits loaded.", limits=limits)
    reporter.emit(
        "After YES, this script calls go_zero() before the small joint move.",
        joint=args.joint,
        delta=args.delta,
        speed=args.speed,
        power_on=args.power_on,
    )

    if not port_exists(args.port):
        reporter.emit("Serial port does not exist or is not reported by pyserial.", port=args.port)
        return 2

    if not args.execute:
        reporter.emit("Dry-run mode: --execute was not provided, so no robot connection or motion is performed.")
        reporter.emit(
            "Dry-run plan: with --execute, the script will ask for YES, call power_on(), call go_zero(), read current angles, move one joint, wait, and return."
        )
        return 0

    robot = None
    try:
        robot = robot_class(args.port, args.baudrate, timeout=args.timeout)
        reporter.emit("Robot API object created.")

        if not print_safety_checklist(args.joint, args.delta, args.speed):
            reporter.emit("User did not type YES. No motion commands were sent.")
            return 1

        log_state(reporter, robot, "State before mandatory go_zero().")
        home_robot_first(reporter, robot)
        if args.power_on:
            reporter.emit("--power-on was provided; power_on() was already called before go_zero().")

        angles = read_angles(reporter, robot)
        joint_index = limits["joint_id"].index(args.joint)
        if joint_index >= len(angles):
            raise RuntimeError(
                f"Current angle list has no value for joint {args.joint}: {angles!r}"
            )
        original = round(float(angles[joint_index]), 2)
        target = choose_target(original, args.joint, args.delta, limits)

        reporter.emit("Sending first small-angle motion command.", joint=args.joint, target=target, speed=args.speed)
        call_with_timeout(lambda: robot.set_angle(args.joint, target, args.speed), API_CALL_TIMEOUT)
        time.sleep(args.hold_seconds)
        first_state = log_state(reporter, robot, "State after first small-angle motion.")
        warn_if_virtual_only(reporter, first_state, args.joint, target)

        reporter.emit("Returning to original angle.", joint=args.joint, target=original, speed=args.speed)
        call_with_timeout(lambda: robot.set_angle(args.joint, original, args.speed), API_CALL_TIMEOUT)
        time.sleep(args.hold_seconds)
        return_state = log_state(reporter, robot, "State after return motion.")
        warn_if_virtual_only(reporter, return_state, args.joint, original)

        reporter.emit("Safe motion test completed.")
        return 0
    except KeyboardInterrupt:
        reporter.emit("Interrupted by user. Attempting safe stop if API supports it.")
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 130
    except RobotApiTimeout as exc:
        reporter.emit("Timed out during robot API call. Attempting stop if possible.", error=str(exc))
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 5
    except serial.SerialException as exc:
        reporter.emit("Serial error.", error=repr(exc))
        return 3
    except Exception as exc:  # noqa: BLE001
        reporter.emit("Safe motion test failed.", error=repr(exc))
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 1
    finally:
        if robot is not None:
            close_robot(robot)
            time.sleep(0.1)
            reporter.emit("Serial connection closed.")


if __name__ == "__main__":
    raise SystemExit(main())
