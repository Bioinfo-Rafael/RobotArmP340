#!/usr/bin/env python3
"""Manual guarded motion commands for ultraArm P340.

This script removes the first-test delta/speed caps, but it still requires
--execute plus an interactive confirmation before motion, and it enforces the
installed pymycobot robot-limit table. For non-go-zero commands, the first
motion after confirmation is always go_zero().
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import signal
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import serial
from serial.tools import list_ports


DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
API_CALL_TIMEOUT = 30.0
PROJECT_DIR = Path(__file__).resolve().parents[1]
LOG_DIR = PROJECT_DIR / "logs"
CALIBRATION_GATE_MESSAGE = (
    "Manual absolute motion is blocked until physical/logical angle calibration is verified. "
    "get_angles_info() has been observed to report target angles even when the physical arm may not match. "
    "Run go-zero or other calibration checks first; only then add --calibration-confirmed."
)


class RobotApiTimeout(TimeoutError):
    pass


def make_log_path(prefix: str) -> Path:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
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
    method = getattr(robot, "set_jog_stop", None)
    if callable(method):
        try:
            reporter.emit("Attempting set_jog_stop().")
            call_with_timeout(method, 5.0)
        except Exception as exc:  # noqa: BLE001
            reporter.emit("set_jog_stop() failed.", error=repr(exc))


def validate_speed(speed: int) -> None:
    if not 1 <= speed <= 200:
        raise ValueError("--speed must be in installed API range 1..200.")


def validate_joint_angle(joint: int, angle: float, limits: dict[str, Any]) -> None:
    if joint not in limits["joint_id"]:
        raise ValueError(f"--joint must be one of {limits['joint_id']}.")
    idx = limits["joint_id"].index(joint)
    low = float(limits["angles_min"][idx])
    high = float(limits["angles_max"][idx])
    if not low <= angle <= high:
        raise ValueError(f"Joint {joint} angle must be in {low}..{high}, got {angle}.")


def validate_angles(angles: list[float], limits: dict[str, Any]) -> None:
    if len(angles) not in (3, 4):
        raise ValueError("--angles must contain 3 or 4 values.")
    for idx, angle in enumerate(angles):
        joint = limits["joint_id"][idx]
        low = float(limits["angles_min"][idx])
        high = float(limits["angles_max"][idx])
        if not low <= angle <= high:
            raise ValueError(f"Joint {joint} angle must be in {low}..{high}, got {angle}.")


def validate_coord(axis: str, value: float, limits: dict[str, Any]) -> None:
    if axis not in limits["coord_id"]:
        raise ValueError(f"--axis must be one of {limits['coord_id']}.")
    idx = limits["coord_id"].index(axis)
    low = float(limits["coords_min"][idx])
    high = float(limits["coords_max"][idx])
    if not low <= value <= high:
        raise ValueError(f"Coordinate {axis} must be in {low}..{high}, got {value}.")


def validate_coords(coords: list[float], limits: dict[str, Any]) -> None:
    if len(coords) not in (3, 4):
        raise ValueError("--coords must contain 3 or 4 values.")
    for idx, value in enumerate(coords):
        axis = limits["coord_id"][idx]
        low = float(limits["coords_min"][idx])
        high = float(limits["coords_max"][idx])
        if not low <= value <= high:
            raise ValueError(f"Coordinate {axis} must be in {low}..{high}, got {value}.")


def read_state(reporter: Reporter, robot: Any, label: str) -> dict[str, Any]:
    state: dict[str, Any] = {}
    for method_name in ("get_switch_state", "get_angles_info", "get_coords_info", "is_moving_end"):
        method = getattr(robot, method_name, None)
        if callable(method):
            try:
                state[method_name] = call_with_timeout(method, 5.0)
            except Exception as exc:  # noqa: BLE001
                state[method_name] = f"failed: {exc!r}"
    switch = state.get("get_switch_state", "-")
    if isinstance(switch, str):
        switch = switch.strip()
    reporter.emit(
        f"{label} switch={switch}, "
        f"angles={state.get('get_angles_info', '-')}, "
        f"coords={state.get('get_coords_info', '-')}, "
        f"moving_end={state.get('is_moving_end', '-')}",
        state=state,
    )
    return state


def format_plan(args: argparse.Namespace) -> str:
    if args.command == "go-zero":
        return "go_zero()"
    if args.command == "angle":
        return f"set_angle(joint={args.joint}, angle={args.angle}, speed={args.speed})"
    if args.command == "angles":
        return f"set_angles(angles={args.angles}, speed={args.speed})"
    if args.command == "coord":
        return f"set_coord(axis={args.axis}, value={args.value}, speed={args.speed})"
    if args.command == "coords":
        return f"set_coords(coords={args.coords}, speed={args.speed})"
    raise ValueError(f"Unsupported command: {args.command}")


def safety_confirmation(plan: str) -> bool:
    print()
    print("Manual motion safety confirmation required:")
    print("  - The command may move more than the first 5 degree test.")
    print("  - No people or objects are around the arm.")
    print("  - Cables will not snag through the full path.")
    print("  - The end effector will not collide with anything.")
    print("  - Emergency stop or power-off is immediately possible.")
    print()
    if plan != "go_zero()":
        print("Mandatory first motion: power_on() then go_zero().")
    print(f"Planned command: {plan}")
    print()
    answer = input("Type MOVE to execute this manual motion command: ")
    return answer == "MOVE"


def validate_args(args: argparse.Namespace, limits: dict[str, Any]) -> None:
    if args.command == "go-zero":
        return
    if args.execute and not args.calibration_confirmed:
        raise ValueError(CALIBRATION_GATE_MESSAGE)
    validate_speed(args.speed)
    if args.command == "angle":
        validate_joint_angle(args.joint, args.angle, limits)
    elif args.command == "angles":
        validate_angles(args.angles, limits)
    elif args.command == "coord":
        validate_coord(args.axis, args.value, limits)
    elif args.command == "coords":
        validate_coords(args.coords, limits)


def home_robot_first(reporter: Reporter, robot: Any) -> None:
    power_on = getattr(robot, "power_on", None)
    go_zero = getattr(robot, "go_zero", None)
    if not callable(power_on):
        raise RuntimeError("Installed API has no power_on method required before go_zero.")
    if not callable(go_zero):
        raise RuntimeError("Installed API has no go_zero method.")

    reporter.emit("Calling power_on() before mandatory go_zero().")
    call_with_timeout(power_on, 5.0)
    time.sleep(1.0)
    reporter.emit("Calling mandatory go_zero() before manual motion.")
    call_with_timeout(go_zero, API_CALL_TIMEOUT)
    time.sleep(2.0)


def execute_command(reporter: Reporter, robot: Any, args: argparse.Namespace) -> None:
    if args.command == "go-zero":
        reporter.emit("Calling power_on() before go_zero().")
        call_with_timeout(robot.power_on, 5.0)
        time.sleep(1.0)
        reporter.emit("Calling go_zero().")
        call_with_timeout(robot.go_zero, API_CALL_TIMEOUT)
        return

    home_robot_first(reporter, robot)
    if args.power_on:
        reporter.emit("--power-on was provided; power_on() was already called before go_zero().")

    if args.command == "angle":
        reporter.emit("Calling set_angle().", joint=args.joint, angle=args.angle, speed=args.speed)
        call_with_timeout(lambda: robot.set_angle(args.joint, args.angle, args.speed), API_CALL_TIMEOUT)
    elif args.command == "angles":
        reporter.emit("Calling set_angles().", angles=args.angles, speed=args.speed)
        call_with_timeout(lambda: robot.set_angles(args.angles, args.speed), API_CALL_TIMEOUT)
    elif args.command == "coord":
        reporter.emit("Calling set_coord().", axis=args.axis, value=args.value, speed=args.speed)
        call_with_timeout(lambda: robot.set_coord(args.axis, args.value, args.speed), API_CALL_TIMEOUT)
    elif args.command == "coords":
        reporter.emit("Calling set_coords().", coords=args.coords, speed=args.speed)
        call_with_timeout(lambda: robot.set_coords(args.coords, args.speed), API_CALL_TIMEOUT)
    else:
        raise ValueError(f"Unsupported command: {args.command}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Manual guarded motion commands for ultraArm P340.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--power-on",
        action="store_true",
        help="Compatibility option; power_on() is now always called before mandatory go_zero().",
    )
    parser.add_argument(
        "--calibration-confirmed",
        action="store_true",
        help="Required for non-go-zero execution after verifying reported angles match the physical pose.",
    )

    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("go-zero", help="Run guarded go_zero().")

    angle = subparsers.add_parser("angle", help="Move one joint to an absolute angle.")
    angle.add_argument("--joint", type=int, required=True)
    angle.add_argument("--angle", type=float, required=True)
    angle.add_argument("--speed", type=int, required=True)

    angles = subparsers.add_parser("angles", help="Move 3 or 4 joints to absolute angles.")
    angles.add_argument("--angles", type=float, nargs="+", required=True)
    angles.add_argument("--speed", type=int, required=True)

    coord = subparsers.add_parser("coord", help="Move one coordinate axis to an absolute value.")
    coord.add_argument("--axis", choices=["X", "Y", "Z", "E"], required=True)
    coord.add_argument("--value", type=float, required=True)
    coord.add_argument("--speed", type=int, required=True)

    coords = subparsers.add_parser("coords", help="Move to absolute coordinates.")
    coords.add_argument("--coords", type=float, nargs="+", required=True)
    coords.add_argument("--speed", type=int, required=True)

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    log_path = make_log_path("manual_motion")
    reporter = Reporter(log_path)
    reporter.emit("Manual motion script started.", log_file=str(log_path))

    if not port_exists(args.port):
        reporter.emit("Serial port does not exist or is not reported by pyserial.", port=args.port)
        return 2

    robot_class, limits = import_robot_bits()
    try:
        validate_args(args, limits)
    except Exception as exc:  # noqa: BLE001
        reporter.emit("Manual motion command is invalid.", error=repr(exc), limits=limits)
        return 2

    plan = format_plan(args)
    reporter.emit("Manual motion plan prepared.", plan=plan, limits=limits)

    if not args.execute:
        reporter.emit("Dry-run mode: --execute was not provided. No robot connection or motion is performed.")
        return 0

    robot = None
    try:
        robot = robot_class(args.port, args.baudrate, timeout=args.timeout)
        reporter.emit("Robot API object created.")
        read_state(reporter, robot, "State before manual motion.")

        if not safety_confirmation(plan):
            reporter.emit("User did not type MOVE. Motion command was not called.")
            return 1

        execute_command(reporter, robot, args)
        time.sleep(2.0)
        read_state(reporter, robot, "State after manual motion.")
        reporter.emit("Manual motion script completed.")
        return 0
    except KeyboardInterrupt:
        reporter.emit("Interrupted by user. Attempting stop if possible.")
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 130
    except RobotApiTimeout as exc:
        reporter.emit("Timed out during manual motion. Attempting stop if possible.", error=str(exc))
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 5
    except serial.SerialException as exc:
        reporter.emit("Serial error.", error=repr(exc))
        return 3
    except Exception as exc:  # noqa: BLE001
        reporter.emit("Manual motion failed.", error=repr(exc))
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
