#!/usr/bin/env python3
"""Guarded simultaneous J1-J3 motion over known practical ranges.

This script uses set_angles() so J1, J2, and J3 move together between a small
set of known-range poses. It does not search for new limits.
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

from serial.tools import list_ports


DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
DEFAULT_SPEED = 50
DEFAULT_MOVE_TIMEOUT_SECONDS = 90.0
GO_ZERO_TIMEOUT_SECONDS = 45.0
POLL_INTERVAL_SECONDS = 0.2
ANGLE_TOLERANCE_DEG = 2.0
STABLE_HITS_REQUIRED = 2
PROJECT_DIR = Path(__file__).resolve().parents[1]
LOG_DIR = PROJECT_DIR / "logs"

NEUTRAL = [0.0, 20.0, 20.0]
KNOWN_MIN = [-140.0, 0.0, 15.0]
KNOWN_MAX = [160.0, 65.1, 60.0]
DEFAULT_POSES = [
    NEUTRAL,
    KNOWN_MIN,
    KNOWN_MAX,
    KNOWN_MIN,
    NEUTRAL,
]


class ComboAbort(RuntimeError):
    pass


class RobotApiTimeout(TimeoutError):
    pass


class JsonlLogger:
    def __init__(self, path: Path):
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def write(self, event: str, **fields: Any) -> None:
        record = {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "event": event,
            **fields,
        }
        with self.path.open("a", encoding="utf-8") as handle:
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


def make_log_path() -> Path:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return LOG_DIR / f"known_range_combo_motion_{stamp}.jsonl"


def port_exists(port: str) -> bool:
    devices = {port_info.device for port_info in list_ports.comports()}
    if port in devices:
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def import_robot_bits():
    from pymycobot.robot_info import RobotLimit
    from pymycobot.ultraArmP340 import ultraArmP340

    limits = RobotLimit.robot_limit["ultraArmP340"]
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


def best_effort_stop(logger: JsonlLogger | None, robot: Any) -> None:
    method = getattr(robot, "set_jog_stop", None)
    if callable(method):
        print("Best-effort set_jog_stop() will be attempted. Turn off robot power if it is still moving or pushing.")
        if logger:
            logger.write("best_effort_stop_attempt")
        try:
            method()
        except Exception as exc:  # noqa: BLE001
            if logger:
                logger.write("best_effort_stop_failed", exception=repr(exc))


def validate_speed(speed: int) -> None:
    if not 1 <= speed <= 50:
        raise ValueError("--speed must be in 1..50.")


def validate_pose(pose: list[float], limits: dict[str, Any]) -> None:
    if len(pose) != 3:
        raise ValueError("Each pose must contain exactly J1 J2 J3.")
    for idx, value in enumerate(pose):
        low = float(limits["angles_min"][idx])
        high = float(limits["angles_max"][idx])
        if not low <= float(value) <= high:
            raise ValueError(f"J{idx + 1} pose value {value} outside installed limit {low}..{high}.")


def build_poses(args: argparse.Namespace, limits: dict[str, Any]) -> list[list[float]]:
    poses = [list(pose) for pose in DEFAULT_POSES]
    for pose in poses:
        validate_pose(pose, limits)
    return poses * args.cycles


def read_angles(robot: Any, expected_len: int | None = None) -> list[float]:
    angles = call_with_timeout(robot.get_angles_info, 5.0)
    if not isinstance(angles, list) or len(angles) < 3:
        raise ComboAbort(f"Invalid angles: {angles!r}")
    if expected_len is not None and len(angles) != expected_len:
        raise ComboAbort(f"get_angles_info() length changed from {expected_len} to {len(angles)}.")
    return [float(value) for value in angles]


def wait_for_pose(robot: Any, target: list[float], expected_len: int, timeout: float) -> list[float]:
    start = time.monotonic()
    stable_hits = 0
    while True:
        if time.monotonic() - start > timeout:
            raise ComboAbort(f"Timed out waiting for pose {target}.")
        angles = read_angles(robot, expected_len)
        if all(abs(angles[idx] - target[idx]) <= ANGLE_TOLERANCE_DEG for idx in range(3)):
            stable_hits += 1
            if stable_hits >= STABLE_HITS_REQUIRED:
                return angles
        else:
            stable_hits = 0
        time.sleep(POLL_INTERVAL_SECONDS)


def home_robot(logger: JsonlLogger, robot: Any, expected_len: int) -> list[float]:
    logger.write("mandatory_home_start", timeout_seconds=GO_ZERO_TIMEOUT_SECONDS)
    call_with_timeout(robot.power_on, 5.0)
    time.sleep(1.0)
    call_with_timeout(robot.go_zero, GO_ZERO_TIMEOUT_SECONDS)
    time.sleep(2.0)
    angles = read_angles(robot, expected_len)
    logger.write("mandatory_home_done", angles=angles)
    return angles


def move_pose(logger: JsonlLogger, robot: Any, pose: list[float], speed: int, expected_len: int, timeout: float, index: int) -> list[float]:
    logger.write("pose_send", index=index, pose=pose, speed=speed)
    call_with_timeout(lambda: robot.set_angles(pose, speed), timeout)
    angles = wait_for_pose(robot, pose, expected_len, timeout)
    logger.write("pose_reached", index=index, pose=pose, angles=angles)
    return angles


def confirm_execution(args: argparse.Namespace, poses: list[list[float]]) -> bool:
    print("This moves J1-J3 simultaneously using set_angles().")
    print("It will run power_on() and go_zero() before the first combined pose.")
    print("Do not leave the robot unattended.")
    print("Keep the robot power switch within reach.")
    print(f"Cycles: {args.cycles}")
    print("Pose sequence:")
    for idx, pose in enumerate(poses, start=1):
        print(f"  {idx}: {pose}")
    answer = input("Type START: ")
    return answer == "START"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Guarded simultaneous known-range J1-J3 motion for ultraArm P340.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--cycles", type=int, default=1)
    parser.add_argument("--speed", type=int, default=DEFAULT_SPEED)
    parser.add_argument("--move-timeout", type=float, default=DEFAULT_MOVE_TIMEOUT_SECONDS)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--calibration-confirmed", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        robot_class, limits = import_robot_bits()
        validate_speed(args.speed)
        if args.cycles < 1:
            raise ValueError("--cycles must be >= 1.")
        if args.move_timeout <= 0:
            raise ValueError("--move-timeout must be > 0.")
        poses = build_poses(args, limits)
    except Exception as exc:  # noqa: BLE001
        parser.error(str(exc))

    if not args.execute:
        print("DRY-RUN: no robot connection is opened and no motion commands are sent.")
        print("Known practical ranges: J1 -140..160, J2 0..65.1, J3 15..60")
        print("Pose sequence:")
        for idx, pose in enumerate(poses, start=1):
            print(f"  {idx}: {pose}")
        return 0

    if not args.calibration_confirmed:
        parser.error("--execute requires --calibration-confirmed.")
    if not port_exists(args.port):
        print(f"Serial port does not exist or is not reported by pyserial: {args.port}")
        return 2
    if not confirm_execution(args, poses):
        print("Confirmation failed. No motion commands were sent.")
        return 1

    log_path = make_log_path()
    logger = JsonlLogger(log_path)
    logger.write("start", args=vars(args), poses=poses)
    robot = None
    try:
        robot = robot_class(args.port, args.baudrate, timeout=args.timeout)
        expected_len = len(read_angles(robot))
        home_robot(logger, robot, expected_len)
        for idx, pose in enumerate(poses, start=1):
            print(f"Moving combined pose {idx}/{len(poses)}: {pose}")
            move_pose(logger, robot, pose, args.speed, expected_len, args.move_timeout, idx)
            time.sleep(1.0)
        logger.write("finished", total_poses=len(poses), log_path=str(log_path))
        print(f"Combined known-range motion completed. log={log_path}")
        return 0
    except KeyboardInterrupt:
        print()
        print("Interrupted. DO NOT RELY ON SOFTWARE STOP. Turn off robot power if it is still moving.")
        logger.write("keyboard_interrupt")
        if robot is not None:
            best_effort_stop(logger, robot)
        return 130
    except Exception as exc:  # noqa: BLE001
        print()
        print("COMBINED MOTION ABORTED.")
        print("ROBOT STATE MAY BE UNCERTAIN. Turn off robot power if it is still moving or pushing.")
        logger.write("exception", exception=repr(exc))
        if robot is not None:
            best_effort_stop(logger, robot)
        return 1
    finally:
        if robot is not None:
            close_robot(robot)


if __name__ == "__main__":
    raise SystemExit(main())
