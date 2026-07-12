#!/usr/bin/env python3
"""Operator-confirmed single-joint range probe for ultraArm P340.

This script is for finding practical ranges, not forcing mechanical limits.
It homes once after START, then tests one target at a time. After each target,
the operator must type OK, BAD, or STOP based on physical observation.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import signal
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from decimal import Decimal
from pathlib import Path
from typing import Any, Callable

from serial.tools import list_ports


DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
DEFAULT_SPEED = 50
DEFAULT_MOVE_TIMEOUT_SECONDS = 90.0
DEFAULT_DWELL_SECONDS = 0.5
GO_ZERO_TIMEOUT_SECONDS = 45.0
POLL_INTERVAL_SECONDS = 0.2
ANGLE_TOLERANCE_DEG = 2.0
STABLE_HITS_REQUIRED = 2
PROJECT_DIR = Path(__file__).resolve().parents[1]
LOG_DIR = PROJECT_DIR / "logs"
ROBOT_NAME = "ultraArmP340"
NEUTRAL_ANGLES = [0.0, 20.0, 20.0]


class ProbeAbort(RuntimeError):
    pass


class RobotApiTimeout(TimeoutError):
    pass


@dataclass(frozen=True)
class ProbeResult:
    target: float
    status: str
    reported_angles: list[float] | None = None
    note: str | None = None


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
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return LOG_DIR / f"joint_range_probe_{stamp}.jsonl"


def port_exists(port: str) -> bool:
    devices = {port_info.device for port_info in list_ports.comports()}
    if port in devices:
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def import_robot_bits():
    from pymycobot import __version__ as pymycobot_version
    from pymycobot.robot_info import RobotLimit
    from pymycobot.ultraArmP340 import ultraArmP340

    limits = RobotLimit.robot_limit[ROBOT_NAME]
    return ultraArmP340, limits, pymycobot_version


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


def decimal_range(start: str, stop: str, step: str) -> list[float]:
    current = Decimal(start)
    end = Decimal(stop)
    increment = Decimal(step)
    if increment == 0:
        raise ValueError("--step must not be 0.")
    if current < end and increment < 0:
        raise ValueError("--step must be positive when --start < --stop.")
    if current > end and increment > 0:
        raise ValueError("--step must be negative when --start > --stop.")

    values: list[float] = []
    if increment > 0:
        while current <= end:
            values.append(float(current))
            current += increment
    else:
        while current >= end:
            values.append(float(current))
            current += increment
    return values


def build_targets(args: argparse.Namespace) -> list[float]:
    if args.targets and any(value is not None for value in (args.start, args.stop, args.step)):
        raise ValueError("Use either --targets or --start/--stop/--step, not both.")
    if args.targets:
        return [round(float(value), 3) for value in args.targets]
    if args.start is None or args.stop is None or args.step is None:
        raise ValueError("Provide --targets or all of --start, --stop, and --step.")
    return [round(value, 3) for value in decimal_range(args.start, args.stop, args.step)]


def validate_targets(joint: int, targets: list[float], limits: dict[str, Any]) -> None:
    if joint not in (1, 2, 3):
        raise ValueError("--joint must be 1, 2, or 3 for body range probing.")
    idx = limits["joint_id"].index(joint)
    low = float(limits["angles_min"][idx])
    high = float(limits["angles_max"][idx])
    for target in targets:
        if not math.isfinite(target):
            raise ValueError(f"Non-finite target: {target!r}")
        if not low <= target <= high:
            raise ValueError(f"Joint {joint} target {target} outside installed limit {low}..{high}.")


def read_angles(robot: Any, expected_len: int | None = None) -> list[float]:
    angles = call_with_timeout(robot.get_angles_info, 5.0)
    if not isinstance(angles, list) or not angles:
        raise ProbeAbort(f"Invalid angles: {angles!r}")
    if expected_len is not None and len(angles) != expected_len:
        raise ProbeAbort(f"get_angles_info() length changed from {expected_len} to {len(angles)}.")
    if not all(isinstance(value, (int, float)) and math.isfinite(float(value)) for value in angles):
        raise ProbeAbort(f"Angles contain non-finite values: {angles!r}")
    return [float(value) for value in angles]


def wait_for_joint(robot: Any, joint: int, target: float, expected_len: int, timeout: float) -> list[float]:
    start = time.monotonic()
    stable_hits = 0
    while True:
        elapsed = time.monotonic() - start
        if elapsed > timeout:
            raise ProbeAbort(f"Timed out waiting for joint {joint} to reach {target}.")
        angles = read_angles(robot, expected_len)
        actual = angles[joint - 1]
        if abs(actual - target) <= ANGLE_TOLERANCE_DEG:
            stable_hits += 1
            if stable_hits >= STABLE_HITS_REQUIRED:
                return angles
        else:
            stable_hits = 0
        time.sleep(POLL_INTERVAL_SECONDS)


def move_joint(logger: JsonlLogger, robot: Any, joint: int, target: float, speed: int, expected_len: int, timeout: float) -> list[float]:
    logger.write("command_send", joint=joint, target=target, speed=speed)
    call_with_timeout(lambda: robot.set_angle(joint, target, speed), timeout)
    angles = wait_for_joint(robot, joint, target, expected_len, timeout)
    logger.write("target_reached", joint=joint, target=target, angles=angles)
    return angles


def move_neutral(logger: JsonlLogger, robot: Any, speed: int, expected_len: int, timeout: float) -> list[float]:
    logger.write("neutral_send", angles=NEUTRAL_ANGLES, speed=speed)
    call_with_timeout(lambda: robot.set_angles(NEUTRAL_ANGLES, speed), timeout)
    start = time.monotonic()
    stable_hits = 0
    while True:
        if time.monotonic() - start > timeout:
            raise ProbeAbort("Timed out waiting for neutral pose.")
        angles = read_angles(robot, expected_len)
        if all(abs(angles[idx] - NEUTRAL_ANGLES[idx]) <= ANGLE_TOLERANCE_DEG for idx in range(3)):
            stable_hits += 1
            if stable_hits >= STABLE_HITS_REQUIRED:
                logger.write("neutral_reached", angles=angles)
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


def confirm_start(args: argparse.Namespace, targets: list[float]) -> bool:
    print("This probes one joint range candidate at a time.")
    print("It will run power_on() and go_zero() first.")
    print("After every target, you must type OK, BAD, or STOP based on the physical robot.")
    print("If the robot pushes a limit, makes abnormal noise, or snags a cable, turn off power.")
    print(f"Joint: {args.joint}")
    print(f"Targets: {targets}")
    answer = input("Type START: ")
    return answer == "START"


def ask_operator(target: float) -> str:
    print()
    print(f"Target {target:.3f} reached according to API.")
    print("Type OK if physical motion was safe.")
    print("Type BAD if this target is at/near a physical limit or looked unsafe.")
    print("Type STOP to stop without marking BAD.")
    answer = input("OK/BAD/STOP: ").strip().upper()
    if answer not in {"OK", "BAD", "STOP"}:
        return "STOP"
    return answer


def print_summary(results: list[ProbeResult], log_path: Path) -> None:
    print()
    print("Probe summary:")
    for result in results:
        note = f" ({result.note})" if result.note else ""
        print(f"  {result.target:.3f}: {result.status}{note}")
    ok_values = [result.target for result in results if result.status == "OK"]
    bad_values = [result.target for result in results if result.status == "BAD"]
    if ok_values:
        print(f"Confirmed OK targets: {min(ok_values):.3f}..{max(ok_values):.3f}")
    if bad_values:
        print(f"First BAD target recorded: {bad_values[0]:.3f}")
    print(f"Log: {log_path}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Operator-confirmed single-joint range probe for ultraArm P340.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--joint", type=int, required=True, choices=[1, 2, 3])
    parser.add_argument("--targets", type=float, nargs="+", help="Explicit target list, e.g. --targets 65.2 65.3 65.4")
    parser.add_argument("--start", help="Generated target start, e.g. 65.2")
    parser.add_argument("--stop", help="Generated target stop, e.g. 68.0")
    parser.add_argument("--step", help="Generated target step, e.g. 0.1")
    parser.add_argument("--speed", type=int, default=DEFAULT_SPEED)
    parser.add_argument("--move-timeout", type=float, default=DEFAULT_MOVE_TIMEOUT_SECONDS)
    parser.add_argument("--dwell", type=float, default=DEFAULT_DWELL_SECONDS)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--calibration-confirmed", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        robot_class, limits, pymycobot_version = import_robot_bits()
        targets = build_targets(args)
        validate_targets(args.joint, targets, limits)
        if not 1 <= args.speed <= 50:
            raise ValueError("--speed must be in 1..50 for range probing.")
        if args.move_timeout <= 0:
            raise ValueError("--move-timeout must be > 0.")
    except Exception as exc:  # noqa: BLE001
        parser.error(str(exc))

    if not args.execute:
        print("DRY-RUN: no robot connection is opened and no motion commands are sent.")
        print(f"pymycobot version: {pymycobot_version}")
        print(f"joint: {args.joint}")
        print(f"targets: {targets}")
        print("With --execute, the script will ask START, home once, test each target, and ask OK/BAD/STOP after each target.")
        return 0

    if not args.calibration_confirmed:
        parser.error("--execute requires --calibration-confirmed.")
    if not port_exists(args.port):
        print(f"Serial port does not exist or is not reported by pyserial: {args.port}")
        return 2
    if not confirm_start(args, targets):
        print("Confirmation failed. No motion commands were sent.")
        return 1

    log_path = make_log_path()
    logger = JsonlLogger(log_path)
    logger.write("start", args=vars(args), targets=targets, limits=limits, pymycobot_version=pymycobot_version)

    robot = None
    results: list[ProbeResult] = []
    try:
        robot = robot_class(args.port, args.baudrate, timeout=args.timeout)
        expected_len = len(read_angles(robot))
        home_robot(logger, robot, expected_len)
        move_neutral(logger, robot, args.speed, expected_len, args.move_timeout)

        neutral_target = NEUTRAL_ANGLES[args.joint - 1]
        for target in targets:
            print(f"Testing joint {args.joint} target {target:.3f}")
            angles = move_joint(logger, robot, args.joint, target, args.speed, expected_len, args.move_timeout)
            time.sleep(args.dwell)
            verdict = ask_operator(target)
            logger.write("operator_verdict", joint=args.joint, target=target, verdict=verdict, angles=angles)
            if verdict == "OK":
                results.append(ProbeResult(target=target, status="OK", reported_angles=angles))
                if abs(target - neutral_target) > ANGLE_TOLERANCE_DEG:
                    move_joint(logger, robot, args.joint, neutral_target, args.speed, expected_len, args.move_timeout)
                continue
            if verdict == "BAD":
                results.append(ProbeResult(target=target, status="BAD", reported_angles=angles, note="operator marked unsafe"))
                print("Marked BAD. No further motion commands will be sent by this script.")
                print("Turn off robot power if it is still moving, pushing, or making abnormal noise.")
                return 1
            results.append(ProbeResult(target=target, status="STOP", reported_angles=angles, note="operator stopped"))
            print("Stopped by operator. No further motion commands will be sent by this script.")
            return 130

        logger.write("finished", results=[result.__dict__ for result in results])
        print_summary(results, log_path)
        return 0
    except KeyboardInterrupt:
        print()
        print("Interrupted. DO NOT RELY ON SOFTWARE STOP. Turn off robot power if it is still moving.")
        if logger:
            logger.write("keyboard_interrupt")
        if robot is not None:
            best_effort_stop(logger, robot)
        return 130
    except Exception as exc:  # noqa: BLE001
        print()
        print("PROBE ABORTED.")
        print("ROBOT STATE MAY BE UNCERTAIN. Turn off robot power if it is still moving or pushing.")
        if logger:
            logger.write("exception", exception=repr(exc))
        if robot is not None:
            best_effort_stop(logger, robot)
        return 1
    finally:
        if robot is not None:
            close_robot(robot)
        if results:
            print_summary(results, log_path)


if __name__ == "__main__":
    raise SystemExit(main())
