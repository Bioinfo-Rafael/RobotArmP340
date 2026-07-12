#!/usr/bin/env python3
"""Sequential near-full-range joint sweep for ultraArm P340.

Dry-run never connects to the robot. Execution requires --execute plus exact
confirmation strings. The default path is sequential: each joint moves
safe_min -> safe_max -> safe_min -> neutral before the next joint starts.
After confirmation, execution always runs go_zero() before any sweep motion.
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
from pathlib import Path
from typing import Any, Callable

from serial.tools import list_ports


DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
DEFAULT_LIMIT_MARGIN_DEG = 10.0
MIN_ALLOWED_MARGIN_DEG = 5.0
DEFAULT_NEUTRAL_ANGLES = [0.0, 20.0, 20.0]
DEFAULT_SPEED = 15
MAX_SWEEP_SPEED = 50
ANGLE_TOLERANCE_DEG = 2.0
OTHER_JOINT_MAX_DRIFT_DEG = 5.0
POLL_INTERVAL_SECONDS = 0.2
DEFAULT_DWELL_SECONDS = 1.0
MIN_DWELL_SECONDS = 0.5
DEFAULT_CYCLE_PAUSE_SECONDS = 5.0
MIN_CYCLE_PAUSE_SECONDS = 2.0
COOLDOWN_EVERY_CYCLES = 10
COOLDOWN_SECONDS = 30.0
DEFAULT_MOVE_TIMEOUT_SECONDS = 30.0
DEFAULT_JOINT_TIMEOUT_SECONDS = 180.0
GO_ZERO_TIMEOUT_SECONDS = 45.0
DEFAULT_MAX_CONTINUOUS_CYCLES = 100
PROJECT_DIR = Path(__file__).resolve().parents[1]
LOG_DIR = PROJECT_DIR / "logs"
ROBOT_NAME = "ultraArmP340"
CALIBRATION_GATE_MESSAGE = (
    "Execution is blocked until physical/logical angle calibration is verified. "
    "A physical mismatch was observed: get_angles_info() can report target angles "
    "while the arm is still pushing a mechanical direction. Do not use speed or "
    "margin changes as a workaround. Verify zero/homing and physical pose first; "
    "only then add --calibration-confirmed."
)


class SweepAbort(RuntimeError):
    pass


class RobotApiTimeout(TimeoutError):
    pass


@dataclass(frozen=True)
class JointTarget:
    joint: int
    safe_min: float
    safe_max: float
    neutral: float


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
    return LOG_DIR / f"joint_sweep_{stamp}.jsonl"


def port_exists(port: str) -> bool:
    devices = {port_info.device for port_info in list_ports.comports()}
    if port in devices:
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def load_limits() -> tuple[dict[str, Any], str]:
    from pymycobot import __version__ as pymycobot_version
    from pymycobot.robot_info import RobotLimit

    return RobotLimit.robot_limit[ROBOT_NAME], pymycobot_version


def import_robot_class():
    from pymycobot.ultraArmP340 import ultraArmP340

    return ultraArmP340


def validate_common(args: argparse.Namespace) -> None:
    if args.execute and not args.calibration_confirmed:
        raise ValueError(CALIBRATION_GATE_MESSAGE)
    if args.continuous and args.cycles is not None:
        raise ValueError("--cycles and --continuous cannot be used together.")
    if args.cycles is None:
        args.cycles = 1
    if args.cycles < 1:
        raise ValueError("--cycles must be >= 1.")
    if args.speed < 1 or args.speed > MAX_SWEEP_SPEED:
        raise ValueError(f"--speed must be in 1..{MAX_SWEEP_SPEED}.")
    if args.margin < MIN_ALLOWED_MARGIN_DEG:
        raise ValueError(f"--margin must be >= {MIN_ALLOWED_MARGIN_DEG}.")
    if args.dwell < MIN_DWELL_SECONDS:
        raise ValueError(f"--dwell must be >= {MIN_DWELL_SECONDS}.")
    if args.cycle_pause < MIN_CYCLE_PAUSE_SECONDS:
        raise ValueError(f"--cycle-pause must be >= {MIN_CYCLE_PAUSE_SECONDS}.")
    if args.move_timeout <= 0:
        raise ValueError("--move-timeout must be > 0.")
    if args.joint_timeout <= args.move_timeout:
        raise ValueError("--joint-timeout must be greater than --move-timeout.")
    if args.max_continuous_cycles < 1:
        raise ValueError("--max-continuous-cycles must be >= 1. Unlimited continuous operation is not supported.")


def finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def ensure_finite_angles(angles: list[float]) -> None:
    if not isinstance(angles, list) or not angles:
        raise SweepAbort(f"Invalid angles: {angles!r}")
    if not all(finite_number(value) for value in angles):
        raise SweepAbort(f"Angles contain non-finite values: {angles!r}")


def ensure_angles_within_limits(angles: list[float], limits: dict[str, Any]) -> None:
    ensure_finite_angles(angles)
    if len(angles) > len(limits["joint_id"]):
        raise SweepAbort(f"Unexpected angle length {len(angles)}.")
    for idx, angle in enumerate(angles):
        low = float(limits["angles_min"][idx])
        high = float(limits["angles_max"][idx])
        if not low <= float(angle) <= high:
            raise SweepAbort(f"Joint {idx + 1} angle {angle} outside limit {low}..{high}.")


def selected_joint_ids(args: argparse.Namespace, limits: dict[str, Any]) -> list[int]:
    default_ids = [joint for joint in limits["joint_id"] if args.include_accessory or joint <= 3]
    if args.joints is None:
        return default_ids
    requested = []
    allowed = set(default_ids)
    for joint in args.joints:
        if joint not in limits["joint_id"]:
            raise ValueError(f"Joint {joint} is not defined for {ROBOT_NAME}.")
        if joint == 4 and not args.include_accessory:
            raise ValueError("Joint 4 requires --include-accessory.")
        if joint not in allowed:
            raise ValueError(f"Joint {joint} is not available with the current options.")
        if joint not in requested:
            requested.append(joint)
    if not requested:
        raise ValueError("--joints must contain at least one joint.")
    return requested


def override_for_joint(args: argparse.Namespace, joint: int) -> tuple[float | None, float | None]:
    return getattr(args, f"j{joint}_min"), getattr(args, f"j{joint}_max")


def build_joint_targets(limits: dict[str, Any], margin: float, include_accessory: bool, args: argparse.Namespace | None = None) -> list[JointTarget]:
    if args is None:
        args = argparse.Namespace(
            joints=None,
            include_accessory=include_accessory,
            j1_min=None,
            j1_max=None,
            j2_min=None,
            j2_max=None,
            j3_min=None,
            j3_max=None,
            j4_min=None,
            j4_max=None,
        )
    joint_ids = selected_joint_ids(args, limits)
    neutral = DEFAULT_NEUTRAL_ANGLES + [0.0]
    targets = []
    for joint in joint_ids:
        idx = limits["joint_id"].index(joint)
        installed_min = float(limits["angles_min"][idx])
        installed_max = float(limits["angles_max"][idx])
        override_min, override_max = override_for_joint(args, joint)
        safe_min = float(override_min) if override_min is not None else installed_min + margin
        safe_max = float(override_max) if override_max is not None else installed_max - margin
        if safe_min >= safe_max:
            raise ValueError(f"Margin {margin} leaves no safe range for joint {joint}.")
        if safe_min < installed_min or safe_max > installed_max:
            raise ValueError(
                f"Joint {joint} override range {safe_min}..{safe_max} exceeds installed limits {installed_min}..{installed_max}."
            )
        neutral_angle = neutral[idx]
        if not installed_min <= neutral_angle <= installed_max:
            raise ValueError(
                f"Neutral angle {neutral_angle} for joint {joint} is outside installed range {installed_min}..{installed_max}."
            )
        targets.append(JointTarget(joint=joint, safe_min=safe_min, safe_max=safe_max, neutral=neutral_angle))
    return targets


def build_neutral_angles(limits: dict[str, Any]) -> list[float]:
    neutral = list(DEFAULT_NEUTRAL_ANGLES)
    if len(neutral) != 3:
        raise ValueError("DEFAULT_NEUTRAL_ANGLES must contain exactly 3 values.")
    for idx, angle in enumerate(neutral):
        low = float(limits["angles_min"][idx])
        high = float(limits["angles_max"][idx])
        if not low <= angle <= high:
            raise ValueError(f"Neutral joint {idx + 1} angle {angle} outside installed limits {low}..{high}.")
    return neutral


def planned_paths(targets: list[JointTarget]) -> list[dict[str, Any]]:
    return [
        {
            "joint": target.joint,
            "path": [target.safe_min, target.safe_max, target.safe_min, target.neutral],
        }
        for target in targets
    ]


def print_dry_run(args: argparse.Namespace, limits: dict[str, Any], pymycobot_version: str, targets: list[JointTarget]) -> None:
    total_cycles = args.max_continuous_cycles if args.continuous else args.cycles
    total_moves = total_cycles * len(targets) * 4
    print("DRY-RUN: no robot connection is opened and no motion commands are sent.")
    print(f"pymycobot version: {pymycobot_version}")
    print(f"installed limits: {limits}")
    print("official/spec check values: J1 -150..170, J2 -20..90, J3 -5..110, J4 -179..179 accessory only")
    print(f"margin: {args.margin}")
    print(f"neutral angles: {DEFAULT_NEUTRAL_ANGLES}")
    print(f"targets: {[target.joint for target in targets]}")
    print(f"cycles: {args.cycles}")
    print(f"continuous: {args.continuous}")
    print(f"max continuous cycles: {args.max_continuous_cycles if args.continuous else '-'}")
    print(f"speed: {args.speed}")
    print(f"dwell: {args.dwell}")
    print(f"cycle pause: {args.cycle_pause}")
    print(f"include accessory joint 4: {args.include_accessory}")
    print("execute gate: --execute also requires --calibration-confirmed after the observed physical/logical mismatch")
    print("mandatory first motion with --execute: power_on() then go_zero()")
    print("planned paths:")
    for path in planned_paths(targets):
        print(f"  J{path['joint']}: {path['path']}")
    print(f"estimated total move commands: {total_moves}")


def print_abort() -> None:
    print()
    print("MOTION ABORTED.")
    print("ROBOT STATE MAY BE UNCERTAIN.")
    print("DO NOT RELY ON SOFTWARE STOP.")
    print("TURN OFF THE ROBOT POWER IF IT IS STILL MOVING.")
    print()


def confirm_execution(args: argparse.Namespace) -> bool:
    print("This program repeatedly moves robot joints over a wide range.")
    print("Before sweeping, it will run power_on() and go_zero().")
    print("Do not leave the robot unattended.")
    print("Repeated full-range motion may heat or wear motors and joints.")
    print("Keep the robot power switch within reach.")
    expected = "CONT" if args.continuous else "START"
    answer = input(f"Type {expected}: ")
    return answer == expected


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
        print("Best-effort set_jog_stop() will be attempted, but it is not a guaranteed emergency stop for set_angle().")
        if logger:
            logger.write("best_effort_stop_attempt", warning="set_jog_stop is not guaranteed emergency stop for set_angle")
        try:
            method()
        except Exception as exc:  # noqa: BLE001
            if logger:
                logger.write("best_effort_stop_failed", exception=repr(exc))


def read_angles(robot: Any, limits: dict[str, Any], expected_len: int | None = None) -> list[float]:
    angles = call_with_timeout(robot.get_angles_info, 5.0)
    ensure_finite_angles(angles)
    if expected_len is not None and len(angles) != expected_len:
        raise SweepAbort(f"get_angles_info() length changed from {expected_len} to {len(angles)}.")
    ensure_angles_within_limits(angles, limits)
    return [float(value) for value in angles]


def verify_other_joints(current: list[float], baseline: list[float], target_joint: int) -> None:
    for idx, angle in enumerate(current):
        joint = idx + 1
        if joint == target_joint:
            continue
        if idx >= len(baseline):
            raise SweepAbort("Angle baseline length mismatch.")
        if abs(float(angle) - float(baseline[idx])) > OTHER_JOINT_MAX_DRIFT_DEG:
            raise SweepAbort(
                f"Non-target joint {joint} moved more than {OTHER_JOINT_MAX_DRIFT_DEG} degrees: "
                f"{baseline[idx]} -> {angle}."
            )


def wait_for_target(
    robot: Any,
    limits: dict[str, Any],
    target_joint: int,
    target_angle: float,
    baseline_angles: list[float],
    expected_len: int,
    timeout: float,
) -> tuple[list[float], float]:
    start = time.monotonic()
    stable_hits = 0
    while True:
        elapsed = time.monotonic() - start
        if elapsed > timeout:
            raise SweepAbort(f"Timed out waiting for joint {target_joint} to reach {target_angle}.")
        current = read_angles(robot, limits, expected_len)
        verify_other_joints(current, baseline_angles, target_joint)
        actual = current[target_joint - 1]
        if abs(actual - target_angle) <= ANGLE_TOLERANCE_DEG:
            stable_hits += 1
            if stable_hits >= 2:
                return current, elapsed
        else:
            stable_hits = 0
        time.sleep(POLL_INTERVAL_SECONDS)


def move_joint_and_wait(
    logger: JsonlLogger,
    robot: Any,
    limits: dict[str, Any],
    cycle: int,
    joint: int,
    target_angle: float,
    speed: int,
    baseline_angles: list[float],
    expected_len: int,
    timeout: float,
) -> None:
    sent_time = datetime.now().isoformat(timespec="milliseconds")
    logger.write("command_send", cycle=cycle, joint=joint, target_angle=target_angle, sent_time=sent_time)
    call_with_timeout(lambda: robot.set_angle(joint, target_angle, speed), timeout)
    reached_angles, elapsed = wait_for_target(
        robot, limits, joint, target_angle, baseline_angles, expected_len, timeout
    )
    logger.write(
        "target_reached",
        cycle=cycle,
        joint=joint,
        target_angle=target_angle,
        reached_time=datetime.now().isoformat(timespec="milliseconds"),
        elapsed_seconds=round(elapsed, 3),
        angles=reached_angles,
    )


def move_neutral_body(logger: JsonlLogger, robot: Any, limits: dict[str, Any], cycle: int, speed: int, expected_len: int, timeout: float) -> None:
    neutral = build_neutral_angles(limits)
    sent_time = datetime.now().isoformat(timespec="milliseconds")
    logger.write("neutral_send", cycle=cycle, angles=neutral, sent_time=sent_time)
    call_with_timeout(lambda: robot.set_angles(neutral, speed), timeout)
    start = time.monotonic()
    stable_hits = 0
    while True:
        elapsed = time.monotonic() - start
        if elapsed > timeout:
            raise SweepAbort("Timed out waiting for neutral body pose.")
        current = read_angles(robot, limits, expected_len)
        if all(abs(current[idx] - neutral[idx]) <= ANGLE_TOLERANCE_DEG for idx in range(3)):
            stable_hits += 1
            if stable_hits >= 2:
                logger.write("neutral_reached", cycle=cycle, elapsed_seconds=round(elapsed, 3), angles=current)
                return
        else:
            stable_hits = 0
        time.sleep(POLL_INTERVAL_SECONDS)


def home_robot_first(logger: JsonlLogger, robot: Any, limits: dict[str, Any], expected_len: int) -> None:
    logger.write("mandatory_home_first_start", timeout_seconds=GO_ZERO_TIMEOUT_SECONDS)
    call_with_timeout(robot.power_on, 5.0)
    time.sleep(1.0)
    call_with_timeout(robot.go_zero, GO_ZERO_TIMEOUT_SECONDS)
    time.sleep(2.0)
    logger.write("mandatory_home_first_done", angles=read_angles(robot, limits, expected_len))


def run_joint_sweep_cycle(
    logger: JsonlLogger,
    robot: Any,
    args: argparse.Namespace,
    limits: dict[str, Any],
    targets: list[JointTarget],
    cycle: int,
    expected_len: int,
) -> None:
    cycle_start = time.monotonic()
    logger.write("cycle_start", cycle=cycle)
    move_neutral_body(logger, robot, limits, cycle, args.speed, expected_len, args.move_timeout)
    for target in targets:
        if time.monotonic() - cycle_start > args.joint_timeout * max(1, len(targets)):
            raise SweepAbort("Cycle exceeded joint-timeout budget.")
        if target.joint == 4 and expected_len < 4:
            logger.write("joint_skipped", cycle=cycle, joint=4, reason="get_angles_info returned fewer than 4 elements")
            print("Skipping Joint 4 because get_angles_info() returned fewer than 4 elements.")
            continue
        baseline = read_angles(robot, limits, expected_len)
        for angle in (target.safe_min, target.safe_max, target.safe_min, target.neutral):
            move_joint_and_wait(
                logger,
                robot,
                limits,
                cycle,
                target.joint,
                angle,
                args.speed,
                baseline,
                expected_len,
                args.move_timeout,
            )
            time.sleep(args.dwell)
            baseline = read_angles(robot, limits, expected_len)
    logger.write("cycle_end", cycle=cycle, angles=read_angles(robot, limits, expected_len))


def run_sweep(
    robot: Any,
    args: argparse.Namespace,
    limits: dict[str, Any],
    targets: list[JointTarget],
    logger: JsonlLogger,
) -> int:
    expected_len = len(read_angles(robot, limits))
    if args.include_accessory and expected_len < 4:
        logger.write("accessory_unavailable", reason="get_angles_info returned fewer than 4 elements", length=expected_len)
        print("Joint 4 requested, but angle feedback has fewer than 4 values. Joint 4 will be skipped.")

    home_robot_first(logger, robot, limits, expected_len)

    cycle_count = args.max_continuous_cycles if args.continuous else args.cycles
    completed = 0
    for cycle in range(1, cycle_count + 1):
        print(f"Starting sweep cycle {cycle}/{cycle_count}")
        run_joint_sweep_cycle(logger, robot, args, limits, targets, cycle, expected_len)
        completed = cycle
        if cycle % COOLDOWN_EVERY_CYCLES == 0:
            logger.write("cooldown_start", cycle=cycle, seconds=COOLDOWN_SECONDS)
            print(f"Cooling down for {COOLDOWN_SECONDS:.0f} seconds.")
            time.sleep(COOLDOWN_SECONDS)
            logger.write("cooldown_end", cycle=cycle)
        if args.continuous and cycle < cycle_count:
            time.sleep(args.cycle_pause)

    if args.return_home:
        logger.write("return_home_start", note="neutral body pose, not go_zero")
        move_neutral_body(logger, robot, limits, completed, args.speed, expected_len, args.move_timeout)
        logger.write("return_home_done", angles=read_angles(robot, limits, expected_len))
    logger.write("finished", reason="completed", total_cycles=completed)
    return completed


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Sequential guarded joint sweep for ultraArm P340.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--cycles", type=int, default=None)
    parser.add_argument("--continuous", action="store_true")
    parser.add_argument("--speed", type=int, default=DEFAULT_SPEED)
    parser.add_argument("--margin", type=float, default=DEFAULT_LIMIT_MARGIN_DEG)
    parser.add_argument("--dwell", type=float, default=DEFAULT_DWELL_SECONDS)
    parser.add_argument("--move-timeout", type=float, default=DEFAULT_MOVE_TIMEOUT_SECONDS)
    parser.add_argument("--joint-timeout", type=float, default=DEFAULT_JOINT_TIMEOUT_SECONDS)
    parser.add_argument("--include-accessory", action="store_true")
    parser.add_argument("--joints", type=int, nargs="+", help="Optional subset/order of joints to sweep, e.g. --joints 1 2 3.")
    parser.add_argument("--j1-min", type=float)
    parser.add_argument("--j1-max", type=float)
    parser.add_argument("--j2-min", type=float)
    parser.add_argument("--j2-max", type=float)
    parser.add_argument("--j3-min", type=float)
    parser.add_argument("--j3-max", type=float)
    parser.add_argument("--j4-min", type=float)
    parser.add_argument("--j4-max", type=float)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--calibration-confirmed",
        action="store_true",
        help=(
            "Allow execution only after verifying that reported angles match the physical arm pose. "
            "Required because a physical/logical mismatch was observed."
        ),
    )
    parser.add_argument("--return-home", action="store_true")
    parser.add_argument("--cycle-pause", type=float, default=DEFAULT_CYCLE_PAUSE_SECONDS)
    parser.add_argument("--max-continuous-cycles", type=int, default=DEFAULT_MAX_CONTINUOUS_CYCLES)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        validate_common(args)
    except ValueError as exc:
        parser.error(str(exc))
    limits, pymycobot_version = load_limits()
    try:
        neutral = build_neutral_angles(limits)
        targets = build_joint_targets(limits, args.margin, args.include_accessory, args)
    except ValueError as exc:
        parser.error(str(exc))

    if not args.execute:
        print_dry_run(args, limits, pymycobot_version, targets)
        return 0

    if not port_exists(args.port):
        print(f"Serial port does not exist or is not reported by pyserial: {args.port}")
        return 2
    if not confirm_execution(args):
        print("Confirmation failed. No motion commands were sent.")
        return 1

    log_path = make_log_path()
    logger = JsonlLogger(log_path)
    logger.write(
        "start",
        args=vars(args),
        pymycobot_version=pymycobot_version,
        limits=limits,
        official_check="J1 -150..170, J2 -20..90, J3 -5..110, J4 -179..179 accessory only",
        neutral_angles=neutral,
        planned_paths=planned_paths(targets),
        started_at=datetime.now().isoformat(timespec="milliseconds"),
    )

    robot = None
    try:
        robot_class = import_robot_class()
        robot = robot_class(args.port, args.baudrate, timeout=DEFAULT_TIMEOUT)
        completed = run_sweep(robot, args, limits, targets, logger)
        print(f"Sweep completed. cycles={completed}. log={log_path}")
        return 0
    except KeyboardInterrupt:
        print_abort()
        if logger:
            logger.write("keyboard_interrupt", ending="aborted", total_cycles=None)
        return 130
    except Exception as exc:  # noqa: BLE001
        print_abort()
        if logger:
            logger.write("exception", exception=repr(exc), ending="aborted")
        if robot is not None:
            best_effort_stop(logger, robot)
        return 1
    finally:
        if robot is not None:
            close_robot(robot)


if __name__ == "__main__":
    raise SystemExit(main())
