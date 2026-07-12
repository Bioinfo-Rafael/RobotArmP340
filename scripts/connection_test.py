#!/usr/bin/env python3
"""Non-motion connection test for Elephant Robotics ultraArm P340."""

from __future__ import annotations

import argparse
import json
import os
import platform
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


def resolve_port(args_port: str | None) -> str | None:
    return args_port or os.environ.get("ULTRAARM_PORT")


def available_devices() -> set[str]:
    return {port.device for port in list_ports.comports()}


def port_exists(port: str) -> bool:
    if port in available_devices():
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def explain_serial_error(exc: BaseException) -> str:
    text = str(exc)
    lower = text.lower()
    if "permission" in lower or "denied" in lower:
        return (
            "Permission denied. On Linux, add your user to the dialout group or "
            "adjust udev rules. On macOS, check security prompts and that the "
            "device node is accessible."
        )
    if "busy" in lower or "resource" in lower or "already open" in lower:
        return (
            "The serial port appears to be in use by another process. Close "
            "serial monitors, myBlockly, myStudio, ROS nodes, or terminal tools."
        )
    if "no such file" in lower or "cannot find" in lower or "could not open" in lower:
        return (
            "The serial port does not exist. Re-check the cable, USB driver, "
            "robot power, and the port name from list_serial_ports.py."
        )
    if "timeout" in lower:
        return (
            "Opening the serial port timed out. Check the cable, power, and "
            "whether another process is holding the port."
        )
    return f"Serial error: {text}"


def check_serial_open(port: str, baudrate: int, timeout: float) -> None:
    ser = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
    ser.close()


def import_robot_class():
    try:
        from pymycobot.ultraArmP340 import ultraArmP340
    except Exception as exc:  # noqa: BLE001 - report import/API details to user
        raise RuntimeError(
            "Could not import pymycobot.ultraArmP340.ultraArmP340. "
            "The installed pymycobot API may have changed."
        ) from exc

    required = ["get_system_version", "get_modify_version", "get_angles_info", "close"]
    missing = [name for name in required if not hasattr(ultraArmP340, name)]
    if missing:
        raise RuntimeError(
            "Installed pymycobot ultraArmP340 API is missing methods: "
            + ", ".join(missing)
        )
    return ultraArmP340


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


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Open ultraArm P340 serial connection and read non-motion state."
    )
    parser.add_argument("--port", help="Serial port, e.g. /dev/cu.usbserial-110 or COM3.")
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    args = parser.parse_args()

    log_path = make_log_path("connection_test")
    reporter = Reporter(log_path)
    port = resolve_port(args.port)

    reporter.emit("Connection test started.", log_file=str(log_path))
    reporter.emit(f"OS: {platform.platform()}", os=platform.platform())
    reporter.emit(f"Python: {sys.version.split()[0]}", python=sys.version)
    reporter.emit(f"Baudrate: {args.baudrate}", baudrate=args.baudrate)

    if not port:
        reporter.emit(
            "No port specified. Use --port or ULTRAARM_PORT.",
            available_ports=sorted(available_devices()),
        )
        return 2

    reporter.emit(f"Port: {port}", port=port)

    if not port_exists(port):
        reporter.emit(
            "Serial port does not exist or is not reported by pyserial.",
            available_ports=sorted(available_devices()),
        )
        reporter.emit("Likely causes: wrong port name, driver not recognized, charge-only cable, or robot not powered.")
        return 2

    try:
        check_serial_open(port, args.baudrate, args.timeout)
        reporter.emit("Serial port open/close check succeeded.")
    except serial.SerialException as exc:
        reporter.emit(explain_serial_error(exc), error=repr(exc))
        return 3

    try:
        robot_class = import_robot_class()
        reporter.emit("Imported pymycobot.ultraArmP340.ultraArmP340 successfully.")
    except RuntimeError as exc:
        reporter.emit(str(exc), error=repr(exc))
        return 4

    robot = None
    try:
        robot = robot_class(port, args.baudrate, timeout=args.timeout)
        reporter.emit("Robot API object created. No motion commands were sent.")

        system_version = call_with_timeout(robot.get_system_version, API_CALL_TIMEOUT)
        reporter.emit("System/firmware version read completed.", system_version=system_version)

        modify_version = call_with_timeout(robot.get_modify_version, API_CALL_TIMEOUT)
        reporter.emit("Modify version read completed.", modify_version=modify_version)

        angles = call_with_timeout(robot.get_angles_info, API_CALL_TIMEOUT)
        reporter.emit("Current joint angles read completed.", angles=angles)

        if system_version is None and angles is None:
            reporter.emit(
                "The port opened, but the robot did not return usable data.",
                likely_causes=[
                    "wrong serial port",
                    "robot not powered",
                    "driver recognized but device is not ultraArm",
                    "firmware/API protocol mismatch",
                    "baudrate mismatch",
                ],
            )
            return 5

        reporter.emit("Connection test succeeded.")
        return 0
    except RobotApiTimeout as exc:
        reporter.emit(
            "Timed out waiting for a robot response. No motion commands were sent.",
            error=str(exc),
        )
        return 5
    except AttributeError as exc:
        reporter.emit(
            "pymycobot API appears to have changed; an expected method was unavailable.",
            error=repr(exc),
        )
        return 4
    except serial.SerialException as exc:
        reporter.emit(explain_serial_error(exc), error=repr(exc))
        return 3
    except KeyboardInterrupt:
        reporter.emit("Interrupted by user. No motion commands were sent.")
        return 130
    except Exception as exc:  # noqa: BLE001 - user-facing diagnostic
        reporter.emit(
            "Connection test failed unexpectedly. No motion commands were sent.",
            error=repr(exc),
        )
        return 1
    finally:
        if robot is not None:
            close_robot(robot)
            time.sleep(0.1)
            reporter.emit("Serial connection closed.")


if __name__ == "__main__":
    raise SystemExit(main())
