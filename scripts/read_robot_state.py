#!/usr/bin/env python3
"""Read ultraArm P340 state without sending motion commands."""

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


def resolve_port(args_port: str | None) -> str | None:
    return args_port or os.environ.get("ULTRAARM_PORT")


def port_exists(port: str) -> bool:
    devices = {port_info.device for port_info in list_ports.comports()}
    if port in devices:
        return True
    if os.name != "nt" and Path(port).exists():
        return True
    return False


def import_robot_class():
    try:
        from pymycobot.ultraArmP340 import ultraArmP340
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(
            "Could not import pymycobot.ultraArmP340.ultraArmP340."
        ) from exc
    return ultraArmP340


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


def read_optional(reporter: Reporter, robot: Any, method_name: str, label: str) -> Any:
    method = getattr(robot, method_name, None)
    if not callable(method):
        reporter.emit(f"{label}: not available in installed pymycobot API.", method=method_name)
        return None
    try:
        value = call_with_timeout(method, API_CALL_TIMEOUT)
        reporter.emit(f"{label}: {value}", method=method_name, value=value)
        return value
    except RobotApiTimeout as exc:
        reporter.emit(f"{label}: timeout waiting for response.", method=method_name, error=str(exc))
        return None
    except Exception as exc:  # noqa: BLE001
        reporter.emit(f"{label}: failed to read.", method=method_name, error=repr(exc))
        return None


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Read ultraArm P340 non-motion state through pymycobot."
    )
    parser.add_argument("--port", help="Serial port, e.g. /dev/cu.usbserial-110 or COM3.")
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    args = parser.parse_args()

    log_path = make_log_path("read_robot_state")
    reporter = Reporter(log_path)
    port = resolve_port(args.port)

    reporter.emit("Read robot state started.", log_file=str(log_path))
    reporter.emit(f"OS: {platform.platform()}", os=platform.platform())
    reporter.emit(f"Python: {sys.version.split()[0]}", python=sys.version)

    if not port:
        reporter.emit("No port specified. Use --port or ULTRAARM_PORT.")
        return 2
    if not port_exists(port):
        reporter.emit("Serial port does not exist or is not reported by pyserial.", port=port)
        return 2

    robot = None
    try:
        robot_class = import_robot_class()
        reporter.emit("Imported ultraArmP340 class.")
        robot = robot_class(port, args.baudrate, timeout=args.timeout)
        reporter.emit("Robot API object created. No motion commands were sent.")

        system_version = read_optional(reporter, robot, "get_system_version", "System/firmware version")
        modify_version = read_optional(reporter, robot, "get_modify_version", "Modify version")
        angles = read_optional(reporter, robot, "get_angles_info", "Current joint angles")
        coords = read_optional(reporter, robot, "get_coords_info", "Current coordinates")
        switch_state = read_optional(reporter, robot, "get_switch_state", "Homing switch state")
        moving_end = read_optional(reporter, robot, "is_moving_end", "Moving-end state")

        if moving_end == 1:
            reporter.emit("Moving state interpreted as: not moving / movement ended.")
        elif moving_end == 0:
            reporter.emit("Moving state interpreted as: moving or movement not ended.")
        else:
            reporter.emit("Moving state could not be interpreted.")

        error_methods = [
            "get_error_info",
            "get_error_information",
            "get_robot_error_status",
            "get_robot_status",
        ]
        used_error_method = False
        for method_name in error_methods:
            if hasattr(robot, method_name):
                read_optional(reporter, robot, method_name, "Error state")
                used_error_method = True
                break
        if not used_error_method:
            reporter.emit("Error state: no explicit error-state method found in installed ultraArmP340 API.")

        if all(value is None for value in [system_version, angles, coords, switch_state, moving_end]):
            reporter.emit("No usable robot state was returned.")
            return 5

        reporter.emit("Read robot state completed.")
        return 0
    except serial.SerialException as exc:
        reporter.emit("Serial error while opening robot API object.", error=repr(exc))
        return 3
    except RuntimeError as exc:
        reporter.emit(str(exc), error=repr(exc))
        return 4
    except KeyboardInterrupt:
        reporter.emit("Interrupted by user. No motion commands were sent.")
        return 130
    except Exception as exc:  # noqa: BLE001
        reporter.emit("Read robot state failed unexpectedly.", error=repr(exc))
        return 1
    finally:
        if robot is not None:
            close_robot(robot)
            time.sleep(0.1)
            reporter.emit("Serial connection closed.")


if __name__ == "__main__":
    raise SystemExit(main())
