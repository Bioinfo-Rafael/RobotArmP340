#!/usr/bin/env python3
"""Guarded ultraArm P340 homing test.

go_zero() can move multiple axes over a larger range than the first small
motion test. This script never calls go_zero() unless --execute is provided
and the user types GO_ZERO after the safety checklist.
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
API_CALL_TIMEOUT = 30.0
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


def safety_confirmation() -> bool:
    print()
    print("GO_ZERO safety confirmation required:")
    print("  - The arm may move more than the 5 degree test.")
    print("  - No people or objects are around the arm.")
    print("  - Cables will not snag through the full homing path.")
    print("  - The end effector will not collide with anything.")
    print("  - Emergency stop or power-off is immediately possible.")
    print()
    answer = input("Type GO_ZERO to execute homing: ")
    return answer == "GO_ZERO"


def main() -> int:
    parser = argparse.ArgumentParser(description="Guarded go_zero() test for ultraArm P340.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    log_path = make_log_path("safe_go_zero")
    reporter = Reporter(log_path)
    reporter.emit("Safe go_zero script started.", log_file=str(log_path))

    if not port_exists(args.port):
        reporter.emit("Serial port does not exist or is not reported by pyserial.", port=args.port)
        return 2

    if not args.execute:
        reporter.emit("Dry-run mode: --execute was not provided. go_zero() will not be called.")
        reporter.emit("Dry-run plan: with --execute, the script will read state, require GO_ZERO, call go_zero(), then read state again.")
        return 0

    robot = None
    try:
        from pymycobot.ultraArmP340 import ultraArmP340

        robot = ultraArmP340(args.port, args.baudrate, timeout=args.timeout)
        reporter.emit("Robot API object created. go_zero() has not been called yet.")
        read_state(reporter, robot, "State before go_zero().")

        if not safety_confirmation():
            reporter.emit("User did not type GO_ZERO. go_zero() was not called.")
            return 1

        reporter.emit("Calling power_on() before go_zero().")
        call_with_timeout(robot.power_on, 5.0)
        time.sleep(1.0)

        reporter.emit("Calling go_zero().")
        call_with_timeout(robot.go_zero, API_CALL_TIMEOUT)
        time.sleep(2.0)
        read_state(reporter, robot, "State after go_zero().")
        reporter.emit("Safe go_zero script completed.")
        return 0
    except KeyboardInterrupt:
        reporter.emit("Interrupted by user. Attempting stop if possible.")
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 130
    except RobotApiTimeout as exc:
        reporter.emit("Timed out during go_zero flow. Attempting stop if possible.", error=str(exc))
        if robot is not None:
            stop_if_possible(reporter, robot)
        return 5
    except Exception as exc:  # noqa: BLE001
        reporter.emit("safe_go_zero failed.", error=repr(exc))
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
