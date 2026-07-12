#!/usr/bin/env python3
"""List serial ports and highlight likely USB serial candidates."""

from __future__ import annotations

import argparse
from serial.tools import list_ports


USB_SERIAL_HINTS = (
    "usb",
    "serial",
    "wch",
    "ch340",
    "ch341",
    "qinheng",
    "ftdi",
    "cp210",
    "silicon labs",
    "ttyusb",
    "ttyacm",
    "usbserial",
    "usbmodem",
    "elephant",
    "arduino",
)

EXCLUDE_HINTS = (
    "bluetooth",
    "debug-console",
)


def fmt_hex(value: int | None) -> str:
    if value is None:
        return "-"
    return f"0x{value:04X}"


def is_candidate(port_info) -> bool:
    device_lower = str(port_info.device or "").lower()
    if any(hint in device_lower for hint in EXCLUDE_HINTS):
        return False
    if port_info.vid is not None or port_info.pid is not None:
        return True
    if os_name_windows_com_port(port_info.device):
        return True
    fields = [
        port_info.device,
        port_info.description,
        port_info.manufacturer,
        port_info.hwid,
    ]
    haystack = " ".join(str(field or "") for field in fields).lower()
    return any(hint in haystack for hint in USB_SERIAL_HINTS)


def os_name_windows_com_port(device: str | None) -> bool:
    if not device:
        return False
    upper = device.upper()
    if not upper.startswith("COM"):
        return False
    return upper[3:].isdigit()


def print_port(port_info, candidate: bool) -> None:
    marker = "candidate" if candidate else "-"
    print(f"[{marker}]")
    print(f"  device       : {port_info.device}")
    print(f"  description  : {port_info.description or '-'}")
    print(f"  manufacturer : {port_info.manufacturer or '-'}")
    print(f"  VID          : {fmt_hex(port_info.vid)}")
    print(f"  PID          : {fmt_hex(port_info.pid)}")
    print(f"  serial number: {port_info.serial_number or '-'}")
    print(f"  HWID         : {port_info.hwid or '-'}")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="List serial ports visible to pyserial."
    )
    parser.add_argument(
        "--show-all",
        action="store_true",
        help="Print all ports. By default all ports are printed and candidates are marked.",
    )
    parser.parse_args()

    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    if not ports:
        print("No serial ports were reported by pyserial.")
        print("Check the USB cable, power, and USB serial driver.")
        return 1

    candidates = []
    print("Detected serial ports:")
    for port_info in ports:
        candidate = is_candidate(port_info)
        if candidate:
            candidates.append(port_info)
        print_port(port_info, candidate)

    print()
    if candidates:
        print("Likely USB serial candidates:")
        for port_info in candidates:
            print(f"  - {port_info.device} ({port_info.description or 'no description'})")
    else:
        print("No obvious USB serial candidate was found.")

    print()
    print("Do not auto-select the port. Pass it explicitly, for example:")
    print("  python scripts/connection_test.py --port /dev/cu.usbserial-XXXX")
    print("  ULTRAARM_PORT=/dev/ttyUSB0 python scripts/connection_test.py")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
