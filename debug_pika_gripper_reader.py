#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any


def add_import_root(path: Path) -> None:
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)


def clip(value: float, lower: float, upper: float) -> float:
    return min(max(float(value), lower), upper)


def mapped_width_m(position_rad: float, motor_range_rad: tuple[float, float], width_range_m: tuple[float, float]) -> float:
    closed_rad, open_rad = motor_range_rad
    lower_m, upper_m = width_range_m
    normalized = (position_rad - closed_rad) / (open_rad - closed_rad)
    return lower_m + clip(normalized, 0.0, 1.0) * (upper_m - lower_m)


def parse_pair(text: str) -> tuple[float, float]:
    parts = [part.strip() for part in text.strip("[]()").split(",")]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("expected two comma-separated values")
    values = (float(parts[0]), float(parts[1]))
    if values[0] == values[1]:
        raise argparse.ArgumentTypeError("values must be distinct")
    return values


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Read-only diagnostic for a Pika Gripper used as the LeRobot leader gripper input."
    )
    parser.add_argument("--port", default="/dev/ttyUSB82")
    parser.add_argument("--pika-sdk-root", type=Path, default=Path("/home/dhy/pika_sdk"))
    parser.add_argument("--duration-s", type=float, default=10.0)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width-range-m", type=parse_pair, default=(0.0, 0.09))
    parser.add_argument("--motor-position-range-rad", type=parse_pair, default=(0.0, 1.5404))
    parser.add_argument(
        "--disable-on-connect",
        action="store_true",
        help="Send a disable command after connecting so the gripper can be moved by hand.",
    )
    args = parser.parse_args()

    add_import_root(args.pika_sdk_root)
    from pika.gripper import Gripper

    gripper: Any = Gripper(port=args.port)
    if not gripper.connect():
        raise RuntimeError(f"Failed to connect Pika Gripper on {args.port}")
    if args.disable_on_connect and not gripper.disable():
        raise RuntimeError(f"Failed to disable Pika Gripper on {args.port}")

    print(
        "time_s motor_rad sdk_distance_mm mapped_width_m current_ma status_raw",
        flush=True,
    )
    start = time.monotonic()
    next_tick = start
    try:
        while True:
            now = time.monotonic()
            if args.duration_s is not None and now - start >= args.duration_s:
                break

            motor_rad = float(gripper.get_motor_position())
            sdk_distance_mm = float(gripper.get_gripper_distance())
            width_m = mapped_width_m(motor_rad, args.motor_position_range_rad, args.width_range_m)
            current_ma = float(gripper.get_motor_current())
            status_raw = gripper.get_status_raw()
            print(
                f"{now - start:6.3f} {motor_rad:9.5f} {sdk_distance_mm:15.3f} "
                f"{width_m:14.5f} {current_ma:10.1f} {status_raw}",
                flush=True,
            )

            next_tick += 1.0 / args.fps
            time.sleep(max(next_tick - time.monotonic(), 0.0))
    finally:
        gripper.disconnect()


if __name__ == "__main__":
    main()
