#!/usr/bin/env python3
"""Record Piper zero-force teaching episodes into a simple raw dataset.

The raw format is intentionally plain:

raw_root/
  episode_000/
    meta.json
    frames.jsonl
    images/
      pika_rgb/000000.jpg
      pika_fisheye/000000.jpg
      global_d435i/000000.jpg

The conversion script turns this raw format into a LeRobotDataset.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np


CAMERA_KEYS = ("pika_rgb", "pika_fisheye", "global_d435i")


def add_import_root(import_root: Path) -> None:
    if str(import_root) not in sys.path:
        sys.path.insert(0, str(import_root))


def import_pyagxarm(pyagxarm_root: Path):
    try:
        from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
    except ImportError:
        add_import_root(pyagxarm_root)
        from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
    return create_agx_arm_config, AgxArmFactory, ArmModel, PiperFW


def parse_video_source(value: str) -> int | str:
    if value.startswith("/dev/video"):
        suffix = value.removeprefix("/dev/video")
        if suffix.isdigit():
            return int(suffix)
    if value.isdigit():
        return int(value)
    return value


def existing_episode_indices(raw_root: Path) -> list[int]:
    indices: list[int] = []
    if not raw_root.exists():
        return indices
    for path in raw_root.iterdir():
        if path.is_dir() and path.name.startswith("episode_"):
            suffix = path.name.removeprefix("episode_")
            if suffix.isdigit():
                indices.append(int(suffix))
    return sorted(indices)


def episode_dir(raw_root: Path, episode_index: int) -> Path:
    return raw_root / f"episode_{episode_index:03d}"


def prepare_episode_dir(path: Path, overwrite: bool) -> None:
    if path.exists():
        if not overwrite:
            raise FileExistsError(f"{path} already exists. Use --overwrite to replace it.")
        shutil.rmtree(path)
    for key in CAMERA_KEYS:
        (path / "images" / key).mkdir(parents=True, exist_ok=True)


def write_json(path: Path, payload: dict[str, Any]) -> None:
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def json_default(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Object of type {type(value).__name__} is not JSON serializable")


def message_to_list(message: Any) -> list[float] | None:
    if message is None:
        return None
    payload = getattr(message, "msg", message)
    if payload is None:
        return None
    return [float(x) for x in payload]


class OpenCVCamera:
    def __init__(self, source: int | str, width: int, height: int, fps: int, name: str):
        self.source = source
        self.width = width
        self.height = height
        self.fps = fps
        self.name = name
        self.cap: cv2.VideoCapture | None = None

    def connect(self) -> None:
        if hasattr(cv2, "setLogLevel"):
            cv2.setLogLevel(0)
        self.cap = cv2.VideoCapture(self.source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open {self.name} OpenCV camera: {self.source}")
        fourcc = cv2.VideoWriter_fourcc(*"MJPG")
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)

    def read(self) -> np.ndarray | None:
        if self.cap is None:
            return None
        ok, frame = self.cap.read()
        if not ok:
            return None
        return frame

    def disconnect(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class RealSenseColorCamera:
    def __init__(self, serial: str, width: int, height: int, fps: int, name: str):
        self.serial = serial
        self.width = width
        self.height = height
        self.fps = fps
        self.name = name
        self.pipeline = None
        self.rs = None

    def connect(self) -> None:
        import pyrealsense2 as rs

        self.rs = rs
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        if self.serial:
            cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.pipeline.start(cfg)

    def read(self) -> np.ndarray | None:
        if self.pipeline is None:
            return None
        frames = self.pipeline.wait_for_frames()
        color = frames.get_color_frame()
        if not color:
            return None
        return np.asanyarray(color.get_data())

    def disconnect(self) -> None:
        if self.pipeline is not None:
            self.pipeline.stop()
            self.pipeline = None


@dataclass
class HardwareBundle:
    robot: Any
    gripper: Any
    pika_rgb: RealSenseColorCamera
    pika_fisheye: OpenCVCamera
    global_d435i: RealSenseColorCamera

    def disconnect(self) -> None:
        for device in (self.pika_rgb, self.pika_fisheye, self.global_d435i):
            try:
                device.disconnect()
            except Exception as exc:
                print(f"[cleanup] Camera disconnect warning: {exc}")

        if self.gripper is not None:
            try:
                self.gripper.disconnect()
            except Exception as exc:
                print(f"[cleanup] Gripper disconnect warning: {exc}")

        if self.robot is not None:
            try:
                self.robot.restore_leader_drag_mode()
            except Exception:
                pass
            try:
                self.robot.disconnect()
            except Exception as exc:
                print(f"[cleanup] Robot disconnect warning: {exc}")


def connect_hardware(args: argparse.Namespace) -> HardwareBundle:
    create_agx_arm_config, AgxArmFactory, ArmModel, PiperFW = import_pyagxarm(args.pyagxarm_root)
    cfg = create_agx_arm_config(
        robot=ArmModel.PIPER,
        firmeware_version=PiperFW.V183,
        interface=args.can_interface,
        channel=args.can_channel,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    robot.set_leader_mode()
    time.sleep(args.leader_mode_settle_s)

    from pika.gripper import Gripper

    gripper = Gripper(args.gripper_port)
    if not gripper.connect():
        raise RuntimeError(f"Failed to connect Pika Gripper on {args.gripper_port}")

    pika_rgb = RealSenseColorCamera(
        serial=args.pika_rs_serial,
        width=args.camera_width,
        height=args.camera_height,
        fps=args.camera_fps,
        name="pika_rgb",
    )
    pika_fisheye = OpenCVCamera(
        source=parse_video_source(args.pika_fisheye_index),
        width=args.camera_width,
        height=args.camera_height,
        fps=args.camera_fps,
        name="pika_fisheye",
    )
    global_d435i = RealSenseColorCamera(
        serial=args.global_rs_serial,
        width=args.camera_width,
        height=args.camera_height,
        fps=args.camera_fps,
        name="global_d435i",
    )

    pika_rgb.connect()
    pika_fisheye.connect()
    global_d435i.connect()

    return HardwareBundle(
        robot=robot,
        gripper=gripper,
        pika_rgb=pika_rgb,
        pika_fisheye=pika_fisheye,
        global_d435i=global_d435i,
    )


def save_image(path: Path, frame_bgr: np.ndarray, jpeg_quality: int) -> None:
    ok = cv2.imwrite(str(path), frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
    if not ok:
        raise RuntimeError(f"Failed to write image: {path}")


def read_hardware_frame(bundle: HardwareBundle) -> tuple[dict[str, Any] | None, dict[str, np.ndarray | None]]:
    leader_joints = message_to_list(bundle.robot.get_leader_joint_angles())
    if leader_joints is None:
        return None, {}

    flange_pose = message_to_list(bundle.robot.get_flange_pose())
    gripper_width_mm = float(bundle.gripper.get_gripper_distance())

    record = {
        "leader_joints": leader_joints,
        "flange_pose": flange_pose,
        "gripper_width_m": gripper_width_mm / 1000.0,
        "gripper_width_mm": gripper_width_mm,
        "gripper_motor_position_rad": float(bundle.gripper.get_motor_position()),
        "gripper_motor_current_ma": float(bundle.gripper.get_motor_current()),
        "gripper_status_raw": str(bundle.gripper.get_status_raw()),
    }
    images = {
        "pika_rgb": bundle.pika_rgb.read(),
        "pika_fisheye": bundle.pika_fisheye.read(),
        "global_d435i": bundle.global_d435i.read(),
    }
    return record, images


def synthetic_image(width: int, height: int, frame_index: int, episode_index: int, key: str) -> np.ndarray:
    y = np.linspace(0, 255, height, dtype=np.uint8)[:, None]
    x = np.linspace(0, 255, width, dtype=np.uint8)[None, :]
    base = np.zeros((height, width, 3), dtype=np.uint8)
    base[..., 0] = (x + frame_index * 9 + episode_index * 31) % 255
    base[..., 1] = (y + frame_index * 5) % 255
    base[..., 2] = (frame_index * 17 + len(key) * 13) % 255
    cv2.putText(
        base,
        f"{key} ep{episode_index} f{frame_index}",
        (10, max(24, height // 2)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return base


def mock_frame(args: argparse.Namespace, episode_index: int, frame_index: int) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    t = frame_index / max(args.fps, 1)
    joints = [0.25 * math.sin(t + i * 0.35) for i in range(6)]
    gripper_width_m = 0.045 + 0.02 * math.sin(t * 1.3)
    record = {
        "leader_joints": joints,
        "flange_pose": [0.25, 0.0, 0.25, 0.0, 1.57, 0.0],
        "gripper_width_m": gripper_width_m,
        "gripper_width_mm": gripper_width_m * 1000.0,
        "gripper_motor_position_rad": 1.0 + 0.1 * math.sin(t),
        "gripper_motor_current_ma": 0.0,
        "gripper_status_raw": "mock",
    }
    images = {
        key: synthetic_image(args.camera_width, args.camera_height, frame_index, episode_index, key)
        for key in CAMERA_KEYS
    }
    return record, images


def record_one_episode(
    args: argparse.Namespace,
    ep_index: int,
    bundle: HardwareBundle | None,
) -> dict[str, Any]:
    ep_dir = episode_dir(args.raw_root, ep_index)
    prepare_episode_dir(ep_dir, args.overwrite)

    started_wall_time = time.time()
    started_monotonic = time.monotonic()
    target_frames = max(1, int(round(args.episode_time_s * args.fps)))
    interval_s = 1.0 / args.fps
    next_sample_t = time.monotonic()
    recorded = 0
    dropped = 0

    frames_path = ep_dir / "frames.jsonl"
    with frames_path.open("w", encoding="utf-8") as frame_file:
        while recorded < target_frames:
            now = time.monotonic()
            if now < next_sample_t:
                time.sleep(next_sample_t - now)
            next_sample_t += interval_s

            if args.mock:
                record, images = mock_frame(args, ep_index, recorded)
            else:
                assert bundle is not None
                record, images = read_hardware_frame(bundle)
                if record is None:
                    dropped += 1
                    continue

            missing = [key for key, image in images.items() if image is None]
            if missing:
                dropped += 1
                if args.verbose:
                    print(f"[episode {ep_index:03d}] dropped frame, missing {missing}")
                continue

            image_paths: dict[str, str] = {}
            for key, image in images.items():
                assert image is not None
                rel_path = Path("images") / key / f"{recorded:06d}.jpg"
                save_image(ep_dir / rel_path, image, args.jpeg_quality)
                image_paths[key] = rel_path.as_posix()

            row = {
                "frame_index": recorded,
                "wall_time": time.time(),
                "monotonic_time": time.monotonic(),
                "elapsed_s": time.monotonic() - started_monotonic,
                **record,
                "images": image_paths,
            }
            frame_file.write(json.dumps(row, ensure_ascii=False, default=json_default) + "\n")
            frame_file.flush()
            recorded += 1

            if args.verbose and recorded % max(1, args.fps) == 0:
                print(f"[episode {ep_index:03d}] recorded {recorded}/{target_frames}, dropped {dropped}")

    meta = {
        "episode_index": ep_index,
        "task": args.task,
        "fps": args.fps,
        "episode_time_s": args.episode_time_s,
        "camera_width": args.camera_width,
        "camera_height": args.camera_height,
        "camera_fps": args.camera_fps,
        "camera_keys": list(CAMERA_KEYS),
        "frame_count": recorded,
        "dropped_frames": dropped,
        "started_wall_time": started_wall_time,
        "finished_wall_time": time.time(),
        "mock": bool(args.mock),
        "hardware": {
            "can_interface": args.can_interface,
            "can_channel": args.can_channel,
            "firmware": "PiperFW.V183",
            "gripper_port": args.gripper_port,
            "pika_rs_serial": args.pika_rs_serial,
            "pika_fisheye_index": args.pika_fisheye_index,
            "global_rs_serial": args.global_rs_serial,
        },
        "notes": "Pika gripper is read-only in this script; no enable/control command is sent.",
    }
    write_json(ep_dir / "meta.json", meta)
    print(f"[episode {ep_index:03d}] saved {recorded} frames to {ep_dir}")
    return meta


def validate_args(args: argparse.Namespace) -> None:
    args.raw_root = args.raw_root.expanduser().resolve()
    args.pyagxarm_root = args.pyagxarm_root.expanduser().resolve()
    if args.fps <= 0:
        raise ValueError("--fps must be positive")
    if args.camera_fps <= 0:
        raise ValueError("--camera-fps must be positive")
    if args.episode_time_s <= 0:
        raise ValueError("--episode-time-s must be positive")
    if not args.mock:
        missing = []
        if not args.pika_rs_serial:
            missing.append("--pika-rs-serial")
        if not args.global_rs_serial:
            missing.append("--global-rs-serial")
        if missing:
            raise ValueError(f"Missing required hardware arguments: {', '.join(missing)}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Record Piper teaching data into a raw dataset.")
    parser.add_argument("--raw-root", type=Path, required=True, help="Output raw dataset directory.")
    parser.add_argument("--task", type=str, required=True, help="Natural-language task description.")
    parser.add_argument("--num-episodes", type=int, default=1)
    parser.add_argument("--episode-time-s", type=float, default=30.0)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--start-index", type=int, default=None)
    parser.add_argument("--overwrite", action="store_true", help="Replace existing episode directories.")
    parser.add_argument("--no-prompts", action="store_true", help="Do not wait for ENTER before each episode.")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--mock", action="store_true", help="Generate synthetic data without hardware.")

    parser.add_argument("--pyagxarm-root", type=Path, default=Path("/home/dhy/pyAgxArm"))
    parser.add_argument("--can-interface", type=str, default="socketcan")
    parser.add_argument("--can-channel", type=str, default="can0")
    parser.add_argument("--leader-mode-settle-s", type=float, default=0.5)

    parser.add_argument("--gripper-port", type=str, default="/dev/ttyUSB81")
    parser.add_argument("--pika-rs-serial", type=str, default="")
    parser.add_argument("--pika-fisheye-index", type=str, default="/dev/video81")
    parser.add_argument("--global-rs-serial", type=str, default="")
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-fps", type=int, default=30)
    parser.add_argument("--jpeg-quality", type=int, default=95)
    args = parser.parse_args()
    validate_args(args)
    return args


def main() -> None:
    args = parse_args()
    args.raw_root.mkdir(parents=True, exist_ok=True)
    if args.start_index is None:
        existing = existing_episode_indices(args.raw_root)
        start_index = existing[-1] + 1 if existing else 0
    else:
        start_index = args.start_index

    bundle: HardwareBundle | None = None
    try:
        if not args.mock:
            print("[setup] Connecting Piper, Pika Gripper, and cameras...")
            bundle = connect_hardware(args)
            print("[setup] Hardware connected. Piper is in leader/teaching mode.")

        for offset in range(args.num_episodes):
            ep_index = start_index + offset
            if not args.no_prompts:
                input(f"Press ENTER to start episode {ep_index:03d}. Use Ctrl-C to stop recording.")
            record_one_episode(args, ep_index, bundle)
            if not args.no_prompts and offset < args.num_episodes - 1:
                input("Reset the scene, then press ENTER for the next episode.")
    except KeyboardInterrupt:
        print("\n[record] Interrupted by user.")
    finally:
        if bundle is not None:
            bundle.disconnect()


if __name__ == "__main__":
    main()
