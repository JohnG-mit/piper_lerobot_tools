#!/usr/bin/env python3
"""Convert Piper teaching raw episodes into a LeRobotDataset.

The source raw format is produced by record_piper_teach.py. The output format
is the LeRobot v3 parquet/video layout used by the local LeRobot 0.5.x tree.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np


CAMERA_KEYS = ("pika_rgb", "pika_fisheye", "global_d435i")
STATE_NAMES = (
    "joint1.pos",
    "joint2.pos",
    "joint3.pos",
    "joint4.pos",
    "joint5.pos",
    "joint6.pos",
    "gripper.width_m",
)


def add_import_root(import_root: Path) -> None:
    if str(import_root) not in sys.path:
        sys.path.insert(0, str(import_root))


def import_lerobot(lerobot_root: Path):
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError:
        add_import_root(lerobot_root / "src")
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    return LeRobotDataset


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, start=1):
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise ValueError(f"Invalid JSON in {path}:{line_no}: {exc}") from exc
    return rows


def discover_episodes(raw_root: Path) -> list[Path]:
    episodes = []
    for path in raw_root.iterdir():
        if path.is_dir() and path.name.startswith("episode_"):
            if (path / "frames.jsonl").is_file() and (path / "meta.json").is_file():
                episodes.append(path)
    return sorted(episodes)


def state_from_row(row: dict[str, Any]) -> np.ndarray:
    joints = row.get("leader_joints")
    if joints is None:
        joints = row.get("joint_angles")
    if joints is None or len(joints) != 6:
        raise ValueError(f"Expected 6 leader joints, got {joints}")
    gripper_width = row.get("gripper_width_m")
    if gripper_width is None:
        if "gripper_width_mm" not in row:
            raise ValueError("Missing gripper_width_m/gripper_width_mm")
        gripper_width = float(row["gripper_width_mm"]) / 1000.0
    return np.asarray([*joints, float(gripper_width)], dtype=np.float32)


def load_image(path: Path, width: int, height: int) -> np.ndarray:
    image_bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image_bgr is None:
        raise FileNotFoundError(f"Failed to read image: {path}")
    if image_bgr.shape[1] != width or image_bgr.shape[0] != height:
        image_bgr = cv2.resize(image_bgr, (width, height), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)


def make_features(width: int, height: int, use_videos: bool) -> dict[str, dict]:
    features: dict[str, dict] = {
        "observation.state": {
            "dtype": "float32",
            "shape": (len(STATE_NAMES),),
            "names": list(STATE_NAMES),
        },
        "action": {
            "dtype": "float32",
            "shape": (len(STATE_NAMES),),
            "names": list(STATE_NAMES),
        },
    }
    for key in CAMERA_KEYS:
        features[f"observation.images.{key}"] = {
            "dtype": "video" if use_videos else "image",
            "shape": (3, height, width),
            "names": ["channels", "height", "width"],
        }
    return features


def validate_raw_episode(ep_dir: Path, rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    valid_rows: list[dict[str, Any]] = []
    for idx, row in enumerate(rows):
        images = row.get("images", {})
        missing_keys = [key for key in CAMERA_KEYS if key not in images]
        if missing_keys:
            raise ValueError(f"{ep_dir.name} frame {idx} missing image keys: {missing_keys}")
        for key in CAMERA_KEYS:
            image_path = ep_dir / images[key]
            if not image_path.is_file():
                raise FileNotFoundError(f"{ep_dir.name} frame {idx} missing {key}: {image_path}")
        state_from_row(row)
        valid_rows.append(row)
    if len(valid_rows) == 0:
        raise ValueError(f"{ep_dir} has no valid frames")
    return valid_rows


def add_episode_to_dataset(
    dataset: Any,
    ep_dir: Path,
    width: int,
    height: int,
    action_shift_frames: int,
    task_override: str | None,
    parallel_encoding: bool,
) -> int:
    meta = load_json(ep_dir / "meta.json")
    rows = validate_raw_episode(ep_dir, load_jsonl(ep_dir / "frames.jsonl"))
    states = [state_from_row(row) for row in rows]
    task = task_override if task_override is not None else meta.get("task", "null")

    for frame_idx, row in enumerate(rows):
        action_idx = min(frame_idx + action_shift_frames, len(states) - 1)
        frame = {
            "task": task,
            "observation.state": states[frame_idx],
            "action": states[action_idx],
        }
        for camera_key in CAMERA_KEYS:
            image_rel = Path(row["images"][camera_key])
            frame[f"observation.images.{camera_key}"] = load_image(ep_dir / image_rel, width, height)
        dataset.add_frame(frame)

    dataset.save_episode(parallel_encoding=parallel_encoding)
    return len(rows)


def write_conversion_manifest(
    root: Path,
    raw_root: Path,
    repo_id: str,
    episodes: list[Path],
    frame_counts: list[int],
    args: argparse.Namespace,
) -> None:
    manifest = {
        "raw_root": str(raw_root),
        "repo_id": repo_id,
        "robot_type": args.robot_type,
        "fps": args.fps,
        "image_width": args.image_width,
        "image_height": args.image_height,
        "action_shift_frames": args.action_shift_frames,
        "camera_keys": list(CAMERA_KEYS),
        "state_names": list(STATE_NAMES),
        "episodes": [
            {"raw_episode": ep.name, "frames": count} for ep, count in zip(episodes, frame_counts, strict=True)
        ],
    }
    out_path = root / "meta" / "piper_conversion_manifest.json"
    out_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert Piper raw teaching data to LeRobotDataset.")
    parser.add_argument("--raw-root", type=Path, required=True)
    parser.add_argument("--root", type=Path, required=True, help="Output LeRobot dataset root.")
    parser.add_argument("--repo-id", type=str, required=True)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--image-width", type=int, default=640)
    parser.add_argument("--image-height", type=int, default=480)
    parser.add_argument("--action-shift-frames", type=int, default=1)
    parser.add_argument("--task", type=str, default=None, help="Override every episode task string.")
    parser.add_argument("--robot-type", type=str, default="piper_pika")
    parser.add_argument("--lerobot-root", type=Path, default=Path("/home/dhy/lerobot"))
    parser.add_argument("--overwrite", action="store_true", help="Delete and recreate --root if it exists.")
    parser.add_argument("--no-videos", action="store_true", help="Store images instead of MP4 videos.")
    parser.add_argument("--image-writer-processes", type=int, default=0)
    parser.add_argument("--image-writer-threads", type=int, default=4)
    parser.add_argument("--encoder-threads", type=int, default=None)
    parser.add_argument("--no-parallel-encoding", action="store_true")
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    args.raw_root = args.raw_root.expanduser().resolve()
    args.root = args.root.expanduser().resolve()
    args.lerobot_root = args.lerobot_root.expanduser().resolve()
    if not args.raw_root.is_dir():
        raise FileNotFoundError(f"Raw root does not exist: {args.raw_root}")
    if args.fps <= 0:
        raise ValueError("--fps must be positive")
    if args.image_width <= 0 or args.image_height <= 0:
        raise ValueError("--image-width and --image-height must be positive")
    if args.action_shift_frames < 0:
        raise ValueError("--action-shift-frames must be >= 0")
    if args.root.exists():
        if not args.overwrite:
            raise FileExistsError(f"{args.root} already exists. Use --overwrite to replace it.")
        shutil.rmtree(args.root)


def main() -> None:
    args = parse_args()
    validate_args(args)
    episodes = discover_episodes(args.raw_root)
    if not episodes:
        raise ValueError(f"No raw episodes found under {args.raw_root}")

    LeRobotDataset = import_lerobot(args.lerobot_root)
    dataset = LeRobotDataset.create(
        repo_id=args.repo_id,
        fps=args.fps,
        features=make_features(args.image_width, args.image_height, use_videos=not args.no_videos),
        root=args.root,
        robot_type=args.robot_type,
        use_videos=not args.no_videos,
        image_writer_processes=args.image_writer_processes,
        image_writer_threads=args.image_writer_threads,
        encoder_threads=args.encoder_threads,
    )

    frame_counts: list[int] = []
    try:
        for ep_dir in episodes:
            count = add_episode_to_dataset(
                dataset=dataset,
                ep_dir=ep_dir,
                width=args.image_width,
                height=args.image_height,
                action_shift_frames=args.action_shift_frames,
                task_override=args.task,
                parallel_encoding=not args.no_parallel_encoding,
            )
            frame_counts.append(count)
            print(f"[convert] {ep_dir.name}: {count} frames")
    finally:
        dataset.finalize()

    write_conversion_manifest(args.root, args.raw_root, args.repo_id, episodes, frame_counts, args)
    print(f"[convert] Wrote LeRobot dataset to {args.root}")
    print(f"[convert] Repo id: {args.repo_id}, episodes: {len(frame_counts)}, frames: {sum(frame_counts)}")


if __name__ == "__main__":
    main()
