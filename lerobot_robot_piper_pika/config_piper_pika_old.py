from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig
from lerobot.teleoperators.config import TeleoperatorConfig


def _six_ones() -> list[float]:
    return [1.0] * 6


def _six_zeros() -> list[float]:
    return [0.0] * 6


@TeleoperatorConfig.register_subclass("piper_pika_leader")
@dataclass
class PiperPikaLeaderConfig(TeleoperatorConfig):
    """Configuration for the hand-operated Piper + Pika leader."""

    can_channel: str = "can0"
    can_interface: str = "socketcan"
    firmware_version: str = "v183"
    bitrate: int = 1_000_000
    timeout: float = 1.0
    enable_check_can: bool = True
    receive_own_messages: bool = False
    local_loopback: bool = False

    pika_gripper_port: str = "/dev/ttyUSB82"
    gripper_range_mm: tuple[float, float] = (0.0, 90.0)
    gripper_source: str = "pika_gripper_motor_position"
    gripper_motor_position_range_rad: tuple[float, float] = (0.0, 1.5404)

    control_fps: int = 30
    joint_alpha: float = 0.35
    max_joint_speed_rad_s: float = 0.8
    max_gripper_speed_mm_s: float = 0.15
    joint_signs: list[float] = field(default_factory=_six_ones)
    joint_offsets_rad: list[float] = field(default_factory=_six_zeros)
    feedback_timeout_s: float = 1.0
    feedback_poll_interval_s: float = 0.005
    prime_piper_feedback_on_connect: bool = True
    piper_prime_request_timeout_s: float = 0.25
    piper_prime_settle_s: float = 0.2

    pyagxarm_root: Path = Path("/home/dhy/pyAgxArm")
    piper_sdk_root: Path = Path("/home/dhy/piper_sdk")
    pika_sdk_root: Path = Path("/home/dhy/pika_sdk")

    def __post_init__(self) -> None:
        if len(self.joint_signs) != 6:
            raise ValueError("joint_signs must contain 6 values.")
        if len(self.joint_offsets_rad) != 6:
            raise ValueError("joint_offsets_rad must contain 6 values.")
        if self.control_fps <= 0:
            raise ValueError("control_fps must be positive.")
        if not 0.0 < self.joint_alpha <= 1.0:
            raise ValueError("joint_alpha must be in (0, 1].")
        if self.max_joint_speed_rad_s <= 0:
            raise ValueError("max_joint_speed_rad_s must be positive.")
        if self.max_gripper_speed_mm_s <= 0:
            raise ValueError("max_gripper_speed_mm_s must be positive.")
        if self.feedback_timeout_s <= 0:
            raise ValueError("feedback_timeout_s must be positive.")
        if self.feedback_poll_interval_s <= 0:
            raise ValueError("feedback_poll_interval_s must be positive.")
        if self.piper_prime_request_timeout_s <= 0:
            raise ValueError("piper_prime_request_timeout_s must be positive.")
        if self.piper_prime_settle_s < 0:
            raise ValueError("piper_prime_settle_s must be non-negative.")
        if len(self.gripper_range_mm) != 2 or self.gripper_range_mm[0] > self.gripper_range_mm[1]:
            raise ValueError("gripper_range_mm must be a (min, max) pair.")
        if self.gripper_source not in {"pika_gripper_motor_position", "pika_gripper_distance"}:
            raise ValueError("gripper_source must be one of: pika_gripper_motor_position, pika_gripper_distance.")
        if (
            len(self.gripper_motor_position_range_rad) != 2
            or self.gripper_motor_position_range_rad[0] == self.gripper_motor_position_range_rad[1]
        ):
            raise ValueError("gripper_motor_position_range_rad must be two distinct values.")


@RobotConfig.register_subclass("piper_pika_follower")
@dataclass
class PiperPikaFollowerConfig(RobotConfig):
    """Configuration for the task-side Piper + Pika follower."""

    can_channel: str = "can1"
    can_interface: str = "socketcan"
    firmware_version: str = "v183"
    bitrate: int = 1_000_000
    timeout: float = 1.0
    enable_check_can: bool = True
    receive_own_messages: bool = False
    local_loopback: bool = False

    pika_gripper_port: str = "/dev/ttyUSB81"
    gripper_range_mm: tuple[float, float] = (0.0, 90.0)

    max_start_delta_rad: float = 0.35
    piper_prepare_motion_mode: str = "j"
    piper_move_speed_percent: int = 50
    piper_prepare_settle_s: float = 0.5
    piper_enable_timeout_s: float = 5.0
    piper_enable_retry_interval_s: float = 0.05
    gripper_enable_settle_s: float = 0.2
    feedback_timeout_s: float = 1.0
    feedback_poll_interval_s: float = 0.005
    prime_piper_feedback_on_connect: bool = True
    piper_prime_request_timeout_s: float = 0.25
    piper_prime_settle_s: float = 0.2
    wait_for_enter_before_start: bool = True
    start_ready_message: str = (
        "Piper+Pika teleoperation is ready. Check the workspace, keep the emergency stop reachable, "
        "then press ENTER to start."
    )

    pyagxarm_root: Path = Path("/home/dhy/pyAgxArm")
    piper_sdk_root: Path = Path("/home/dhy/piper_sdk")
    pika_sdk_root: Path = Path("/home/dhy/pika_sdk")
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self) -> None:
        super().__post_init__()
        if len(self.gripper_range_mm) != 2 or self.gripper_range_mm[0] > self.gripper_range_mm[1]:
            raise ValueError("gripper_range_mm must be a (min, max) pair.")
        if self.max_start_delta_rad <= 0:
            raise ValueError("max_start_delta_rad must be positive.")
        if self.piper_prepare_motion_mode not in {"none", "j", "js"}:
            raise ValueError("piper_prepare_motion_mode must be one of: none, j, js.")
        if not 0 <= self.piper_move_speed_percent <= 100:
            raise ValueError("piper_move_speed_percent must be in [0, 100].")
        if self.piper_prepare_settle_s < 0:
            raise ValueError("piper_prepare_settle_s must be non-negative.")
        if self.piper_enable_timeout_s <= 0:
            raise ValueError("piper_enable_timeout_s must be positive.")
        if self.piper_enable_retry_interval_s <= 0:
            raise ValueError("piper_enable_retry_interval_s must be positive.")
        if self.gripper_enable_settle_s < 0:
            raise ValueError("gripper_enable_settle_s must be non-negative.")
        if self.feedback_timeout_s <= 0:
            raise ValueError("feedback_timeout_s must be positive.")
        if self.feedback_poll_interval_s <= 0:
            raise ValueError("feedback_poll_interval_s must be positive.")
        if self.piper_prime_request_timeout_s <= 0:
            raise ValueError("piper_prime_request_timeout_s must be positive.")
        if self.piper_prime_settle_s < 0:
            raise ValueError("piper_prime_settle_s must be non-negative.")
