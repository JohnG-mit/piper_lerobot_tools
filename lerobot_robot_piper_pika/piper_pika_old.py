from __future__ import annotations

import importlib
import logging
import math
import sys
import threading
import time
from collections.abc import Callable
from functools import cached_property
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from lerobot.cameras import make_cameras_from_configs
from lerobot.cameras.camera import Camera
from lerobot.cameras.configs import ColorMode, Cv2Backends
from lerobot.cameras.opencv import OpenCVCameraConfig
from lerobot.cameras.utils import get_cv2_rotation
from lerobot.robots.robot import Robot
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.types import RobotAction, RobotObservation
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_piper_pika_old import PiperPikaFollowerConfig, PiperPikaLeaderConfig

logger = logging.getLogger(__name__)

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_NAME = "gripper.width_mm"
ACTION_NAMES = tuple(f"{joint}.pos" for joint in JOINT_NAMES) + (GRIPPER_NAME,)

PIPER_JOINT_LIMITS_RAD = {
    "joint1": (-2.617994, 2.617994),
    "joint2": (0.0, 3.141593),
    "joint3": (-2.967060, 0.0),
    "joint4": (-1.745330, 1.745330),
    "joint5": (-1.221730, 1.221730),
    "joint6": (-2.094396, 2.094396),
}

GRIPPER_COMMAND_DEADBAND_MM = 0.01
GRIPPER_COMMAND_RESEND_S = 0.2
PIPER_RAD_TO_MDEG = 180.0 * 1000.0 / math.pi
PIPER_MDEG_TO_RAD = math.pi / (180.0 * 1000.0)

'''
0x00	全部正常且驱动器失能
0x01	电压过低
0x02	电机过温
0x04	驱动器电机过流
0x08	驱动器过温
0x10	传感器状态异常
0x20	驱动器错误状态
0x40	驱动器使能姿态
0x80	已经回零 或 已经回过零
'''
class MOTOR_STATUS:
    DISABLED = 0x00
    UNDER_VOLTAGE = 0x01
    OVER_TEMPERATURE = 0x02
    OVER_CURRENT = 0x04
    DRIVER_OVER_TEMPERATURE = 0x08
    SENSOR_ERROR = 0x10
    DRIVER_ERROR = 0x20
    ENABLED = 0x40
    HOMED_OR_ALREADY_HOMED = 0x80


def _clip(value: float, lower: float, upper: float) -> float:
    return min(max(float(value), lower), upper)


def _add_import_root(path: Path) -> None:
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)


def _load_old_piper_sdk(piper_sdk_root: Path) -> Any:
    _add_import_root(piper_sdk_root)
    existing = sys.modules.get("piper_sdk")
    if existing is not None:
        module_file = getattr(existing, "__file__", "")
        try:
            if piper_sdk_root.resolve() not in Path(module_file).resolve().parents:
                logger.warning("piper_sdk already loaded from %s, not %s.", module_file, piper_sdk_root)
        except (OSError, ValueError):
            logger.warning("piper_sdk already loaded from %s.", module_file)
    return importlib.import_module("piper_sdk")


def _load_pika_gripper(pika_sdk_root: Path) -> type:
    try:
        module = importlib.import_module("pika")
    except ImportError:
        _add_import_root(pika_sdk_root)
        module = importlib.import_module("pika")
    return module.gripper


def _create_piper_arm(config: Any) -> Any:
    return OldPiperArmAdapter(config)


def _is_arm_connected(arm: Any) -> bool:
    is_connected = getattr(arm, "is_connected", False)
    return bool(is_connected() if callable(is_connected) else is_connected)


def _feedback_to_list(feedback: Any, label: str, expected_len: int = 6) -> list[float]:
    if feedback is None:
        raise RuntimeError(f"Missing Piper {label} feedback.")
    payload = getattr(feedback, "msg", feedback)
    if payload is None:
        raise RuntimeError(f"Missing Piper {label} payload.")
    values = [float(value) for value in payload]
    if len(values) != expected_len:
        raise RuntimeError(f"Expected {expected_len} Piper {label} values, got {len(values)}.")
    return values


def _action_features() -> dict[str, type]:
    return {name: float for name in ACTION_NAMES}


def _clipped_joints(joints: list[float]) -> list[float]:
    return [
        _clip(value, *PIPER_JOINT_LIMITS_RAD[joint])
        for joint, value in zip(JOINT_NAMES, joints, strict=True)
    ]


def _rad_to_mdeg(value: float) -> int:
    return round(float(value) * PIPER_RAD_TO_MDEG)


def _mdeg_to_rad(value: float) -> float:
    return float(value) * PIPER_MDEG_TO_RAD


def _old_sdk_joint_payload_to_rad(payload: Any, prefix: str) -> list[float]:
    return [_mdeg_to_rad(getattr(payload, f"{prefix}_{idx}")) for idx in range(1, 7)]


class OldPiperArmAdapter:
    """Small compatibility layer over the legacy piper_sdk C_PiperInterface_V2."""

    def __init__(self, config: Any):
        self.config = config
        self._piper: Any | None = None

    @property
    def is_connected(self) -> bool:
        if self._piper is None:
            return False
        getter = getattr(self._piper, "get_connect_status", None)
        return bool(getter() if callable(getter) else False)

    def connect(self) -> None:
        if self.config.can_interface != "socketcan":
            raise ValueError("Legacy Piper SDK adapter only supports can_interface='socketcan'.")
        if self.config.bitrate != 1_000_000:
            logger.warning("Legacy Piper SDK expects 1Mbps CAN; config bitrate=%s.", self.config.bitrate)

        sdk = _load_old_piper_sdk(self.config.piper_sdk_root)
        interface_cls = getattr(sdk, "C_PiperInterface_V2")
        self._piper = interface_cls(
            can_name=self.config.can_channel,
            judge_flag=self.config.enable_check_can,
            can_auto_init=True,
            dh_is_offset=1,
            start_sdk_joint_limit=False,
            start_sdk_gripper_limit=False,
        )
        self._piper.ConnectPort(
            can_init=False,
            piper_init=bool(getattr(self.config, "prime_piper_feedback_on_connect", True)),
            start_thread=True,
        )
        settle_s = float(getattr(self.config, "piper_prime_settle_s", 0.0))
        if settle_s > 0:
            time.sleep(settle_s)

    def disconnect(self) -> None:
        if self._piper is None:
            return
        self._piper.DisconnectPort()
        self._piper = None

    def set_leader_mode(self) -> None:
        self._require_piper().MasterSlaveConfig(0xFA, 0, 0, 0)

    def set_follower_mode(self) -> None:
        self._require_piper().MasterSlaveConfig(0xFC, 0, 0, 0)

    def set_move_j_position_mode(self, speed_percent: int) -> None:
        self._require_piper().MotionCtrl_2(0x01, 0x01, int(speed_percent), 0x00)

    def enable_all(self) -> bool:
        return bool(self._require_piper().EnablePiper())

    def disable_all(self) -> bool:
        piper = self._require_piper()
        piper.DisableArm(7)
        time.sleep(0.05)
        return not any(bool(value) for value in piper.GetArmEnableStatus())

    def get_joints_enable_status_list(self) -> list[bool]:
        return [bool(value) for value in self._require_piper().GetArmEnableStatus()]

    def get_arm_status(self) -> Any:
        return self._require_piper().GetArmStatus()

    def get_joint_angles(self) -> list[float] | None:
        feedback = self._require_piper().GetArmJointMsgs()
        if feedback is None or getattr(feedback, "time_stamp", 0.0) <= 0:
            return None
        return _old_sdk_joint_payload_to_rad(feedback.joint_state, "joint")

    def get_leader_joint_angles(self) -> list[float] | None:
        feedback = self._require_piper().GetArmJointCtrl()
        if feedback is None or getattr(feedback, "time_stamp", 0.0) <= 0:
            return None
        return _old_sdk_joint_payload_to_rad(feedback.joint_ctrl, "joint")

    def move_j(self, joints: list[float], speed_percent: int) -> None:
        piper = self._require_piper()
        piper.MotionCtrl_2(0x01, 0x01, int(speed_percent), 0x00)
        piper.JointCtrl(*[_rad_to_mdeg(joint) for joint in joints])

    def move_leader_follower_to_home(self) -> None:
        self._require_piper().ReqMasterArmMoveToHome(2)

    def restore_leader_drag_mode(self) -> None:
        self._require_piper().ReqMasterArmMoveToHome(0)

    def _require_piper(self) -> Any:
        if self._piper is None:
            raise RuntimeError("Piper arm is not connected.")
        return self._piper


class LenientOpenCVCamera(Camera):
    """OpenCV camera that resizes frames instead of failing on UVC mode mismatch."""

    def __init__(self, config: OpenCVCameraConfig):
        super().__init__(config)
        self.config = config
        self.index_or_path = config.index_or_path
        self.color_mode = config.color_mode
        self.warmup_s = config.warmup_s
        self.rotation = get_cv2_rotation(config.rotation)
        self.backend = int(config.backend)
        if self.backend == int(Cv2Backends.ANY):
            self.backend = cv2.CAP_V4L2

        self.videocapture: cv2.VideoCapture | None = None
        self.thread: threading.Thread | None = None
        self.stop_event: threading.Event | None = None
        self.frame_lock = threading.Lock()
        self.new_frame_event = threading.Event()
        self.latest_frame: np.ndarray | None = None
        self.latest_timestamp: float | None = None

    def __str__(self) -> str:
        return f"{self.__class__.__name__}({self.index_or_path})"

    @property
    def is_connected(self) -> bool:
        return isinstance(self.videocapture, cv2.VideoCapture) and self.videocapture.isOpened()

    @staticmethod
    def find_cameras() -> list[dict[str, Any]]:
        return []

    def connect(self, warmup: bool = True) -> None:
        cv2.setNumThreads(1)
        source = str(self.index_or_path) if isinstance(self.index_or_path, Path) else self.index_or_path
        self.videocapture = cv2.VideoCapture(source, self.backend)
        if not self.videocapture.isOpened():
            self.videocapture.release()
            self.videocapture = None
            raise ConnectionError(f"Failed to open {self}.")

        self._configure_best_effort()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

        if warmup and self.warmup_s > 0:
            deadline = time.perf_counter() + float(self.warmup_s)
            while time.perf_counter() < deadline:
                try:
                    self.async_read(timeout_ms=200)
                    break
                except TimeoutError:
                    continue
            with self.frame_lock:
                if self.latest_frame is None:
                    raise ConnectionError(f"{self} failed to capture frames during warmup.")

        logger.info("%s connected.", self)

    def read(self) -> np.ndarray:
        return self.async_read(timeout_ms=10000)

    def async_read(self, timeout_ms: float = 200) -> np.ndarray:
        if self.thread is None or not self.thread.is_alive():
            raise RuntimeError(f"{self} read thread is not running.")
        if not self.new_frame_event.wait(timeout=timeout_ms / 1000.0):
            raise TimeoutError(f"Timed out waiting for frame from {self} after {timeout_ms} ms.")
        with self.frame_lock:
            frame = self.latest_frame
            self.new_frame_event.clear()
        if frame is None:
            raise RuntimeError(f"Internal error: Event set but no frame available for {self}.")
        return frame

    def read_latest(self, max_age_ms: int = 500) -> np.ndarray:
        if self.thread is None or not self.thread.is_alive():
            raise RuntimeError(f"{self} read thread is not running.")
        with self.frame_lock:
            frame = self.latest_frame
            timestamp = self.latest_timestamp
        if frame is None or timestamp is None:
            raise RuntimeError(f"{self} has not captured any frames yet.")
        age_ms = (time.perf_counter() - timestamp) * 1e3
        if age_ms > max_age_ms:
            raise TimeoutError(f"{self} latest frame is too old: {age_ms:.1f} ms.")
        return frame

    def disconnect(self) -> None:
        if self.stop_event is not None:
            self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            self.thread = None
        self.stop_event = None

        if self.videocapture is not None:
            self.videocapture.release()
            self.videocapture = None
        with self.frame_lock:
            self.latest_frame = None
            self.latest_timestamp = None
            self.new_frame_event.clear()
        logger.info("%s disconnected.", self)

    def _configure_best_effort(self) -> None:
        assert self.videocapture is not None

        fourcc = self.config.fourcc or "MJPG"
        self.videocapture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        if self.width is not None:
            self.videocapture.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
        if self.height is not None:
            self.videocapture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
        if self.fps is not None:
            self.videocapture.set(cv2.CAP_PROP_FPS, float(self.fps))

        actual_width = int(round(self.videocapture.get(cv2.CAP_PROP_FRAME_WIDTH)))
        actual_height = int(round(self.videocapture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        actual_fps = self.videocapture.get(cv2.CAP_PROP_FPS)
        if (self.width and actual_width != self.width) or (self.height and actual_height != self.height):
            logger.warning(
                "%s is outputting %sx%s instead of requested %sx%s; frames will be resized.",
                self,
                actual_width,
                actual_height,
                self.width,
                self.height,
            )
        if self.fps and actual_fps and abs(actual_fps - self.fps) > 1e-3:
            logger.warning("%s reports fps=%s instead of requested fps=%s.", self, actual_fps, self.fps)

    def _read_loop(self) -> None:
        assert self.videocapture is not None
        assert self.stop_event is not None

        failure_count = 0
        while not self.stop_event.is_set():
            ok, frame = self.videocapture.read()
            if not ok or frame is None:
                failure_count += 1
                if failure_count > 30:
                    logger.error("%s failed to read frames repeatedly; stopping read thread.", self)
                    break
                time.sleep(0.01)
                continue

            failure_count = 0
            processed = self._process_frame(frame)
            with self.frame_lock:
                self.latest_frame = processed
                self.latest_timestamp = time.perf_counter()
                self.new_frame_event.set()

    def _process_frame(self, frame: np.ndarray) -> np.ndarray:
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise RuntimeError(f"{self} expected 3-channel frame, got shape {frame.shape}.")

        processed = frame
        if self.width is not None and self.height is not None:
            if processed.shape[1] != self.width or processed.shape[0] != self.height:
                processed = cv2.resize(processed, (int(self.width), int(self.height)), interpolation=cv2.INTER_AREA)

        if self.color_mode == ColorMode.RGB:
            processed = cv2.cvtColor(processed, cv2.COLOR_BGR2RGB)
        elif self.color_mode != ColorMode.BGR:
            raise ValueError(f"Invalid color mode: {self.color_mode}")

        if self.rotation in [cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE, cv2.ROTATE_180]:
            processed = cv2.rotate(processed, self.rotation)
        return processed


def _make_follower_cameras(camera_configs: dict[str, Any]) -> dict[str, Camera]:
    cameras: dict[str, Camera] = {}
    for key, cfg in camera_configs.items():
        if cfg.type == "opencv":
            cameras[key] = LenientOpenCVCamera(cfg)
        else:
            cameras[key] = make_cameras_from_configs({key: cfg})[key]
    return cameras


class PiperPikaLeader(Teleoperator):
    """Hand-operated Piper + Pika teleoperator."""

    config_class = PiperPikaLeaderConfig
    name = "piper_pika_leader"

    def __init__(self, config: PiperPikaLeaderConfig):
        super().__init__(config)
        self.config = config
        self._arm: Any | None = None
        self._gripper: Any | None = None
        self._last_action_time: float | None = None
        self._last_joints: list[float] | None = None
        self._last_gripper_mm: float | None = None

    @property
    def action_features(self) -> dict[str, type]:
        return _action_features()

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        arm_ok = self._arm is not None and _is_arm_connected(self._arm)
        gripper_ok = self._gripper is not None and bool(getattr(self._gripper, "is_connected", False))
        return arm_ok and gripper_ok

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        try:
            self._arm = _create_piper_arm(self.config)
            self._arm.connect()
            self._arm.set_leader_mode()

            gripper_cls = _load_pika_gripper(self.config.pika_sdk_root)
            self._gripper = gripper_cls(port=self.config.pika_gripper_port)
            if not self._gripper.connect():
                raise RuntimeError(f"Failed to connect leader Pika gripper: {self.config.pika_gripper_port}")
            # for _ in range(3):
            #     status_str = self._gripper.get_status_raw()
            #     status = int(status_str, 16)
            #     if status == MOTOR_STATUS.DISABLED:
            #         break
            #     self._gripper.disable()
            #     time.sleep(0.5)
            # if not (status == MOTOR_STATUS.DISABLED):
            #     raise RuntimeError("Failed to DISABLE leader Pika gripper.")
            # time.sleep(0.1)

            self.configure()
        except Exception:
            self._disconnect_resources()
            raise
        logger.info("%s connected.", self)

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        self._last_action_time = None
        self._last_joints = None
        self._last_gripper_mm = None

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        assert self._arm is not None

        now = time.perf_counter()
        dt = self._control_dt(now)

        leader_feedback = self._wait_for_feedback("leader joint angles", self._arm.get_leader_joint_angles)
        leader_joints = _feedback_to_list(leader_feedback, "leader joint angle")
        mapped = [
            float(sign) * joint + float(offset)
            for sign, joint, offset in zip(
                self.config.joint_signs, leader_joints, self.config.joint_offsets_rad, strict=True
            )
        ]
        target_joints = self._filter_and_limit_joints(_clipped_joints(mapped), dt)

        target_gripper_mm = self._read_gripper_width_mm()
        # target_gripper_mm = self._filter_and_limit_gripper(gripper_mm, dt)

        self._last_action_time = now
        self._last_joints = target_joints
        self._last_gripper_mm = target_gripper_mm

        return {
            **{name: value for name, value in zip(ACTION_NAMES[:-1], target_joints, strict=True)},
            GRIPPER_NAME: target_gripper_mm,
        }

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        del feedback
        return None

    @check_if_not_connected
    def disconnect(self) -> None:
        self._disconnect_resources()
        logger.info("%s disconnected.", self)

    def _disconnect_resources(self) -> None:
        if self._gripper is not None:
            try:
                self._gripper.disable()
                time.sleep(0.1)
                self._gripper.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect leader Pika gripper: %s", exc)
            self._gripper = None

        if self._arm is not None:
            try:
                move_home = getattr(self._arm, "move_leader_follower_to_home", None)
                if callable(move_home):
                    move_home()
            except Exception as exc:
                logger.warning("Failed to get move_leader_follower_to_home method: %s", exc)
            try:
                restore = getattr(self._arm, "restore_leader_drag_mode", None)
                if callable(restore):
                    restore()
            except Exception as exc:
                logger.warning("Failed to restore leader Piper drag mode: %s", exc)
            try:
                self._arm.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect leader Piper: %s", exc)
            self._arm = None

    def _control_dt(self, now: float) -> float:
        expected = 1.0 / float(self.config.control_fps)
        if self._last_action_time is None:
            return expected
        return min(max(now - self._last_action_time, 1e-3), expected * 2.0)

    def _filter_and_limit_joints(self, target: list[float], dt: float) -> list[float]:
        if self._last_joints is None:
            return target

        alpha = float(self.config.joint_alpha)
        max_step = float(self.config.max_joint_speed_rad_s) * dt
        limited: list[float] = []
        for joint_name, present, raw_target in zip(JOINT_NAMES, self._last_joints, target, strict=True):
            filtered = present + alpha * (raw_target - present)
            filtered = _clip(filtered, present - max_step, present + max_step)
            limited.append(_clip(filtered, *PIPER_JOINT_LIMITS_RAD[joint_name]))
        return limited

    def _filter_and_limit_gripper(self, target_mm: float, dt: float) -> float:
        lower, upper = self.config.gripper_range_mm
        target_mm = _clip(target_mm, lower, upper)
        if self._last_gripper_mm is None:
            return target_mm
        max_step = float(self.config.max_gripper_speed_mm_s) * dt
        return _clip(target_mm, self._last_gripper_mm - max_step, self._last_gripper_mm + max_step)

    def _read_gripper_width_mm(self) -> float:
        lower, upper = self.config.gripper_range_mm
        if self.config.gripper_source == "pika_gripper_distance":
            assert self._gripper is not None
            width_mm = float(self._gripper.get_gripper_distance())
            return _clip(width_mm, lower, upper)

        if self.config.gripper_source == "pika_gripper_motor_position":
            assert self._gripper is not None
            closed_rad, open_rad = self.config.gripper_motor_position_range_rad
            position_rad = float(self._gripper.get_motor_position())
            normalized = (position_rad - closed_rad) / (open_rad - closed_rad)
            return lower + _clip(normalized, 0.0, 1.0) * (upper - lower)

        raise ValueError(f"Unsupported leader gripper_source: {self.config.gripper_source!r}")

    def _wait_for_feedback(self, label: str, getter: Callable[[], Any]) -> Any:
        deadline = time.monotonic() + self.config.feedback_timeout_s
        last_value = None
        while time.monotonic() < deadline:
            last_value = getter()
            if last_value is not None:
                return last_value
            time.sleep(self.config.feedback_poll_interval_s)
        raise RuntimeError(
            f"Timed out after {self.config.feedback_timeout_s:.3f}s waiting for leader Piper {label}."
        )


class PiperPikaFollower(Robot):
    """Task-side Piper + Pika follower robot."""

    config_class = PiperPikaFollowerConfig
    name = "piper_pika_follower"

    def __init__(self, config: PiperPikaFollowerConfig):
        super().__init__(config)
        self.config = config
        self._arm: Any | None = None
        self._gripper: Any | None = None
        self._start_checked = False
        self._last_gripper_command_mm: float | None = None
        self._last_gripper_command_time: float | None = None
        self.cameras = _make_follower_cameras(config.cameras)

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        camera_features = {
            key: (camera_config.height, camera_config.width, 3)
            for key, camera_config in self.config.cameras.items()
        }
        return {**_action_features(), **camera_features}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return _action_features()

    @property
    def is_connected(self) -> bool:
        arm_ok = self._arm is not None and _is_arm_connected(self._arm)
        gripper_ok = self._gripper is not None and bool(getattr(self._gripper, "is_connected", False))
        cameras_ok = all(camera.is_connected for camera in self.cameras.values())
        return arm_ok and gripper_ok and cameras_ok

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        try:            
            self._arm = _create_piper_arm(self.config)
            self._arm.connect()
            self.configure()

            gripper_cls = _load_pika_gripper(self.config.pika_sdk_root)
            self._gripper = gripper_cls(port=self.config.pika_gripper_port)
            if not self._gripper.connect():
                raise RuntimeError(f"Failed to connect follower Pika gripper: {self.config.pika_gripper_port}")
            self._enable_follower_gripper()

            for camera in self.cameras.values():
                camera.connect()
        except Exception:
            self._disconnect_resources()
            raise
        logger.info("%s connected.", self)
        self._wait_until_user_starts_teleop()

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        assert self._arm is not None
        self._prepare_piper_control_mode()
        self._enable_piper_with_retry()
        arm_status_text = self._format_arm_status()
        logger.info("Follower Piper status after enable: %s", arm_status_text)
        self._start_checked = False
        self._last_gripper_command_mm = None
        self._last_gripper_command_time = None

    def _wait_until_user_starts_teleop(self) -> None:
        message = self.config.start_ready_message.strip()
        if self.config.wait_for_enter_before_start:
            if not sys.stdin.isatty():
                logger.warning(
                    "Teleoperation start prompt skipped because stdin is not interactive: %s",
                    message,
                )
                print(f"[piper_pika] {message}", flush=True)
                print("[piper_pika] stdin is not interactive; starting immediately.", flush=True)
                return
            print("", flush=True)
            input(f"[piper_pika] {message} ")
            print("[piper_pika] Starting teleoperation now.", flush=True)
            return

        print(f"[piper_pika] {message}", flush=True)
        print("[piper_pika] Starting teleoperation now.", flush=True)

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        assert self._arm is not None
        assert self._gripper is not None

        joints = self._read_joint_angles()
        obs: RobotObservation = {
            **{name: value for name, value in zip(ACTION_NAMES[:-1], joints, strict=True)},
            GRIPPER_NAME: self._read_gripper_width_mm(),
        }
        for camera_key, camera in self.cameras.items():
            obs[camera_key] = camera.read_latest()
        return obs

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        assert self._arm is not None
        assert self._gripper is not None

        target_joints = [float(action[name]) for name in ACTION_NAMES[:-1]]
        self._validate_joint_limits(target_joints)
        if not self._start_checked:
            self._check_start_delta(target_joints)

        target_gripper_mm = float(action[GRIPPER_NAME])
        lower, upper = self.config.gripper_range_mm
        if not lower <= target_gripper_mm <= upper:
            raise ValueError(
                f"Follower gripper target {target_gripper_mm:.4f} mm is outside "
                f"[{lower:.4f}, {upper:.4f}] mm."
            )

        self._arm.move_j(target_joints, speed_percent=self.config.piper_move_speed_percent)
        if self._should_send_gripper_command(target_gripper_mm):
            if not self._gripper.set_gripper_distance(target_gripper_mm):
                raise RuntimeError(f"Failed to command follower Pika gripper to {target_gripper_mm:.4f} mm.")

            self._last_gripper_command_mm = target_gripper_mm
            self._last_gripper_command_time = time.monotonic()
        self._start_checked = True

        return {
            **{name: value for name, value in zip(ACTION_NAMES[:-1], target_joints, strict=True)},
            GRIPPER_NAME: target_gripper_mm,
        }

    @check_if_not_connected
    def disconnect(self) -> None:
        self._disconnect_resources()
        logger.info("%s disconnected.", self)

    def _disconnect_resources(self) -> None:
        for camera in self.cameras.values():
            try:
                if camera.is_connected:
                    camera.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect follower camera: %s", exc)

        if self._gripper is not None:
            try:
                self._gripper.disable()
                time.sleep(0.5)
                self._gripper.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect follower Pika gripper: %s", exc)
            self._gripper = None

        if self._arm is not None:
            try:
                deadline = time.monotonic() + self.config.piper_enable_timeout_s
                while not self._arm.disable_all() and time.monotonic() < deadline:
                    time.sleep(self.config.piper_enable_retry_interval_s)
            except Exception as exc:
                logger.warning("Failed to disable follower Piper motors: %s", exc)
            try:
                self._arm.disconnect()
            except Exception as exc:
                logger.warning("Failed to disconnect follower Piper: %s", exc)
            self._arm = None

    def _wait_for_feedback(self, label: str, getter: Callable[[], Any]) -> Any:
        deadline = time.monotonic() + self.config.feedback_timeout_s
        last_value = None
        while time.monotonic() < deadline:
            last_value = getter()
            if last_value is not None:
                return last_value
            time.sleep(self.config.feedback_poll_interval_s)
        raise RuntimeError(
            f"Timed out after {self.config.feedback_timeout_s:.3f}s waiting for follower Piper {label}."
        )

    def _enable_piper_with_retry(self) -> None:
        assert self._arm is not None

        deadline = time.monotonic() + self.config.piper_enable_timeout_s
        last_status: list[bool] | None = None
        last_exc: Exception | None = None
        attempts = 0

        while time.monotonic() < deadline:
            attempts += 1
            try:
                last_status = self._safe_joint_enable_status()
                if self._arm.enable_all():
                    logger.info("Follower Piper motors enabled after %d attempt(s).", attempts)
                    return
                last_status = self._safe_joint_enable_status()

            except Exception as exc:
                last_exc = exc
                logger.warning("Follower Piper enable attempt %d failed: %s", attempts, exc)
            time.sleep(self.config.piper_enable_retry_interval_s)

        status_text = "unknown" if last_status is None else ",".join(str(bool(v)) for v in last_status)
        arm_status_text = self._format_arm_status()

        if last_exc is not None:
            raise RuntimeError(
                "Failed to enable follower Piper motors before timeout. "
                f"last_status=[{status_text}], arm_status={arm_status_text}, last_error={last_exc!r}. "
                "Check arm power, emergency stop, CAN wiring/channel, and whether the follower arm is faulted."
            ) from last_exc
        raise RuntimeError(
            "Failed to enable follower Piper motors before timeout. "
            f"last_status=[{status_text}], arm_status={arm_status_text}. "
            "Check arm power, emergency stop, CAN wiring/channel, and whether the follower arm is faulted."
        )

    def _prepare_piper_control_mode(self) -> None:
        assert self._arm is not None

        try:
            self._arm.set_follower_mode()
            self._arm.set_move_j_position_mode(self.config.piper_move_speed_percent)
        except Exception as exc:
            raise RuntimeError(
                "Failed to prepare follower Piper mode before enable. "
                "The follower should be in linkage follower mode, CAN control mode, and MoveJ position-velocity mode."
            ) from exc

        if self.config.piper_prepare_settle_s > 0:
            time.sleep(self.config.piper_prepare_settle_s)

    def _safe_joint_enable_status(self) -> list[bool] | None:
        assert self._arm is not None
        getter = getattr(self._arm, "get_joints_enable_status_list", None)
        if not callable(getter):
            return None
        try:
            return [bool(value) for value in getter()]
        except Exception as exc:
            logger.debug("Failed to read follower Piper enable status: %s", exc)
            return None

    def _format_arm_status(self) -> str:
        assert self._arm is not None
        getter = getattr(self._arm, "get_arm_status", None)
        if not callable(getter):
            return "unavailable"
        try:
            status = getter()
        except Exception as exc:
            return f"read_error({exc!r})"
        if status is None:
            return "none"
        msg = getattr(status, "arm_status", getattr(status, "msg", status))
        fields = []
        for name in ("ctrl_mode", "arm_status", "mode_feedback", "mode_feed", "teach_status", "motion_status"):
            if hasattr(msg, name):
                fields.append(f"{name}={getattr(msg, name)}")
        err_status = getattr(msg, "err_status", None)
        if err_status is not None:
            active_errors = [
                name
                for name in dir(err_status)
                if not name.startswith("_") and isinstance(getattr(err_status, name), bool) and getattr(err_status, name)
            ]
            if active_errors:
                fields.append("err_status=" + "|".join(active_errors))
        return "{" + ", ".join(fields) + "}" if fields else repr(msg)

    def _read_joint_angles(self) -> list[float]:
        assert self._arm is not None
        feedback = self._wait_for_feedback("joint angles", self._arm.get_joint_angles)
        return _feedback_to_list(feedback, "joint angle")

    def _read_gripper_width_mm(self) -> float:
        assert self._gripper is not None
        width_mm = float(self._gripper.get_gripper_distance())
        return _clip(width_mm, *self.config.gripper_range_mm)

    def _enable_follower_gripper(self) -> None:
        assert self._gripper is not None
        status = 0
        for _ in range(3):
            status_str = self._gripper.get_status_raw()
            status = int(status_str, 16)
            error_mask = (
                MOTOR_STATUS.UNDER_VOLTAGE
                | MOTOR_STATUS.OVER_TEMPERATURE
                | MOTOR_STATUS.OVER_CURRENT
                | MOTOR_STATUS.DRIVER_OVER_TEMPERATURE
                | MOTOR_STATUS.SENSOR_ERROR
                | MOTOR_STATUS.DRIVER_ERROR
            )
            if status & error_mask:
                raise RuntimeError(f"Follower Pika gripper is in error state: status=0x{status:02X}.")
            if status & MOTOR_STATUS.ENABLED:
                break
            self._gripper.enable()
            time.sleep(0.5)
        if not (status & MOTOR_STATUS.ENABLED):
            raise RuntimeError(f"Failed to enable Follower Pika gripper: last_status=0x{status:02X}.")
        self._gripper.set_motor_torque(1.0)
        time.sleep(1.0)

        if self.config.gripper_enable_settle_s > 0:
            time.sleep(self.config.gripper_enable_settle_s)
        logger.info("Follower Pika gripper enabled.")

    def _should_send_gripper_command(self, target_gripper_mm: float) -> bool:
        if self._last_gripper_command_mm is None or self._last_gripper_command_time is None:
            return True
        if abs(target_gripper_mm - self._last_gripper_command_mm) >= GRIPPER_COMMAND_DEADBAND_MM:
            return True
        return time.monotonic() - self._last_gripper_command_time >= GRIPPER_COMMAND_RESEND_S

    def _validate_joint_limits(self, joints: list[float]) -> None:
        for joint_name, value in zip(JOINT_NAMES, joints, strict=True):
            lower, upper = PIPER_JOINT_LIMITS_RAD[joint_name]
            if not lower <= value <= upper:
                raise ValueError(
                    f"Follower joint target {joint_name}={value:.4f} rad is outside "
                    f"[{lower:.4f}, {upper:.4f}] rad."
                )

    def _check_start_delta(self, target_joints: list[float]) -> None:
        present_joints = self._read_joint_angles()
        deltas = [abs(target - present) for target, present in zip(target_joints, present_joints, strict=True)]
        max_delta = max(deltas)
        if max_delta > self.config.max_start_delta_rad:
            details = ", ".join(
                f"{joint}={delta:.3f}" for joint, delta in zip(JOINT_NAMES, deltas, strict=True)
            )
            raise RuntimeError(
                "Refusing first follower command because leader and follower start poses are too far apart: "
                f"max_delta={max_delta:.3f} rad > {self.config.max_start_delta_rad:.3f} rad "
                f"({details}). Move both Piper arms to similar joint poses and restart."
            )
