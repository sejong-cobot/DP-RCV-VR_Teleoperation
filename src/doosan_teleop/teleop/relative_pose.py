"""Clutched 6D controller-to-TCP target and Doosan pose conversion."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Pose:
    position: np.ndarray  # metres, world frame
    rotation: Rotation


def _snapshot(pose: Pose) -> Pose:
    """Keep an anchor independent of simulation and XR input buffers."""
    return Pose(np.array(pose.position, dtype=float, copy=True), pose.rotation)


class RelativePoseClutch:
    """Latch both poses on trigger press; release freezes the last robot target."""

    def __init__(
        self,
        press_threshold: float = 0.65,
        release_threshold: float = 0.45,
        min_translation: float = 0.001,
        min_rotation_deg: float = 0.5,
        scale: float = 1.0,
    ):
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("scale은 0보다 큰 유한한 숫자여야 합니다")
        self.press_threshold = press_threshold
        self.release_threshold = release_threshold
        self.min_translation = min_translation
        self.min_rotation = np.deg2rad(min_rotation_deg)
        self.scale = scale
        self.pressed = False
        self._controller_start: Pose | None = None
        self._tcp_start: Pose | None = None
        self._last_controller_sent: Pose | None = None
        self._last_goal_rotation: Rotation | None = None

    def update(self, controller: Pose | None, trigger: float, tcp: Pose) -> Pose | None:
        if controller is None:
            self.pressed = False
            self._controller_start = None
            self._tcp_start = None
            self._last_controller_sent = None
            self._last_goal_rotation = None
            return None
        if self.pressed and trigger <= self.release_threshold:
            self.pressed = False
            self._controller_start = None
            self._tcp_start = None
            self._last_controller_sent = None
            self._last_goal_rotation = None
            return None
        if not self.pressed:
            if trigger < self.press_threshold:
                return None
            self.pressed = True
            self._controller_start = _snapshot(controller)
            self._tcp_start = _snapshot(tcp)
            self._last_controller_sent = _snapshot(controller)
            self._last_goal_rotation = tcp.rotation
            return None
        start_controller = self._controller_start
        start_tcp = self._tcp_start
        last_sent = self._last_controller_sent
        last_goal_rotation = self._last_goal_rotation
        assert start_controller is not None and start_tcp is not None and last_sent is not None
        assert last_goal_rotation is not None
        translation_since_last = np.linalg.norm(controller.position - last_sent.position)
        rotation_since_last = (controller.rotation * last_sent.rotation.inv()).magnitude()
        if translation_since_last < self.min_translation and rotation_since_last < self.min_rotation:
            return None
        # Both positions share the XR/Isaac world frame. A controller rotation
        # changes TCP orientation in place; it does not orbit the TCP around the hand.
        position = start_tcp.position + self.scale * (controller.position - start_controller.position)
        controller_delta = controller.rotation * last_sent.rotation.inv()
        rotation = Rotation.from_rotvec(self.scale * controller_delta.as_rotvec()) * last_goal_rotation
        self._last_controller_sent = _snapshot(controller)
        self._last_goal_rotation = rotation
        return Pose(position, rotation)

    def reanchor(self, controller: Pose, tcp: Pose) -> None:
        """Start a new relative motion at the current robot pose while trigger stays held."""
        if not self.pressed:
            raise RuntimeError("트리거가 눌린 상태에서만 기준 pose를 갱신할 수 있습니다")
        self._controller_start = _snapshot(controller)
        self._tcp_start = _snapshot(tcp)
        self._last_controller_sent = _snapshot(controller)
        self._last_goal_rotation = tcp.rotation


def in_base_frame(world_tcp: Pose, world_base: Pose) -> Pose:
    rotation = world_base.rotation.inv()
    return Pose(rotation.apply(world_tcp.position - world_base.position), rotation * world_tcp.rotation)


def compose(first: Pose, second: Pose) -> Pose:
    return Pose(first.position + first.rotation.apply(second.position), first.rotation * second.rotation)


def inverse(pose: Pose) -> Pose:
    rotation = pose.rotation.inv()
    return Pose(-rotation.apply(pose.position), rotation)


def from_doosan_posx(posx) -> Pose:
    values = np.asarray(posx, dtype=float)
    if values.shape != (6,) or not np.all(np.isfinite(values)):
        raise ValueError("Doosan FK가 유효한 6D pose를 반환하지 않았습니다")
    return Pose(values[:3] / 1000.0, Rotation.from_euler("ZYZ", values[3:], degrees=True))


def doosan_posx(base_tcp: Pose) -> list[float]:
    """Doosan posx: [millimetres x/y/z, intrinsic ZYZ degrees a/b/c]."""
    angles = base_tcp.rotation.as_euler("ZYZ", degrees=True)
    return [*(float(value) for value in base_tcp.position * 1000.0), *(float(value) for value in angles)]


def nearest_valid_joints(degrees, current, limits) -> np.ndarray | None:
    """Choose equivalent joint angles near current, rejecting jumps and limit violations."""
    values = np.deg2rad(np.asarray(degrees, dtype=float))
    if values.shape != (6,) or not np.all(np.isfinite(values)):
        return None
    bounds = np.asarray(limits, dtype=float)
    if bounds.shape == (6,):
        bounds = np.column_stack((-bounds, bounds))
    if bounds.shape != (6, 2) or not np.all(np.isfinite(bounds)) or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError("관절 범위는 유효한 6x2 하한·상한이어야 합니다")
    for i in range(6):
        options = values[i] + 2.0 * np.pi * np.arange(-2, 3)
        valid = options[(options >= bounds[i, 0]) & (options <= bounds[i, 1])]
        if not len(valid):
            return None
        values[i] = valid[np.argmin(np.abs(valid - current[i]))]
    if np.max(np.abs(values - current)) > np.deg2rad(45):
        return None
    return values
