"""World-horizontal suction-cup orientation and vertical motion while XR squeeze is held."""

import numpy as np
from scipy.spatial.transform import Rotation

from doosan_teleop.teleop.relative_pose import Pose


class HorizontalCupLock:
    """Level the cup at grip press, then hold XY and orientation while following height."""

    def __init__(self, tool_to_cup: Rotation, cup_normal_sign: float):
        self.tool_to_cup = tool_to_cup
        self.cup_normal_sign = -1.0 if cup_normal_sign < 0 else 1.0
        self.active = False
        self._level_cup: Rotation | None = None
        self._anchor_xy: np.ndarray | None = None
        self._last_goal: Pose | None = None

    @staticmethod
    def _horizontal(vector: np.ndarray) -> np.ndarray:
        result = np.asarray(vector, dtype=float).copy()
        result[2] = 0.0
        norm = np.linalg.norm(result)
        return result / norm if norm > 1e-6 else np.zeros(3)

    def start(self, tcp: Pose) -> Pose | None:
        """Anchor XY and heading, then level the cup."""
        cup_rotation = tcp.rotation * self.tool_to_cup
        z_axis = np.array([0.0, 0.0, self.cup_normal_sign])
        x_axis = self._horizontal(cup_rotation.apply([1.0, 0.0, 0.0]))
        if not np.any(x_axis):
            y_axis = self._horizontal(cup_rotation.apply([0.0, 1.0, 0.0]))
            x_axis = np.cross(y_axis, z_axis)
        y_axis = np.cross(z_axis, x_axis)
        self._level_cup = Rotation.from_matrix(np.column_stack((x_axis, y_axis, z_axis)))
        self._anchor_xy = np.array(tcp.position[:2], dtype=float, copy=True)
        self._last_goal = None
        self.active = True
        return self._project(tcp)

    def stop(self) -> None:
        self.active = False
        self._level_cup = None
        self._anchor_xy = None
        self._last_goal = None

    def constrain(self, goal: Pose | None) -> Pose | None:
        """Pass through vertical translation while holding the level orientation."""
        if not self.active:
            raise RuntimeError("수평 유지 모드가 시작되지 않았습니다")
        return self._project(goal) if goal is not None else None

    def _project(self, goal: Pose) -> Pose | None:
        assert self._level_cup is not None and self._anchor_xy is not None
        position = np.array(goal.position, dtype=float, copy=True)
        position[:2] = self._anchor_xy
        projected = Pose(position, self._level_cup * self.tool_to_cup.inv())
        previous = self._last_goal
        if previous is not None:
            translation = np.linalg.norm(projected.position - previous.position)
            rotation = (projected.rotation * previous.rotation.inv()).magnitude()
            if translation < 0.001 and rotation < np.deg2rad(0.5):
                return None
        elif (projected.rotation * goal.rotation.inv()).magnitude() < np.deg2rad(0.5):
            # Start already level: wait for a meaningful hand movement.
            self._last_goal = projected
            return None
        self._last_goal = projected
        return projected
