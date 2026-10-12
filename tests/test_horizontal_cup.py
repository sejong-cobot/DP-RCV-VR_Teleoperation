import numpy as np
from scipy.spatial.transform import Rotation

from doosan_teleop.teleop.horizontal_cup import HorizontalCupLock
from doosan_teleop.teleop.relative_pose import Pose, RelativePoseClutch


def _pose(position, rotation):
    return Pose(np.asarray(position, dtype=float), rotation)


def test_grip_levels_actual_cup_frame_and_holds_heading():
    tool_to_cup = Rotation.from_euler("y", -90, degrees=True)
    cup = Rotation.from_euler("z", 25, degrees=True) * Rotation.from_euler("x", 180, degrees=True)
    cup = Rotation.from_euler("y", 10, degrees=True) * cup
    tcp = _pose([0.4, 0.2, 0.8], cup * tool_to_cup.inv())
    lock = HorizontalCupLock(tool_to_cup, cup_normal_sign=-1)

    leveled = lock.start(tcp)
    assert leveled is not None
    np.testing.assert_allclose(leveled.position, tcp.position)
    level_cup = leveled.rotation * tool_to_cup
    np.testing.assert_allclose(level_cup.apply([0, 0, 1]), [0, 0, -1], atol=1e-8)
    np.testing.assert_allclose(level_cup.apply([1, 0, 0])[2], 0, atol=1e-8)

    raw_goal = _pose(
        [0.5, 0.3, 0.9],
        Rotation.from_euler("z", 35, degrees=True) * tcp.rotation * Rotation.from_euler("x", 20, degrees=True),
    )
    moved = lock.constrain(raw_goal)
    assert moved is not None
    np.testing.assert_allclose(moved.position, [0.4, 0.2, 0.9])
    moved_cup = moved.rotation * tool_to_cup
    np.testing.assert_allclose(moved_cup.apply([0, 0, 1]), [0, 0, -1], atol=1e-8)
    np.testing.assert_allclose(moved_cup.as_matrix(), level_cup.as_matrix(), atol=1e-8)


def test_grip_ignores_xy_motion_and_tracks_only_world_z_translation():
    cup = Rotation.from_euler("x", 180, degrees=True)
    tcp = _pose([0.4, 0.2, 0.8], cup)
    hand = _pose([1, 0, 1], Rotation.identity())
    clutch = RelativePoseClutch()
    assert clutch.update(hand, 0.9, tcp) is None
    lock = HorizontalCupLock(Rotation.identity(), cup_normal_sign=-1)
    assert lock.start(tcp) is None
    tcp.position[:2] = [0.7, 0.6]  # A later simulation update must not move the grip anchor.

    moved_xy = _pose([1.1, 0.1, 1], Rotation.identity())
    raw_xy = clutch.update(moved_xy, 0.9, tcp)
    assert raw_xy is not None
    np.testing.assert_allclose(raw_xy.position, [0.5, 0.3, 0.8])
    assert lock.constrain(raw_xy) is None

    moved_z = _pose([1.1, 0.1, 1.06], Rotation.identity())
    raw_z = clutch.update(moved_z, 0.9, tcp)
    assert raw_z is not None
    vertical_goal = lock.constrain(raw_z)
    assert vertical_goal is not None
    np.testing.assert_allclose(vertical_goal.position, [0.4, 0.2, 0.86])


def test_grip_ignores_hand_tilt_and_reanchor_avoids_release_jump():
    tool_to_cup = Rotation.from_euler("y", -90, degrees=True)
    cup = Rotation.from_euler("x", 180, degrees=True)
    tcp = _pose([0.4, 0, 0.8], cup * tool_to_cup.inv())
    hand = _pose([1, 0, 1], Rotation.identity())
    clutch = RelativePoseClutch()
    assert clutch.update(hand, 0.9, tcp) is None
    lock = HorizontalCupLock(tool_to_cup, cup_normal_sign=-1)
    assert lock.start(tcp) is None  # Already horizontal.

    tilted_hand = _pose([1, 0, 1], Rotation.from_euler("x", 20, degrees=True))
    raw = clutch.update(tilted_hand, 0.9, tcp)
    assert raw is not None
    assert lock.constrain(raw) is None  # Roll alone changes no cup goal.

    actual = _pose([0.45, 0, 0.8], cup * tool_to_cup.inv())
    clutch.reanchor(tilted_hand, actual)
    lock.stop()
    next_hand = _pose([1.02, 0, 1], tilted_hand.rotation)
    free_goal = clutch.update(next_hand, 0.9, actual)
    assert free_goal is not None
    np.testing.assert_allclose(free_goal.position, [0.47, 0, 0.8], atol=1e-8)
    np.testing.assert_allclose(free_goal.rotation.as_matrix(), actual.rotation.as_matrix(), atol=1e-8)


def test_grip_ignores_hand_yaw_even_across_180_degrees():
    cup = Rotation.from_euler("z", 170, degrees=True) * Rotation.from_euler("x", 180, degrees=True)
    tcp = _pose([0, 0, 0], cup)
    hand = _pose([1, 0, 0], Rotation.from_euler("z", 170, degrees=True))
    clutch = RelativePoseClutch()
    assert clutch.update(hand, 0.9, tcp) is None
    lock = HorizontalCupLock(Rotation.identity(), cup_normal_sign=-1)
    assert lock.start(tcp) is None
    turned_hand = _pose([1, 0, 0], Rotation.from_euler("z", 190, degrees=True))
    turned_goal = clutch.update(turned_hand, 0.9, tcp)
    assert turned_goal is not None
    assert lock.constrain(turned_goal) is None

    raised_hand = _pose([1, 0, 0.05], turned_hand.rotation)
    raised_goal = clutch.update(raised_hand, 0.9, tcp)
    assert raised_goal is not None
    goal = lock.constrain(raised_goal)
    assert goal is not None
    np.testing.assert_allclose(goal.position, [0, 0, 0.05], atol=1e-8)
    np.testing.assert_allclose(goal.rotation.as_matrix(), cup.as_matrix(), atol=1e-8)

    clutch.reanchor(raised_hand, goal)
    lock.stop()
    free_hand = _pose([1, 0, 0.05], Rotation.from_euler("z", 195, degrees=True))
    free_goal = clutch.update(free_hand, 0.9, goal)
    assert free_goal is not None
    np.testing.assert_allclose(
        free_goal.rotation.as_matrix(),
        (Rotation.from_euler("z", 5, degrees=True) * cup).as_matrix(),
        atol=1e-8,
    )
