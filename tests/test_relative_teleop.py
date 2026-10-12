import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from doosan_teleop.teleop.relative_pose import (
    Pose,
    RelativePoseClutch,
    compose,
    doosan_posx,
    from_doosan_posx,
    in_base_frame,
    inverse,
    nearest_valid_joints,
)


def pose(position, z_degrees=0):
    return Pose(np.array(position, dtype=float), Rotation.from_euler("z", z_degrees, degrees=True))


def test_trigger_reanchors_and_release_holds():
    clutch = RelativePoseClutch()
    tcp = pose([0.4, 0, 0.7], 10)
    assert clutch.update(pose([2, 0, 0]), 0.0, tcp) is None
    assert clutch.update(pose([2, 0, 0]), 0.8, tcp) is None
    assert clutch.update(pose([2, 0, 0]), 0.8, tcp) is None
    moved = clutch.update(pose([2.1, 0.2, 0], 40), 0.8, tcp)
    np.testing.assert_allclose(moved.position, [0.5, 0.2, 0.7])
    np.testing.assert_allclose(moved.rotation.as_euler("xyz", degrees=True), [0, 0, 50], atol=1e-8)
    assert clutch.update(pose([3, 0, 0]), 0.2, tcp) is None
    assert clutch.update(pose([3, 0, 0]), 0.8, moved) is None
    new_goal = clutch.update(pose([3.05, 0, 0]), 0.8, moved)
    np.testing.assert_allclose(new_goal.position, moved.position + np.array([0.05, 0, 0]))
    np.testing.assert_allclose(new_goal.rotation.as_quat(), moved.rotation.as_quat())


def test_scaled_controller_translation_and_rotation_reanchor():
    clutch = RelativePoseClutch(scale=1.5)
    tcp = pose([0.4, 0, 0.7], 10)
    assert clutch.update(pose([2, 0, 0]), 0.8, tcp) is None
    moved = clutch.update(pose([2.1, 0.2, 0], 40), 0.8, tcp)
    np.testing.assert_allclose(moved.position, [0.55, 0.3, 0.7])
    np.testing.assert_allclose(moved.rotation.as_euler("xyz", degrees=True), [0, 0, 70], atol=1e-8)
    assert clutch.update(pose([3, 0, 0]), 0.2, moved) is None
    assert clutch.update(pose([3, 0, 0]), 0.8, moved) is None
    next_goal = clutch.update(pose([3.02, 0, 0]), 0.8, moved)
    np.testing.assert_allclose(next_goal.position, moved.position + np.array([0.03, 0, 0]))


def test_clutch_anchor_does_not_follow_mutated_pose_buffers():
    clutch = RelativePoseClutch()
    hand = pose([2.0, 0, 0])
    tcp = pose([0.4, 0, 0.7])
    assert clutch.update(hand, 0.9, tcp) is None

    # Isaac Lab's CPU pose is a view into a buffer updated by the next sim step.
    tcp.position[:] = [0.8, 0, 0.7]
    hand.position[:] = [2.01, 0, 0]
    moved = clutch.update(pose([2.01, 0, 0]), 0.9, tcp)
    assert moved is not None
    np.testing.assert_allclose(moved.position, [0.41, 0, 0.7])

    tcp.position[:] = [1.2, 0, 0.7]
    assert clutch.update(pose([2.01, 0, 0]), 0.9, tcp) is None
    moved_again = clutch.update(pose([2.02, 0, 0]), 0.9, tcp)
    assert moved_again is not None
    np.testing.assert_allclose(moved_again.position, [0.42, 0, 0.7])

    clutch.reanchor(pose([2.02, 0, 0]), tcp)
    tcp.position[:] = [1.5, 0, 0.7]
    after_reanchor = clutch.update(pose([2.03, 0, 0]), 0.9, tcp)
    assert after_reanchor is not None
    np.testing.assert_allclose(after_reanchor.position, [1.21, 0, 0.7])


def test_scaled_rotation_stays_continuous_past_180_degrees():
    clutch = RelativePoseClutch(scale=1.5)
    tcp = pose([0.4, 0, 0.7])
    assert clutch.update(pose([2, 0, 0]), 0.8, tcp) is None
    first = clutch.update(pose([2, 0, 0], 170), 0.8, tcp)
    second = clutch.update(pose([2, 0, 0], 190), 0.8, first)
    np.testing.assert_allclose(first.rotation.as_matrix(), Rotation.from_euler("z", 255, degrees=True).as_matrix())
    np.testing.assert_allclose(second.rotation.as_matrix(), Rotation.from_euler("z", 285, degrees=True).as_matrix())


@pytest.mark.parametrize("scale", [0, -1, np.nan, np.inf])
def test_invalid_scale_rejected(scale):
    with pytest.raises(ValueError, match="scale"):
        RelativePoseClutch(scale=scale)


def test_small_tracking_noise_does_not_move_ee_but_return_to_anchor_does():
    clutch = RelativePoseClutch()
    tcp = pose([0.4, 0, 0.7], 10)
    anchor = pose([2, 0, 0])
    assert clutch.update(anchor, 0.9, tcp) is None
    assert clutch.update(pose([2.0004, 0, 0], 0.2), 0.9, tcp) is None
    moved = clutch.update(pose([2.02, 0, 0]), 0.9, tcp)
    np.testing.assert_allclose(moved.position, [0.42, 0, 0.7])
    returned = clutch.update(anchor, 0.9, tcp)
    np.testing.assert_allclose(returned.position, tcp.position)


def test_base_transform_and_doosan_units():
    base = pose([1, 2, 0], 90)
    world_tcp = Pose(
        np.array([1, 3, 0.5]),
        base.rotation * Rotation.from_euler("ZYZ", [20, 30, 40], degrees=True),
    )
    local = in_base_frame(world_tcp, base)
    np.testing.assert_allclose(local.position, [1, 0, 0.5], atol=1e-8)
    np.testing.assert_allclose(doosan_posx(local)[:3], [1000, 0, 500], atol=1e-8)
    # ZYZ Euler conversion must reconstruct the same orientation.
    np.testing.assert_allclose(
        Rotation.from_euler("ZYZ", doosan_posx(local)[3:], degrees=True).as_matrix(),
        local.rotation.as_matrix(),
    )


def test_tracking_loss_releases_clutch():
    clutch = RelativePoseClutch()
    tcp = pose([0, 0, 0])
    clutch.update(pose([0, 0, 0]), 0.9, tcp)
    assert clutch.update(None, 0.9, tcp) is None
    assert not clutch.pressed


def test_ik_joint_wrap_and_jump_rejection():
    limits = np.array([3.14, 1.6581, 2.3562, 3.14, 2.3562, 3.14])
    current = np.deg2rad([10, 0, 0, 0, 0, 0])
    target = nearest_valid_joints([370, 0, 0, 0, 0, 0], current, limits)
    np.testing.assert_allclose(target, current)
    assert nearest_valid_joints([100, 0, 0, 0, 0, 0], current, limits) is None
    assert nearest_valid_joints([10, 110, 0, 0, 0, 0], current, limits) is None


def test_ik_uses_usd_bounds_and_keeps_wrist_continuous_past_180_degrees():
    limits = np.deg2rad(np.array([[-360, 360], [-125, 125], [-160, 160], [-360, 360], [-360, 360], [-360, 360]]))
    current = np.deg2rad([27.2, 24.8, 135.0, 0, 77.3, 179.8])
    result = nearest_valid_joints([27.2, 24.8, 135.1, 0, 77.2, -179.5], current, limits)
    np.testing.assert_allclose(np.rad2deg(result), [27.2, 24.8, 135.1, 0, 77.2, 180.5], atol=1e-8)
    assert nearest_valid_joints([27.2, 24.8, 160.1, 0, 77.2, -179.5], current, limits) is None


def test_vendor_tcp_to_usd_tool_offset():
    vendor = Pose(np.array([0.5, 0.2, 0.7]), Rotation.from_euler("ZYZ", [10, 30, 20], degrees=True))
    usd_tool = compose(vendor, pose([0, 0, 0.1], 90))
    offset = compose(inverse(vendor), usd_tool)
    requested_tool = compose(usd_tool, pose([0.05, 0, 0], 10))
    requested_vendor = compose(requested_tool, inverse(offset))
    np.testing.assert_allclose(compose(requested_vendor, offset).position, requested_tool.position)
    np.testing.assert_allclose(
        compose(requested_vendor, offset).rotation.as_matrix(), requested_tool.rotation.as_matrix()
    )
    roundtrip = from_doosan_posx(doosan_posx(requested_vendor))
    np.testing.assert_allclose(roundtrip.position, requested_vendor.position)
    np.testing.assert_allclose(roundtrip.rotation.as_matrix(), requested_vendor.rotation.as_matrix())
