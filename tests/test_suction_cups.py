from doosan_teleop.teleop.suction_cups import GraspRetryState, attached_cup_indices


class _Relation:
    def __init__(self, targets):
        self.targets = targets

    def GetTargets(self):
        return self.targets


class _Joint:
    def __init__(self, body1):
        self.body1 = _Relation([body1])

    def GetBody1Rel(self):
        return self.body1


def test_counts_only_joints_retargeted_to_gripped_objects():
    joints = [_Joint("/World/Robot/link_5") for _ in range(6)]
    joints[0].body1.targets = ["/World/Cartons/Box00"]
    joints[1].body1.targets = ["/World/Cartons/Box00"]
    joints[4].body1.targets = ["/World/Cartons/Box01"]
    assert attached_cup_indices(joints, ["/World/Cartons/Box00"]) == (0, 1)
    assert attached_cup_indices(joints, ["/World/Cartons/Box00", "/World/Cartons/Box01"]) == (0, 1, 4)
    assert attached_cup_indices(joints, []) == ()


def test_close_failure_waits_for_gripper_response_then_allows_retry():
    state = GraspRetryState(retry_steps=48)
    state.command(True, step=10)
    assert not state.observe("Open", step=10)  # A close command may not be processed immediately.
    assert not state.observe("Closing", step=34)
    assert state.observe("Open", step=58)
    assert not state.requested
    assert not state.observe("Open", step=59)
    state.command(True, step=60)
    assert not state.observe("Open", step=84)
    assert state.observe("Open", step=108)  # Retry time also catches a missed Closing state.


def test_success_stays_closed_until_open_command_or_physical_drop():
    state = GraspRetryState(retry_steps=48)
    state.command(True, step=0)
    assert not state.observe("Closed", step=1)
    assert not state.observe("Closed", step=1000)
    assert state.requested
    state.command(False, step=1001)
    assert not state.observe("Open", step=1002)
    state.command(True, step=1003)
    assert not state.observe("Closed", step=1004)
    assert state.observe("Open", step=1005)  # A held object fell from the gripper.
    assert not state.requested
