"""Count attachment-point joints connected to objects held by one surface gripper."""


class GraspRetryState:
    """Latch a successful close; report a failed attempt only after it was processed."""

    def __init__(self, retry_steps: int):
        if retry_steps < 1:
            raise ValueError("retry_steps must be positive")
        self.retry_steps = retry_steps
        self.requested = False
        self._close_step = 0
        self._attempt_visible = False

    def command(self, close: bool, step: int) -> None:
        self.requested = close
        if close:
            self._close_step = step
            self._attempt_visible = False

    def observe(self, status: str, step: int) -> bool:
        """Return True once when a requested close has failed or a grasp has dropped."""
        if not self.requested:
            return False
        if status in ("Closing", "Closed"):
            self._attempt_visible = True
            return False
        if status == "Open" and (self._attempt_visible or step - self._close_step >= self.retry_steps):
            self.requested = False
            return True
        return False


def attached_cup_indices(cup_joints, gripped_objects) -> tuple[int, ...]:
    """Return zero-based cup indices whose body1 targets a gripped rigid body."""
    held_paths = {str(path) for path in gripped_objects}
    return tuple(
        index
        for index, joint in enumerate(cup_joints)
        if any(str(path) in held_paths for path in joint.GetBody1Rel().GetTargets())
    )
