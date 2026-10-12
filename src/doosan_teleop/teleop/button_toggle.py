"""Debounced toggle for an XR button that may temporarily lose tracking."""


class ButtonToggle:
    """Toggle once per press, after an observed release."""

    def __init__(self):
        self.enabled = False
        self._released = False

    def update(self, pressed: bool | None) -> bool | None:
        if pressed is None:
            self._released = False
            return None
        if not pressed:
            self._released = True
            return None
        if not self._released:
            return None
        self._released = False
        self.enabled = not self.enabled
        return self.enabled

    def sync_open(self) -> None:
        """Reset after a failed grasp without treating a held button as a new press."""
        self.enabled = False
