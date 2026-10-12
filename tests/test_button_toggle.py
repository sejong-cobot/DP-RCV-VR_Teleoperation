from doosan_teleop.teleop.button_toggle import ButtonToggle


def test_one_toggle_per_press_and_release():
    button = ButtonToggle()
    assert button.update(False) is None
    assert button.update(True) is True
    assert button.update(True) is None
    assert button.update(False) is None
    assert button.update(True) is False


def test_tracking_loss_requires_new_release_before_toggle():
    button = ButtonToggle()
    assert button.update(True) is None
    assert button.update(False) is None
    assert button.update(True) is True
    assert button.update(None) is None
    assert button.update(True) is None
    assert button.update(False) is None
    assert button.update(True) is False


def test_failed_close_resets_next_press_to_retry():
    button = ButtonToggle()
    assert button.update(False) is None
    assert button.update(True) is True
    button.sync_open()
    assert button.update(True) is None  # Holding A cannot trigger repeated attempts.
    assert button.update(False) is None
    assert button.update(True) is True
    assert button.update(False) is None
    assert button.update(True) is False  # A successful close remains latched until A is pressed again.
