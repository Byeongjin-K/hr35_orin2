from PySide6.QtCore import QTimer
from ros2_bag_gui.responsive_wait import wait_responsive


def test_the_event_loop_runs_while_waiting(qtbot):
    fired = []
    QTimer.singleShot(0, lambda: fired.append(True))

    assert wait_responsive(lambda: bool(fired), 2.0)


def test_gives_up_after_the_timeout(qtbot):
    assert not wait_responsive(lambda: False, 0.05)
