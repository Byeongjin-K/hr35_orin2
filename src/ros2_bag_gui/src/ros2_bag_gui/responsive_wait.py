"""Waiting on the GUI thread without freezing the window."""
import time
from typing import Callable

from PySide6.QtCore import QCoreApplication, QEventLoop

_SLICE_S = 0.02


def wait_responsive(done: Callable[[], bool], timeout_s: float) -> bool:
    """Wait until done() is true or timeout_s has passed; return done().

    Stop waits up to a minute for the bag and the ZED drivers. Meanwhile the
    window goes on painting and its timers run, but clicks and keys are held
    back until the wait is over, so nothing new starts halfway through.
    """
    deadline = time.monotonic() + timeout_s
    while not done():
        if time.monotonic() >= deadline:
            return False
        if QCoreApplication.instance() is not None:
            QCoreApplication.processEvents(QEventLoop.ProcessEventsFlag.ExcludeUserInputEvents)
        time.sleep(_SLICE_S)
    return True
