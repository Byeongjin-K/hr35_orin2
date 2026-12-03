"""Tests for keyboard shortcuts: they are the menu actions' shortcuts."""
import pytest
from PySide6.QtGui import QAction, QKeySequence, QShortcut
from ros2_bag_gui.main_window import MainWindow
from ros2_bag_gui.ros2.ros2_thread import ROS2Thread


@pytest.fixture
def main_window(qtbot, monkeypatch):
    monkeypatch.setattr(ROS2Thread, "start", lambda self: None)  # no ROS thread outliving the test
    window = MainWindow()
    qtbot.addWidget(window)
    return window


def test_recording_menu_exists(main_window):
    menu_titles = [action.text() for action in main_window.menuBar().actions()]
    assert '&Recording' in menu_titles


def test_start_recording_menu_item(main_window):
    assert main_window.start_recording_action.text() == "&Start Recording"
    assert main_window.start_recording_action.shortcut() == QKeySequence("Ctrl+R")


def test_stop_recording_menu_item(main_window):
    assert main_window.stop_recording_action.text() == "S&top Recording"
    assert main_window.stop_recording_action.shortcut() == QKeySequence("Ctrl+S")


def test_each_key_sequence_is_bound_once(main_window):
    """Two bindings of one key in a window make Qt run neither of them."""
    keys = [a.shortcut().toString() for a in main_window.findChildren(QAction)
            if not a.shortcut().isEmpty()]
    keys += [s.key().toString() for s in main_window.findChildren(QShortcut)]
    assert sorted(keys) == sorted(set(keys))
    assert {"Ctrl+R", "Ctrl+S", "Ctrl+Q"} <= set(keys)
