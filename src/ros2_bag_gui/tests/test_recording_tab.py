"""Tests for recording tab widget."""
import pytest
from pathlib import Path
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication
from ros2_bag_gui.widgets.recording_tab import RecordingTab
from ros2_bag_gui.widgets.recording_status import RecordingState
from ros2_bag_gui.config.profiles import RecordingProfile
from ros2_bag_gui.ros2.ros2_thread import ROS2Thread


MOCK_TOPICS = [
    {'name': '/excavator/sensors/gnss_position', 'type': 'sensor_msgs/msg/NavSatFix', 'hz': 10.0, 'category': 'excavator'},
    {'name': '/excavator/status', 'type': 'std_msgs/msg/String', 'hz': 1.0, 'category': 'excavator'},
    {'name': '/lidar_boom/points', 'type': 'sensor_msgs/msg/PointCloud2', 'hz': 7.7, 'category': 'lidar'},
    {'name': '/lidar_boom/imu', 'type': 'sensor_msgs/msg/Imu', 'hz': 97.3, 'category': 'lidar'},
    {'name': '/zedx_boom/left/image', 'type': 'sensor_msgs/msg/Image', 'hz': 30.0, 'category': 'zed'},
    {'name': '/zedx_cabin/left/image', 'type': 'sensor_msgs/msg/Image', 'hz': 30.0, 'category': 'zed'},
    {'name': '/tf', 'type': 'tf2_msgs/msg/TFMessage', 'hz': 273.6, 'category': 'system'},
    {'name': '/gps_interface/position', 'type': 'sensor_msgs/msg/NavSatFix', 'hz': 5.0, 'category': 'gps'},
]


class _Signal:
    def disconnect(self):
        pass


class FakeRecorder:
    """Stands in for Recorder: notes what the tab asks for, starts no process."""

    recording_started = recording_stopped = message_recorded = error_occurred = _Signal()

    def __init__(self):
        self.recording = False
        self.start_result = True
        self.started_with = None
        self.start_calls = 0
        self.stop_calls = 0
        self.stop_reason = None
        self.session_path = ""
        self.last_bag_counts = {}
        self.last_bag_topics = []
        self.busy_svo_drivers = []
        self.stopped_drivers = None
        self.driver_stop_failures = []
        self.last_duration_s = 60.0
        self.cameras_closed = False
        self.laz_bytes = 0

    @property
    def is_recording(self):
        return self.recording

    def start_recording(self, config, node):
        self.started_with = config
        self.start_calls += 1
        self.recording = self.start_result and not self.busy_svo_drivers
        return self.recording

    def stop_driver_svo2(self, paths, node):
        self.stopped_drivers = list(paths)
        self.busy_svo_drivers = []
        return []

    def close_cameras(self):
        self.cameras_closed = True

    def stop_recording(self, node=None, reason=None):
        self.stop_calls += 1
        self.stop_reason = reason
        self.recording = False
        return "/tmp/fake_session"

    def check_health(self):
        pass


@pytest.fixture
def recording_tab(qtbot, tmp_path, monkeypatch, fake_node):
    # Widget tests run without rclpy and without a recorder process: the tab
    # talks to stand-ins. The real recording path is covered in test_recorder.py.
    monkeypatch.setattr(ROS2Thread, "start", lambda self: None)
    monkeypatch.setattr(ROS2Thread, "node", property(lambda self: fake_node))
    monkeypatch.setattr("ros2_bag_gui.widgets.recording_tab.find_other_recorders", lambda: [], raising=False)
    monkeypatch.setattr("ros2_bag_gui.widgets.recording_tab.unloadable_types", lambda topics: {})
    widget = RecordingTab()
    widget._recorder = FakeRecorder()
    widget.settings_panel.path_edit.setText(str(tmp_path / "recordings"))
    widget.settings_panel._settings_manager.update(output_path=str(tmp_path / "recordings"))
    profiles_dir = str(tmp_path / "profiles")
    widget.profile_manager = widget.profile_manager.__class__(profiles_dir)
    qtbot.addWidget(widget)
    widget.set_topics(MOCK_TOPICS)
    # Stop timer to prevent hangs in headless mode
    widget.status_panel._timer.stop()
    yield widget
    # It runs between recordings too: left running, it would tick into later tests.
    widget.status_panel._timer.stop()


def test_widget_creation(recording_tab):
    """Test that all sub-widgets are created."""
    assert recording_tab.topic_list is not None
    assert recording_tab.settings_panel is not None
    assert recording_tab.status_panel is not None
    assert recording_tab.profile_manager is not None
    assert recording_tab.start_btn is not None
    assert recording_tab.stop_btn is not None
    assert recording_tab.profile_combo is not None


def test_ticked_topics_are_handed_to_the_rate_measurement(recording_tab, monkeypatch):
    """Hz is measured for the ticked topics, also for those not up yet, and no others."""
    asked = []
    monkeypatch.setattr(ROS2Thread, "set_hz_topics", lambda self, names: asked.append(sorted(names)))

    recording_tab.topic_list.set_selected_topics(['/tf', '/not/up/yet'])

    assert asked[-1] == ['/not/up/yet', '/tf']


def test_initial_button_state(recording_tab):
    """Test initial button states."""
    assert recording_tab.start_btn.isEnabled()
    assert not recording_tab.stop_btn.isEnabled()


def test_set_topics(recording_tab):
    """Test that set_topics populates TopicListWidget."""
    topics = [
        {'name': '/test/topic1', 'type': 'std_msgs/msg/String', 'hz': 10.0, 'category': 'test'},
        {'name': '/test/topic2', 'type': 'std_msgs/msg/Int32', 'hz': 5.0, 'category': 'test'}
    ]
    recording_tab.set_topics(topics)
    assert recording_tab.topic_list._topics == topics


def test_start_button_emits_signal(recording_tab, qtbot):
    """Test that start button emits recording_start_requested with config."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab.settings_panel.session_name_edit.setText("test_session")
    
    received_signals = []
    recording_tab.recording_start_requested.connect(lambda config: received_signals.append(config))
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    
    assert len(received_signals) == 1
    config = received_signals[0]
    assert 'topics' in config
    assert len(config['topics']) > 0
    assert config['session_name'] == "test_session"
    assert config['lidar_modes'] == {'boom': 'bag', 'cabin': 'bag'}
    assert config['camera_mode'] == "bag"
    assert recording_tab._recorder.started_with.topics[0]['name'] == config['topics'][0]


def test_start_button_updates_ui_state(recording_tab, qtbot):
    """Test that start button updates UI state."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    
    assert not recording_tab.start_btn.isEnabled()
    assert recording_tab.stop_btn.isEnabled()
    assert recording_tab.status_panel._state == RecordingState.RECORDING


def test_start_button_requires_topics(recording_tab, qtbot, monkeypatch):
    """Test that start button shows warning if no topics selected."""
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: None)
    
    received_signals = []
    recording_tab.recording_start_requested.connect(lambda config: received_signals.append(config))
    recording_tab._on_start_clicked()
    
    assert len(received_signals) == 0


def test_start_button_requires_output_path(recording_tab, qtbot, monkeypatch):
    """Test that start button shows warning if no output path."""
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: None)
    
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab.settings_panel._settings_manager.update(output_path="")
    
    received_signals = []
    recording_tab.recording_start_requested.connect(lambda config: received_signals.append(config))
    recording_tab._on_start_clicked()
    
    assert len(received_signals) == 0


def test_stop_button_emits_signal(recording_tab, qtbot):
    """Test that stop button emits recording_stop_requested."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    
    received_signals = []
    recording_tab.recording_stop_requested.connect(lambda: received_signals.append(True))
    recording_tab._on_stop_clicked()
    
    assert len(received_signals) == 1


def test_stop_button_updates_ui_state(recording_tab, qtbot):
    """Test that stop button updates UI state."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    recording_tab._on_stop_clicked()
    
    assert recording_tab.start_btn.isEnabled()
    assert not recording_tab.stop_btn.isEnabled()
    assert recording_tab.status_panel._state == RecordingState.STOPPED


def test_stop_shows_stopping_while_the_recorder_closes(recording_tab, qtbot):
    recording_tab.topic_list.set_selected_topics(['/tf'])
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    seen = []
    stop = recording_tab._recorder.stop_recording

    def closing(*args):
        seen.append((recording_tab.status_panel.state, recording_tab.is_busy,
                     recording_tab.stop_btn.isEnabled()))
        return stop(*args)
    recording_tab._recorder.stop_recording = closing

    recording_tab._on_stop_clicked()

    assert seen == [(RecordingState.STOPPING, True, False)]
    assert recording_tab.status_panel.state == RecordingState.STOPPED
    assert not recording_tab.is_busy


def test_profile_keeps_split_switches_and_svo2_camera(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QInputDialog, QMessageBox
    monkeypatch.setattr(QInputDialog, 'getText', lambda *args, **kwargs: ("full", True))
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    panel = recording_tab.settings_panel
    panel.split_combo.setCurrentIndex(1)
    panel.split_time_spin.setValue(12)
    panel.sensor_checks['lidar_cabin'].setChecked(False)
    panel._fill_svo2_cameras('45233238')
    panel._on_settings_changed()
    recording_tab._on_save_profile()

    panel.split_combo.setCurrentIndex(0)
    panel.split_time_spin.setValue(30)
    panel.sensor_checks['lidar_cabin'].setChecked(True)
    panel._fill_svo2_cameras('')
    recording_tab.profile_combo.setCurrentIndex(recording_tab.profile_combo.findText("full"))
    recording_tab._on_load_profile()

    s = panel.get_settings()
    assert (s.split_mode, s.split_time_minutes, s.lidar_cabin_enabled, s.svo2_camera_serial) == (
        "time", 12, False, '45233238')


def test_profile_saved_before_these_settings_leaves_them_alone(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    panel = recording_tab.settings_panel
    panel.split_combo.setCurrentIndex(1)
    panel.sensor_checks['lidar_cabin'].setChecked(False)
    recording_tab.profile_manager.save_profile(RecordingProfile(name="old", selected_topics=[]))
    recording_tab._load_profile_list()
    recording_tab.profile_combo.setCurrentIndex(recording_tab.profile_combo.findText("old"))

    recording_tab._on_load_profile()

    s = panel.get_settings()
    assert (s.split_mode, s.lidar_cabin_enabled) == ("time", False)


def test_settings_are_locked_while_recording_and_kept_after_stop(recording_tab, qtbot):
    panel = recording_tab.settings_panel
    before = (panel.path_edit.text(), panel.get_settings().output_path)
    recording_tab.topic_list.set_selected_topics(['/tf'])

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    locked = (recording_tab.settings_panel.isEnabled(), recording_tab.load_profile_btn.isEnabled())
    recording_tab._on_stop_clicked()

    assert locked == (False, False)
    assert recording_tab.settings_panel.isEnabled()
    assert recording_tab.load_profile_btn.isEnabled()
    assert (panel.path_edit.text(), panel.get_settings().output_path) == before


def test_recorder_error_leaves_recording_state(recording_tab, qtbot, monkeypatch):
    """When the recorder reports that it is no longer recording, the screen says so."""
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'critical', lambda *args, **kwargs: shown.append(args[2]))
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    recording_tab._recorder.recording = False
    recording_tab._on_recorder_error("recorder ended")

    assert shown == ["recorder ended"]
    assert recording_tab.status_panel._state == RecordingState.ERROR
    assert recording_tab.start_btn.isEnabled()
    assert not recording_tab.stop_btn.isEnabled()


def test_failed_start_does_not_show_recording(recording_tab, qtbot):
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    recording_tab._recorder.start_result = False
    received = []
    recording_tab.recording_start_requested.connect(received.append)

    recording_tab._on_start_clicked()

    assert received == []
    assert recording_tab.start_btn.isEnabled()
    assert recording_tab.status_panel._state != RecordingState.RECORDING


def test_stop_still_stops_when_ros_node_is_gone(recording_tab, qtbot, monkeypatch):
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    monkeypatch.setattr(ROS2Thread, "node", property(lambda self: None))

    recording_tab._on_stop_clicked()

    assert recording_tab._recorder.stop_calls == 1
    assert not recording_tab._recorder.is_recording


def test_start_while_recording_does_not_start_again(recording_tab, qtbot):
    """Menu and shortcut reach the same slot as the button; a second Start must be a no-op."""
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    active = []
    recording_tab.recording_active_changed.connect(active.append)

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    recording_tab._on_start_clicked()

    assert recording_tab._recorder.start_calls == 1
    assert active == [True]


def test_save_profile(recording_tab, qtbot, monkeypatch):
    """Test profile save functionality."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab.settings_panel.session_name_edit.setText("test_session")
    
    from PySide6.QtWidgets import QInputDialog, QMessageBox
    monkeypatch.setattr(QInputDialog, 'getText', lambda *args, **kwargs: ("test_profile", True))
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    
    recording_tab._on_save_profile()
    
    profiles = recording_tab.profile_manager.list_profiles()
    assert "test_profile" in profiles


def test_load_profile(recording_tab, qtbot, monkeypatch):
    """Test profile load functionality."""
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    
    profile = RecordingProfile(
        name="test_load_profile",
        selected_topics=[MOCK_TOPICS[0]['name'], MOCK_TOPICS[1]['name']],
        save_path="/tmp/test_load",
        session_name_template="loaded_session",
        max_bag_size_gb=5.0,
    )
    recording_tab.profile_manager.save_profile(profile)
    recording_tab._load_profile_list()
    
    index = recording_tab.profile_combo.findText("test_load_profile")
    recording_tab.profile_combo.setCurrentIndex(index)
    panel = recording_tab.settings_panel
    chosen = (panel.path_edit.text(), panel.get_settings().output_path)
    
    recording_tab._on_load_profile()
    
    assert (panel.path_edit.text(), panel.get_settings().output_path) == chosen
    assert recording_tab.settings_panel.session_name_edit.text() == "loaded_session"
    assert recording_tab.settings_panel.split_size_spin.value() == 5.0
    
    selected_topics = recording_tab.topic_list.get_selected_topics()
    assert MOCK_TOPICS[0]['name'] in selected_topics
    assert MOCK_TOPICS[1]['name'] in selected_topics


def test_load_profile_keeps_its_topics_when_it_changes_the_camera_mode(recording_tab, qtbot, monkeypatch):
    """Going from SVO2 to the profile's bag mode ticks no camera image the profile left out."""
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    monkeypatch.setattr(recording_tab.settings_panel, '_zed_available', True)
    image = '/zedx_boom/zed_node/left/image_rect_color/compressed'
    recording_tab.set_topics(MOCK_TOPICS + [
        {'name': image, 'type': 'sensor_msgs/msg/CompressedImage', 'hz': 15.0, 'category': 'zed'}])
    recording_tab.settings_panel.set_camera_mode('svo2')
    recording_tab.profile_manager.save_profile(RecordingProfile(
        name="bag_profile", selected_topics=['/tf'], save_path="/tmp/test_load", camera_mode="bag"))
    recording_tab._load_profile_list()
    recording_tab.profile_combo.setCurrentIndex(recording_tab.profile_combo.findText("bag_profile"))

    recording_tab._on_load_profile()

    assert recording_tab.settings_panel.get_settings().camera_mode == "bag"
    assert recording_tab.topic_list.get_selected_topics(include_missing=True) == ['/tf']


def test_point_cloud_size_comes_from_the_recorder_not_the_folder(recording_tab, tmp_path):
    recording_tab.topic_list.set_selected_topics(['/tf'])
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    (tmp_path / 'pointcloud').mkdir()
    (tmp_path / 'pointcloud' / '1.laz').write_bytes(b'x' * 999)  # not read
    recording_tab._recorder.session_path = str(tmp_path)
    recording_tab._recorder.laz_bytes = 2048

    recording_tab._update_recording_stats()

    assert recording_tab.status_panel.pointcloud_size.text() == "PointCloud: 2.0 KB"


def test_load_profile_with_svo2_without_sdk_uses_bag(recording_tab, qtbot, monkeypatch):
    """A profile cannot switch on a camera mode that this machine cannot record."""
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    monkeypatch.setattr(recording_tab.settings_panel, '_zed_available', False)
    recording_tab.profile_manager.save_profile(RecordingProfile(
        name="svo2_profile", selected_topics=[], save_path="/tmp/test_load", camera_mode="svo2",
    ))
    recording_tab._load_profile_list()
    recording_tab.profile_combo.setCurrentIndex(recording_tab.profile_combo.findText("svo2_profile"))

    recording_tab._on_load_profile()

    assert recording_tab.settings_panel.camera_mode_combo.currentIndex() == 0
    assert recording_tab.settings_panel.get_settings().camera_mode == "bag"


def test_losing_ros_while_recording_is_reported(recording_tab, qtbot, monkeypatch):
    """LAZ recording runs on the GUI's node: when the node goes, lidar stops being written."""
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: shown.append(args[2]))

    recording_tab._on_connection_changed(False)
    assert shown == []  # idle: the label is enough

    recording_tab._recorder.recording = True
    recording_tab._on_connection_changed(False)

    assert len(shown) == 1
    assert not recording_tab.status_panel.notice_label.isHidden()


def test_recorder_warning_stays_on_screen(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: shown.append(args[2]))

    recording_tab._on_recorder_warning("images go to the bag")

    assert shown == ["images go to the bag"]
    assert "images go to the bag" in recording_tab.status_panel.notice_label.text()
    assert not recording_tab.status_panel.notice_label.isHidden()


def _table(panel):
    table = panel.stats_table
    headers = [table.horizontalHeaderItem(c).text() for c in range(table.columnCount())]
    rows = [[table.item(r, c).text() for c in range(table.columnCount())] for r in range(table.rowCount())]
    return headers, rows


def test_after_stop_the_table_shows_what_is_in_the_bag(recording_tab, qtbot):
    recorder = recording_tab._recorder
    recorder.last_bag_counts = {'/excavator/joints': 1360}
    recorder.last_bag_topics = ['/excavator/joints', '/zedx_boom/left/image']

    recording_tab._on_recorder_stopped()

    headers, rows = _table(recording_tab.status_panel)
    assert headers == recording_tab.status_panel.HEADERS
    assert rows == [['/excavator/joints', '1360'], ['/zedx_boom/left/image', '0']]
    assert '/zedx_boom/left/image' in recording_tab.status_panel.notice_label.text()


def test_a_topic_recorded_far_slower_than_measured_is_reported(recording_tab, qtbot):
    """Run C on the robot: ticking every image topic made the camera publish at 3.9 of 10 Hz."""
    recorder = recording_tab._recorder
    recorder.last_bag_topics = ['/zedx_boom/left/image', '/tf']
    recorder.last_bag_counts = {'/zedx_boom/left/image': 234, '/tf': 600}
    recording_tab._on_hz_updated({'/zedx_boom/left/image': 10.0, '/tf': 10.0})

    recording_tab._on_recorder_stopped()

    notice = recording_tab.status_panel.notice_label.text()
    assert '/zedx_boom/left/image 3.9Hz of 10.0Hz' in notice
    assert '/tf' not in notice


def test_a_recording_too_short_to_judge_is_not_called_slow(recording_tab, qtbot):
    recorder = recording_tab._recorder
    recorder.last_duration_s = 2.0
    recorder.last_bag_topics = ['/tf']
    recorder.last_bag_counts = {'/tf': 3}
    recording_tab._on_hz_updated({'/tf': 10.0})

    recording_tab._on_recorder_stopped()

    assert 'of 10.0Hz' not in recording_tab.status_panel.notice_label.text()


def test_after_stop_unreadable_bag_counts_are_shown_as_unknown(recording_tab, qtbot):
    recorder = recording_tab._recorder
    recorder.last_bag_topics = ['/excavator/joints']
    recorder.last_bag_counts = None

    recording_tab._on_recorder_stopped()

    assert _table(recording_tab.status_panel)[1] == [['/excavator/joints', 'unknown']]
    assert not recording_tab.status_panel.notice_label.isHidden()


def test_while_recording_the_table_lists_the_bag_topics_until_stop(recording_tab, qtbot):
    recording_tab._recorder.last_bag_topics = ['/tf', '/excavator/status']

    _start_with_one_topic(recording_tab)

    assert _table(recording_tab.status_panel)[1] == [['/excavator/status', '—'], ['/tf', '—']]


def _load_profile(recording_tab, monkeypatch, topics):
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    save_path = recording_tab.settings_panel.get_settings().output_path
    recording_tab.profile_manager.save_profile(RecordingProfile(
        name="early_profile", selected_topics=topics, save_path=save_path,
    ))
    recording_tab._load_profile_list()
    recording_tab.profile_combo.setCurrentIndex(recording_tab.profile_combo.findText("early_profile"))
    recording_tab._on_load_profile()


def test_profile_loaded_before_all_topics_are_up_keeps_them_selected(recording_tab, qtbot, monkeypatch):
    wanted = [MOCK_TOPICS[0]['name'], MOCK_TOPICS[2]['name'], MOCK_TOPICS[4]['name']]
    recording_tab.set_topics(MOCK_TOPICS[:2])  # the sensors are not up yet

    _load_profile(recording_tab, monkeypatch, wanted)
    recording_tab.set_topics(MOCK_TOPICS)  # a later refresh finds them

    assert sorted(recording_tab.topic_list.get_selected_topics()) == sorted(wanted)


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_about_selected_topics_that_are_not_available(
        recording_tab, qtbot, monkeypatch, answer_yes):
    from PySide6.QtWidgets import QMessageBox
    asked = []

    def question(parent, title, text, *args, **kwargs):
        asked.append(text)
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)
    present, absent = MOCK_TOPICS[0]['name'], MOCK_TOPICS[2]['name']
    recording_tab.set_topics(MOCK_TOPICS[:2])
    _load_profile(recording_tab, monkeypatch, [present, absent])

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert len(asked) == 1 and absent in asked[0]
    if answer_yes:
        recorded = [t['name'] for t in recording_tab._recorder.started_with.topics]
        assert recorded == [present, absent]
    else:
        assert recording_tab._recorder.start_calls == 0


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_about_topics_whose_message_type_is_not_installed(
        recording_tab, qtbot, monkeypatch, answer_yes):
    from PySide6.QtWidgets import QMessageBox
    asked = []

    def question(parent, title, text, *args, **kwargs):
        asked.append(text)
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)
    gnss, status = MOCK_TOPICS[0]['name'], MOCK_TOPICS[1]['name']
    monkeypatch.setattr("ros2_bag_gui.widgets.recording_tab.unloadable_types",
                        lambda topics: {status: 'excavator_msgs/msg/WorkAnchorStatus'})
    recording_tab.topic_list.set_selected_topics([gnss, status])

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert len(asked) == 1 and status in asked[0]
    if answer_yes:
        assert [t['name'] for t in recording_tab._recorder.started_with.topics] == [gnss]
        assert status in recording_tab.status_panel.notice_label.text()
    else:
        assert recording_tab._recorder.start_calls == 0


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_when_another_recorder_is_running(recording_tab, qtbot, monkeypatch, answer_yes):
    from PySide6.QtWidgets import QMessageBox
    asked = []

    def question(parent, title, text, *args, **kwargs):
        asked.append(text)
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)
    monkeypatch.setattr(
        "ros2_bag_gui.widgets.recording_tab.find_other_recorders", lambda: [4242], raising=False)
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert len(asked) == 1 and "4242" in asked[0]
    assert recording_tab._recorder.start_calls == (1 if answer_yes else 0)


@pytest.mark.parametrize("split_mode, expected_bytes, expected_seconds", [
    ("size", 2 * 1024**3, 0),
    ("time", 0, 45 * 60),
    ("none", 0, 0),
])
def test_split_mode_reaches_the_recorder(
        recording_tab, qtbot, split_mode, expected_bytes, expected_seconds):
    recording_tab.settings_panel._settings_manager.update(
        split_mode=split_mode, split_size_gb=2.0, split_time_minutes=45)
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    config = recording_tab._recorder.started_with
    assert config.max_bagfile_size == expected_bytes
    assert getattr(config, 'max_bag_duration', None) == expected_seconds


def _disk_with(monkeypatch, free_gb):
    from collections import namedtuple
    usage = namedtuple('usage', 'total used free')
    monkeypatch.setattr(
        'shutil.disk_usage',
        lambda path: usage(100 * 1024**3, int((100 - free_gb) * 1024**3), int(free_gb * 1024**3)),
    )


def _start_with_one_topic(recording_tab):
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_when_a_zed_driver_is_already_recording(recording_tab, qtbot, monkeypatch, answer_yes):
    from PySide6.QtWidgets import QMessageBox
    asked = []

    def question(parent, title, text, *args, **kwargs):
        asked.append(text)
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)
    driver = '/zedx_cabin/zedx_cabin_node'
    recording_tab._recorder.busy_svo_drivers = [driver]

    _start_with_one_topic(recording_tab)

    assert len(asked) == 1 and driver in asked[0]
    assert recording_tab._recorder.stopped_drivers == ([driver] if answer_yes else None)
    assert recording_tab._recorder.is_recording == answer_yes


def test_svo2_mode_starts_without_any_topic(recording_tab, qtbot):
    recording_tab.settings_panel._settings_manager.update(camera_mode='svo2')

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert recording_tab._recorder.started_with.topics == []


def test_closing_while_a_zed_driver_does_not_stop_says_how_to_stop_it(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'critical', lambda *args, **kwargs: shown.append(args[2]))
    recorder = recording_tab._recorder
    recorder.recording = True
    recorder.driver_stop_failures = [
        'ros2 service call /zedx_cabin/zedx_cabin_node/stop_svo_rec std_srvs/srv/Trigger']

    recording_tab.cleanup()

    assert recorder.stop_calls == 1
    assert len(shown) == 1 and 'stop_svo_rec' in shown[0]


def test_chosen_svo2_camera_reaches_the_recorder(recording_tab, qtbot):
    recording_tab.settings_panel._settings_manager.update(svo2_camera_serial='45233238')

    _start_with_one_topic(recording_tab)

    assert recording_tab._recorder.started_with.svo2_camera_serial == '45233238'


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_when_the_disk_is_nearly_full(recording_tab, qtbot, monkeypatch, answer_yes):
    from PySide6.QtWidgets import QMessageBox
    asked = []

    def question(parent, title, text, *args, **kwargs):
        asked.append(text)
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: None)
    _disk_with(monkeypatch, free_gb=3)

    _start_with_one_topic(recording_tab)

    assert len(asked) == 1
    assert recording_tab._recorder.start_calls == (1 if answer_yes else 0)


def test_start_is_refused_when_the_output_path_cannot_be_created(recording_tab, qtbot, monkeypatch, tmp_path):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'critical', lambda *args, **kwargs: shown.append(args[2]))
    blocker = tmp_path / "a_file"
    blocker.write_text("")
    recording_tab.settings_panel._settings_manager.update(output_path=str(blocker / "recordings"))

    _start_with_one_topic(recording_tab)

    assert len(shown) == 1
    assert recording_tab._recorder.start_calls == 0


def test_recording_is_stopped_once_when_the_disk_runs_full(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'critical', lambda *args, **kwargs: shown.append(args[2]))
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: shown.append(args[2]))
    _start_with_one_topic(recording_tab)
    recording_tab.status_panel.set_state(RecordingState.RECORDING)
    recording_tab.status_panel._timer.stop()
    _disk_with(monkeypatch, free_gb=0.5)

    for _ in range(5):  # five one-second ticks with the disk nearly full
        recording_tab.status_panel._on_timer_tick()
    QApplication.processEvents()

    assert recording_tab._recorder.stop_calls == 1
    assert recording_tab._recorder.stop_reason
    assert len(shown) == 1
    assert recording_tab.start_btn.isEnabled()


def test_a_later_recording_is_stopped_automatically_too(recording_tab, qtbot, monkeypatch):
    """The disk can stay below the warning level between two recordings."""
    from PySide6.QtWidgets import QMessageBox
    for dialog in ('critical', 'warning'):
        monkeypatch.setattr(QMessageBox, dialog, lambda *args, **kwargs: None)
    monkeypatch.setattr(QMessageBox, 'question', lambda *args, **kwargs: QMessageBox.StandardButton.Yes)

    for recording_number in (1, 2):
        _disk_with(monkeypatch, free_gb=3)
        _start_with_one_topic(recording_tab)
        assert recording_tab._recorder.is_recording
        _disk_with(monkeypatch, free_gb=0.5)
        recording_tab.status_panel._on_timer_tick()
        QApplication.processEvents()

        assert recording_tab._recorder.stop_calls == recording_number


def test_recording_is_stopped_while_the_low_space_warning_is_still_open(recording_tab, qtbot, monkeypatch):
    """Driven by the panel's real timer: an open dialog must not hold it back."""
    from PySide6.QtWidgets import QMessageBox
    recorder = recording_tab._recorder
    monkeypatch.setattr(QMessageBox, 'critical', lambda *args, **kwargs: None)
    monkeypatch.setattr(QMessageBox, 'question', lambda *args, **kwargs: QMessageBox.StandardButton.Yes)
    stopped_while_open = []

    def warning_left_open(*args, **kwargs):
        # The operator does not dismiss it; meanwhile the disk runs full.
        _disk_with(monkeypatch, free_gb=0.5)
        qtbot.waitUntil(lambda: recorder.stop_calls == 1, timeout=5000)
        stopped_while_open.append(True)

    monkeypatch.setattr(QMessageBox, 'warning', warning_left_open)
    _disk_with(monkeypatch, free_gb=50)
    recording_tab.topic_list.list_btn.setChecked(True)
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Checked)
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.setInterval(20)
    # The fall below the warning level is noticed by a timer tick, so the
    # warning comes out of the timer's own slot.
    _disk_with(monkeypatch, free_gb=3)

    qtbot.waitUntil(lambda: stopped_while_open == [True], timeout=10000)

    assert recorder.stop_calls == 1


def test_elapsed_time_starts_at_zero_for_each_recording(recording_tab, qtbot):
    panel = recording_tab.status_panel
    panel.set_state(RecordingState.RECORDING)
    panel._timer.stop()
    panel._on_timer_tick()
    panel._on_timer_tick()
    panel.set_state(RecordingState.STOPPED)

    panel.set_state(RecordingState.RECORDING)
    panel._timer.stop()

    assert panel.elapsed_label.text() == "00:00:00"


def test_disk_critical_is_reported_once_not_every_second(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: shown.append(args[2]))
    _start_with_one_topic(recording_tab)
    _disk_with(monkeypatch, free_gb=3)

    for _ in range(5):
        recording_tab.status_panel._on_timer_tick()
    QApplication.processEvents()

    assert len(shown) == 1
    assert recording_tab._recorder.stop_calls == 0

    _disk_with(monkeypatch, free_gb=50)
    recording_tab.status_panel._on_timer_tick()
    _disk_with(monkeypatch, free_gb=3)
    recording_tab.status_panel._on_timer_tick()
    QApplication.processEvents()

    assert len(shown) == 2  # a new fall below the limit is a new warning


def test_delete_profile(recording_tab, qtbot, monkeypatch):
    """Test profile delete functionality."""
    profile = RecordingProfile(
        name="test_delete_profile",
        selected_topics=[],
        save_path="/tmp/test"
    )
    recording_tab.profile_manager.save_profile(profile)
    recording_tab._load_profile_list()
    
    index = recording_tab.profile_combo.findText("test_delete_profile")
    recording_tab.profile_combo.setCurrentIndex(index)
    
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, 'question', lambda *args, **kwargs: QMessageBox.StandardButton.Yes)
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    
    recording_tab._on_delete_profile()
    
    profiles = recording_tab.profile_manager.list_profiles()
    assert "test_delete_profile" not in profiles


def test_profile_save_load_cycle(recording_tab, qtbot, monkeypatch):
    """Test complete save/load cycle."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    second_item = recording_tab.topic_list.tree.topLevelItem(1)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    second_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab.settings_panel.path_edit.setText("/tmp/cycle_test")
    recording_tab.settings_panel.session_name_edit.setText("cycle_session")
    recording_tab.settings_panel.split_size_spin.setValue(4.5)
    
    from PySide6.QtWidgets import QInputDialog, QMessageBox
    monkeypatch.setattr(QInputDialog, 'getText', lambda *args, **kwargs: ("cycle_profile", True))
    monkeypatch.setattr(QMessageBox, 'information', lambda *args, **kwargs: None)
    
    recording_tab._on_save_profile()
    
    recording_tab.topic_list.tree.topLevelItem(0).setCheckState(0, Qt.CheckState.Unchecked)
    recording_tab.topic_list.tree.topLevelItem(1).setCheckState(0, Qt.CheckState.Unchecked)
    recording_tab.settings_panel.path_edit.setText("/tmp/chosen_since")
    recording_tab.settings_panel.session_name_edit.setText("")
    
    index = recording_tab.profile_combo.findText("cycle_profile")
    recording_tab.profile_combo.setCurrentIndex(index)
    recording_tab._on_load_profile()
    
    assert recording_tab.settings_panel.path_edit.text() == "/tmp/chosen_since"
    assert recording_tab.settings_panel.session_name_edit.text() == "cycle_session"
    assert recording_tab.settings_panel.split_size_spin.value() == 4.5
    
    selected = recording_tab.topic_list.get_selected_topics()
    assert len(selected) == 2


ZED_NODE = '/zedx_cabin/zedx_cabin_node'
SENSOR_TOPICS = [
    {'name': '/lidar_boom/points', 'type': 'sensor_msgs/msg/PointCloud2', 'hz': 10.0, 'category': 'lidar'},
    {'name': '/lidar_boom/imu', 'type': 'sensor_msgs/msg/Imu', 'hz': 100.0, 'category': 'lidar'},
    {'name': '/lidar_boom/lidar_packets', 'type': 'ouster_sensor_msgs/msg/PacketMsg', 'hz': 320.0,
     'category': 'lidar'},
    {'name': '/lidar_cabin/points', 'type': 'sensor_msgs/msg/PointCloud2', 'hz': 10.0, 'category': 'lidar'},
    {'name': f'{ZED_NODE}/left/image_rect_color/compressed', 'type': 'sensor_msgs/msg/CompressedImage',
     'hz': 10.0, 'category': 'zed'},
    {'name': f'{ZED_NODE}/right/image_rect_color/compressed', 'type': 'sensor_msgs/msg/CompressedImage',
     'hz': 10.0, 'category': 'zed'},
    {'name': f'{ZED_NODE}/left/image_rect_color', 'type': 'sensor_msgs/msg/Image', 'hz': 10.0, 'category': 'zed'},
    {'name': f'{ZED_NODE}/imu/data', 'type': 'sensor_msgs/msg/Imu', 'hz': 100.0, 'category': 'zed'},
    {'name': '/excavator/status', 'type': 'std_msgs/msg/String', 'hz': 1.0, 'category': 'excavator'},
]
CABIN_IMAGES = {f'{ZED_NODE}/left/image_rect_color/compressed', f'{ZED_NODE}/right/image_rect_color/compressed'}


def _selected(tab):
    return set(tab.topic_list.get_selected_topics(include_missing=True))


def _switch(tab, sensor, on):
    tab.settings_panel.sensor_checks[sensor].setChecked(on)


def test_switching_a_lidar_off_unticks_every_topic_of_it(recording_tab):
    recording_tab.set_topics(SENSOR_TOPICS)
    recording_tab.topic_list.set_selected_topics(
        ['/lidar_boom/points', '/lidar_boom/lidar_packets', '/lidar_cabin/points', '/excavator/status'])

    _switch(recording_tab, 'lidar_boom', False)

    assert _selected(recording_tab) == {'/lidar_cabin/points', '/excavator/status'}
    assert not recording_tab.settings_panel.lidar_boom_mode_combo.isEnabled()


def test_switching_a_lidar_on_ticks_its_topics_but_the_raw_packets(recording_tab):
    recording_tab.set_topics(SENSOR_TOPICS)
    _switch(recording_tab, 'lidar_boom', False)

    _switch(recording_tab, 'lidar_boom', True)

    assert _selected(recording_tab) == {'/lidar_boom/points', '/lidar_boom/imu'}


def test_the_camera_mode_decides_whether_a_switched_on_camera_ticks_its_images(recording_tab):
    recording_tab.set_topics(SENSOR_TOPICS)
    _switch(recording_tab, 'camera_cabin', False)
    _switch(recording_tab, 'camera_cabin', True)  # camera mode Bag
    assert _selected(recording_tab) == {f'{ZED_NODE}/imu/data'} | CABIN_IMAGES

    recording_tab.settings_panel.camera_mode_combo.setCurrentIndex(1)  # SVO2 holds the images
    assert _selected(recording_tab) == {f'{ZED_NODE}/imu/data'}

    recording_tab.settings_panel.camera_mode_combo.setCurrentIndex(0)
    assert _selected(recording_tab) == {f'{ZED_NODE}/imu/data'} | CABIN_IMAGES


def test_a_topic_is_ticked_by_its_switch_the_first_time_it_shows_up_only(recording_tab):
    recording_tab._on_topics_discovered(SENSOR_TOPICS)
    assert _selected(recording_tab) == {
        '/lidar_boom/points', '/lidar_boom/imu', '/lidar_cabin/points', f'{ZED_NODE}/imu/data'} | CABIN_IMAGES

    recording_tab.topic_list.set_selected_topics(_selected(recording_tab) - {'/lidar_cabin/points'})
    recording_tab._on_topics_discovered(SENSOR_TOPICS + [
        {'name': '/lidar_cabin/imu', 'type': 'sensor_msgs/msg/Imu', 'hz': 100.0, 'category': 'lidar'}])

    assert '/lidar_cabin/imu' in _selected(recording_tab)
    assert '/lidar_cabin/points' not in _selected(recording_tab)  # unticked by the operator


def test_a_switched_off_sensor_ticks_nothing_when_its_topics_show_up(recording_tab):
    _switch(recording_tab, 'lidar_cabin', False)

    recording_tab._on_topics_discovered(SENSOR_TOPICS)

    assert '/lidar_cabin/points' not in _selected(recording_tab)


def test_camera_switches_reach_the_recorder(recording_tab, qtbot):
    _switch(recording_tab, 'camera_cabin', False)

    _start_with_one_topic(recording_tab)

    assert recording_tab._recorder.started_with.cameras == {'boom': True, 'cabin': False}


def test_svo2_with_every_camera_switched_off_needs_a_topic(recording_tab, qtbot, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    shown = []
    monkeypatch.setattr(QMessageBox, 'warning', lambda *args, **kwargs: shown.append(args[1]))
    _switch(recording_tab, 'camera_boom', False)
    _switch(recording_tab, 'camera_cabin', False)
    recording_tab.settings_panel._settings_manager.update(camera_mode='svo2')

    recording_tab._on_start_clicked()

    assert recording_tab._recorder.start_calls == 0
    assert len(shown) == 1


def _answering(monkeypatch, answer_yes, asked):
    from PySide6.QtWidgets import QMessageBox

    def question(*args, **kwargs):
        asked.append(args[1])
        return QMessageBox.StandardButton.Yes if answer_yes else QMessageBox.StandardButton.No

    monkeypatch.setattr(QMessageBox, 'question', question)


@pytest.mark.parametrize("answer_yes", [False, True])
def test_start_asks_before_a_topic_that_fills_the_disk_fast(recording_tab, qtbot, monkeypatch, answer_yes):
    asked = []
    _answering(monkeypatch, answer_yes, asked)
    recording_tab.topic_list.set_selected_topics(['/lidar_boom/points', '/tf'])
    recording_tab._on_rates_updated({'/lidar_boom/points': 31e6, '/tf': 1e4})  # 112 and 0.04 GB/h

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert len(asked) == 1
    assert recording_tab._recorder.start_calls == (1 if answer_yes else 0)


def test_start_asks_when_a_lidar_goes_to_laz_and_into_the_bag(recording_tab, qtbot, monkeypatch):
    asked = []
    _answering(monkeypatch, False, asked)
    recording_tab.settings_panel.set_lidar_modes('both', 'bag')
    recording_tab.topic_list.set_selected_topics(['/lidar_boom/points'])

    recording_tab._on_start_clicked()

    assert len(asked) == 1
    assert recording_tab._recorder.start_calls == 0


def test_start_asks_about_the_images_of_a_camera_switched_off_in_svo2_mode(recording_tab, qtbot, monkeypatch):
    asked = []
    _answering(monkeypatch, False, asked)
    image = f'{ZED_NODE}/left/image_rect_color/compressed'
    recording_tab.set_topics(SENSOR_TOPICS)
    _switch(recording_tab, 'camera_cabin', False)
    recording_tab.settings_panel._settings_manager.update(camera_mode='svo2')
    recording_tab.topic_list.set_selected_topics([image])  # no SVO2 records this camera: the bag does
    recording_tab._on_rates_updated({image: 4.3e6})  # 15.5 GB/h

    recording_tab._on_start_clicked()

    assert len(asked) == 1
    assert recording_tab._recorder.start_calls == 0


def test_a_light_recording_starts_without_a_question(recording_tab, qtbot, monkeypatch):
    asked = []
    _answering(monkeypatch, False, asked)
    recording_tab.topic_list.set_selected_topics(['/tf'])
    recording_tab._on_rates_updated({'/tf': 1e4})

    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()

    assert asked == []
    assert recording_tab._recorder.start_calls == 1


def test_reset_connects_anew_and_keeps_the_ticks(recording_tab, monkeypatch):
    stopped = []
    monkeypatch.setattr(ROS2Thread, "stop", lambda self: stopped.append(self))
    old = recording_tab._ros2_thread
    recording_tab.topic_list.set_selected_topics(['/tf'])
    recording_tab._on_rates_updated({'/tf': 1e6})
    recording_tab.status_panel.add_notice("from the last recording")

    recording_tab.reset_btn.click()

    new = recording_tab._ros2_thread
    assert stopped == [old] and new is not old
    assert new._hz_topics == {'/tf'}  # measured again on the new connection
    assert recording_tab.topic_list.get_selected_topics(include_missing=True) == ['/tf']
    assert recording_tab._measured_gb_per_hour == {}
    assert recording_tab.status_panel.notice_label.text() == ''

    old.topic_list_updated.emit([MOCK_TOPICS[0]])  # the dropped connection has no more say
    new.topic_list_updated.emit(MOCK_TOPICS)
    assert recording_tab.topic_list._topics == MOCK_TOPICS


def test_reset_waits_until_the_recording_is_stopped(recording_tab, qtbot):
    _start_with_one_topic(recording_tab)
    old = recording_tab._ros2_thread

    recording_tab._on_reset_clicked()

    assert not recording_tab.reset_btn.isEnabled()
    assert recording_tab._ros2_thread is old


def test_reset(recording_tab, qtbot):
    """Test reset functionality."""
    recording_tab.topic_list.list_btn.setChecked(True)
    first_item = recording_tab.topic_list.tree.topLevelItem(0)
    first_item.setCheckState(0, Qt.CheckState.Checked)
    
    recording_tab._on_start_clicked()
    recording_tab.status_panel._timer.stop()
    
    recording_tab.reset()
    
    assert recording_tab.start_btn.isEnabled()
    assert not recording_tab.stop_btn.isEnabled()
    assert recording_tab.status_panel._state == RecordingState.READY
