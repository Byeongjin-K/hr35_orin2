"""Settings panel widget."""
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox, QLabel,
    QLineEdit, QPushButton, QFileDialog, QComboBox, QSpinBox,
    QDoubleSpinBox, QCheckBox
)
from PySide6.QtCore import Signal
from ros2_bag_gui.config.settings import SettingsManager, AppSettings
from ros2_bag_gui.zed.sdk_check import is_zed_sdk_available, list_zed_cameras
from ros2_bag_gui.zed.camera_names import camera_label, camera_names_by_serial
from pathlib import Path

_LIDAR_SWITCH_TIP = ("켜면 이 라이다의 토픽을 체크합니다(원시 *_packets 제외). "
                     "끄면 이 라이다의 토픽을 모두 해제합니다.")
_CAMERA_SWITCH_TIP = ("켜면 이 카메라의 가벼운 토픽과, Bag에 포함·둘 다 모드면 left/right 압축 영상을 "
                      "체크하고, SVO2 모드면 SVO2로 녹화합니다. 끄면 토픽을 모두 해제하고 SVO2도 "
                      "녹화하지 않습니다.")


class SettingsPanel(QWidget):
    """Panel for recording settings."""
    
    settings_changed = Signal()
    sensor_toggled = Signal(str, bool)  # sensor (lidar_boom, ..., camera_cabin), switched on
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self._settings_manager = SettingsManager()
        self._setup_ui()
        self._load_settings()
    
    def _setup_ui(self):
        layout = QVBoxLayout(self)
        
        # Output path section
        path_group = QGroupBox("Output Path")
        path_layout = QHBoxLayout(path_group)
        
        self.path_edit = QLineEdit()
        self.path_edit.setPlaceholderText("Select output directory...")
        self.path_edit.setReadOnly(True)
        
        self.browse_btn = QPushButton("Browse...")
        self.browse_btn.clicked.connect(self._on_browse)
        
        path_layout.addWidget(self.path_edit)
        path_layout.addWidget(self.browse_btn)
        layout.addWidget(path_group)
        
        # Session settings
        session_group = QGroupBox("Session Settings")
        session_layout = QVBoxLayout(session_group)
        
        # Session name
        name_layout = QHBoxLayout()
        name_layout.addWidget(QLabel("Session Name:"))
        self.session_name_edit = QLineEdit()
        self.session_name_edit.setPlaceholderText("Enter session name...")
        self.session_name_edit.textChanged.connect(self._on_settings_changed)
        name_layout.addWidget(self.session_name_edit)
        session_layout.addLayout(name_layout)
        
        # File split mode
        split_layout = QHBoxLayout()
        split_layout.addWidget(QLabel("Split Mode:"))
        self.split_combo = QComboBox()
        self.split_combo.addItems(["By Size", "By Time", "No Split"])
        self.split_combo.currentIndexChanged.connect(self._on_split_mode_changed)
        split_layout.addWidget(self.split_combo)
        session_layout.addLayout(split_layout)
        
        # Split size
        size_layout = QHBoxLayout()
        size_layout.addWidget(QLabel("Split Size (GB):"))
        self.split_size_spin = QDoubleSpinBox()
        self.split_size_spin.setRange(0.5, 100.0)
        self.split_size_spin.setValue(3.0)
        self.split_size_spin.setSingleStep(0.5)
        self.split_size_spin.valueChanged.connect(self._on_settings_changed)
        size_layout.addWidget(self.split_size_spin)
        session_layout.addLayout(size_layout)
        
        # Split time
        time_layout = QHBoxLayout()
        time_layout.addWidget(QLabel("Split Time (min):"))
        self.split_time_spin = QSpinBox()
        self.split_time_spin.setRange(1, 1440)
        self.split_time_spin.setValue(30)
        self.split_time_spin.valueChanged.connect(self._on_settings_changed)
        time_layout.addWidget(self.split_time_spin)
        session_layout.addLayout(time_layout)
        
        layout.addWidget(session_group)
        
        # LiDAR recording mode
        lidar_group = QGroupBox("LiDAR Recording Mode")
        lidar_layout = QVBoxLayout(lidar_group)
        
        self.sensor_checks: dict[str, QCheckBox] = {}
        self.lidar_boom_mode_combo = self._add_lidar_mode_row(lidar_layout, "붐 LiDAR:", 'lidar_boom')
        self.lidar_cabin_mode_combo = self._add_lidar_mode_row(lidar_layout, "캐빈 LiDAR:", 'lidar_cabin')
        
        self.lidar_info_label = QLabel(
            "ℹ️ LAZ 모드: LiDAR PointCloud2 → pointcloud/ 폴더에 프레임별 저장. "
            "두 라이다를 모두 LAZ로 두면 토픽별 하위 폴더로 나뉩니다.")
        self.lidar_info_label.setStyleSheet("color: gray; font-size: 11px;")
        self.lidar_info_label.setWordWrap(True)
        lidar_layout.addWidget(self.lidar_info_label)
        
        layout.addWidget(lidar_group)
        
        # Camera recording mode
        camera_group = QGroupBox("Camera Recording Mode")
        camera_layout = QVBoxLayout(camera_group)
        
        camera_switch_layout = QHBoxLayout()
        camera_switch_layout.addWidget(QLabel("카메라:"))
        self._add_sensor_switch(camera_switch_layout, "붐 카메라", 'camera_boom')
        self._add_sensor_switch(camera_switch_layout, "캐빈 카메라", 'camera_cabin')
        camera_switch_layout.addStretch()
        camera_layout.addLayout(camera_switch_layout)

        camera_mode_layout = QHBoxLayout()
        camera_mode_layout.addWidget(QLabel("Mode:"))
        self.camera_mode_combo = QComboBox()
        self.camera_mode_combo.addItems(["Bag에 포함", "SVO2 분리 저장", "둘 다"])
        self.camera_mode_combo.currentIndexChanged.connect(self._on_settings_changed)
        camera_mode_layout.addWidget(self.camera_mode_combo)
        camera_layout.addLayout(camera_mode_layout)

        # SVO2 opens the camera itself, not through ROS: which one, by serial number
        svo2_camera_layout = QHBoxLayout()
        svo2_camera_layout.addWidget(QLabel("SVO2 카메라:"))
        self.svo2_camera_combo = QComboBox()
        self.svo2_camera_combo.setToolTip(
            "ZED ROS 드라이버가 켜진 카메라(사용 불가로 표시)는 그 드라이버가 SVO2를 씁니다. "
            "여기서 고를 것은 드라이버 없이 GUI가 직접 여는 카메라입니다. "
            "이름은 hr35_bringup 설정(zedx_*_params.yaml)의 카메라 이름입니다.")
        self.svo2_camera_combo.currentIndexChanged.connect(self._on_settings_changed)
        svo2_camera_layout.addWidget(self.svo2_camera_combo, 1)
        self.svo2_camera_refresh_btn = QPushButton("↻")
        self.svo2_camera_refresh_btn.setToolTip("연결된 ZED 카메라 다시 찾기")
        self.svo2_camera_refresh_btn.clicked.connect(self.refresh_svo2_cameras)
        svo2_camera_layout.addWidget(self.svo2_camera_refresh_btn)
        camera_layout.addLayout(svo2_camera_layout)
        
        # ZED SDK status label
        self._zed_available = is_zed_sdk_available()
        if not self._zed_available:
            self.camera_sdk_label = QLabel("⚠️ ZED SDK 미설치 — SVO2 옵션 비활성화됨")
            self.camera_sdk_label.setStyleSheet("color: #e67e22; font-size: 11px;")
            self.camera_sdk_label.setWordWrap(True)
            camera_layout.addWidget(self.camera_sdk_label)
            # Disable SVO2 options (index 1 = SVO2, index 2 = both)
            model = self.camera_mode_combo.model()
            model.item(1).setEnabled(False)
            model.item(2).setEnabled(False)
        else:
            self.camera_sdk_label = QLabel("✅ ZED SDK 사용 가능 — SVO2 녹화 지원")
            self.camera_sdk_label.setStyleSheet("color: #27ae60; font-size: 11px;")
            camera_layout.addWidget(self.camera_sdk_label)
        
        layout.addWidget(camera_group)
        layout.addStretch()
    
    def _add_lidar_mode_row(self, layout, label: str, sensor: str) -> QComboBox:
        row = QHBoxLayout()
        switch = self._add_sensor_switch(row, label, sensor)
        combo = QComboBox()
        combo.addItems(["Bag에 포함", "LAZ 분리 저장", "둘 다"])
        combo.currentIndexChanged.connect(self._on_settings_changed)
        switch.toggled.connect(combo.setEnabled)  # a lidar switched off has no mode to choose
        row.addWidget(combo)
        layout.addLayout(row)
        return combo

    def _add_sensor_switch(self, row, label: str, sensor: str) -> QCheckBox:
        switch = QCheckBox(label)
        switch.setToolTip(_LIDAR_SWITCH_TIP if sensor.startswith('lidar') else _CAMERA_SWITCH_TIP)
        switch.toggled.connect(lambda on, s=sensor: self._on_sensor_toggled(s, on))
        row.addWidget(switch)
        self.sensor_checks[sensor] = switch
        return switch

    def _on_sensor_toggled(self, sensor: str, on: bool):
        self._on_settings_changed()
        self.sensor_toggled.emit(sensor, on)

    def _on_browse(self):
        """Open folder selection dialog."""
        path = QFileDialog.getExistingDirectory(
            self,
            "Select Output Directory",
            self.path_edit.text() or str(Path.home())
        )
        if path:
            self.path_edit.setText(path)
            self._on_settings_changed()
    
    def _on_split_mode_changed(self, index: int):
        """Handle split mode change."""
        # Enable/disable relevant controls
        self.split_size_spin.setEnabled(index == 0)
        self.split_time_spin.setEnabled(index == 1)
        self._on_settings_changed()
    
    def _on_settings_changed(self):
        """Save settings when changed."""
        self._save_settings()
        self.settings_changed.emit()
    
    def _load_settings(self):
        """Load settings into UI.

        Signals are blocked during bulk loading to prevent premature saves
        that could overwrite persisted values (e.g. output_path, lidar modes)
        before all widgets are updated.
        """
        s = self._settings_manager.settings

        widgets = [
            self.session_name_edit, self.split_combo,
            self.split_size_spin, self.split_time_spin,
            self.lidar_boom_mode_combo, self.lidar_cabin_mode_combo,
            self.camera_mode_combo, self.svo2_camera_combo,
            *self.sensor_checks.values(),
        ]
        for w in widgets:
            w.blockSignals(True)

        self.path_edit.setText(s.output_path)
        self.session_name_edit.setText(s.session_name)

        mode_map = {"size": 0, "time": 1, "none": 2}
        self.split_combo.setCurrentIndex(mode_map.get(s.split_mode, 0))

        self.split_size_spin.setValue(s.split_size_gb)
        self.split_time_spin.setValue(s.split_time_minutes)

        lidar_mode_map = {"bag": 0, "laz": 1, "both": 2}
        self.lidar_boom_mode_combo.setCurrentIndex(lidar_mode_map.get(s.lidar_boom_mode, 0))
        self.lidar_cabin_mode_combo.setCurrentIndex(lidar_mode_map.get(s.lidar_cabin_mode, 0))
        for sensor, switch in self.sensor_checks.items():
            switch.setChecked(getattr(s, f'{sensor}_enabled'))
        self.lidar_boom_mode_combo.setEnabled(s.lidar_boom_enabled)
        self.lidar_cabin_mode_combo.setEnabled(s.lidar_cabin_enabled)

        camera_mode_map = {"bag": 0, "svo2": 1, "both": 2}
        idx = camera_mode_map.get(s.camera_mode, 0)
        camera_mode_unavailable = not self._zed_available and idx > 0
        if camera_mode_unavailable:
            idx = 0
        self.camera_mode_combo.setCurrentIndex(idx)
        self._fill_svo2_cameras(s.svo2_camera_serial)

        for w in widgets:
            w.blockSignals(False)

        if camera_mode_unavailable:
            # The combo cannot show a mode the stored settings do not have:
            # recording uses the stored value, so store what is shown.
            self._settings_manager.update(camera_mode="bag")

        # Enable/disable split controls without triggering save
        split_idx = self.split_combo.currentIndex()
        self.split_size_spin.setEnabled(split_idx == 0)
        self.split_time_spin.setEnabled(split_idx == 1)
    
    def sensor_switches(self) -> dict[str, bool]:
        """Which sensors are switched on: lidar_boom, lidar_cabin, camera_boom, camera_cabin."""
        return {sensor: switch.isChecked() for sensor, switch in self.sensor_checks.items()}

    def camera_switches(self) -> dict[str, bool]:
        """Which cameras are switched on, by position ('boom', 'cabin'), as the recorder expects."""
        return {sensor.removeprefix('camera_'): on for sensor, on in self.sensor_switches().items()
                if sensor.startswith('camera_')}

    def lidar_modes(self) -> dict[str, str]:
        """The chosen mode per lidar, keyed the way the recorder expects."""
        s = self.get_settings()
        return {'boom': s.lidar_boom_mode, 'cabin': s.lidar_cabin_mode}

    def set_lidar_modes(self, boom: str, cabin: str) -> None:
        """Select both lidar modes (e.g. from a profile)."""
        index = {"bag": 0, "laz": 1, "both": 2}
        self.lidar_boom_mode_combo.setCurrentIndex(index.get(boom, 0))
        self.lidar_cabin_mode_combo.setCurrentIndex(index.get(cabin, 0))

    def set_camera_mode(self, mode: str) -> bool:
        """Select a camera mode (e.g. from a profile).

        Returns False if the mode needs the ZED SDK and it is not there; the
        panel then shows, and stores, "bag".
        """
        idx = {"bag": 0, "svo2": 1, "both": 2}.get(mode, 0)
        available = self._zed_available or idx == 0
        self.camera_mode_combo.setCurrentIndex(idx if available else 0)
        return available

    def apply_profile(self, profile) -> bool:
        """Show a profile's settings, all but its output path.

        Returns False if its camera mode needs the ZED SDK and it is not there.
        """
        self.session_name_edit.setText(profile.session_name_template)
        self.split_size_spin.setValue(profile.max_bag_size_gb)
        if profile.split_mode is not None:
            self.split_combo.setCurrentIndex({"size": 0, "time": 1, "none": 2}.get(profile.split_mode, 0))
        if profile.split_time_minutes is not None:
            self.split_time_spin.setValue(profile.split_time_minutes)
        self.set_lidar_modes(profile.lidar_boom_mode, profile.lidar_cabin_mode)
        for sensor, on in (profile.sensors or {}).items():
            if sensor in self.sensor_checks:
                self.sensor_checks[sensor].setChecked(bool(on))
        camera_mode_ok = self.set_camera_mode(profile.camera_mode)
        if profile.svo2_camera_serial is not None:
            self.svo2_camera_combo.blockSignals(True)  # saved once below
            self._fill_svo2_cameras(profile.svo2_camera_serial)
            self.svo2_camera_combo.blockSignals(False)
        self._on_settings_changed()
        return camera_mode_ok

    def _fill_svo2_cameras(self, selected: str) -> None:
        """List the connected ZED cameras; a chosen one that is not connected stays chosen."""
        combo = self.svo2_camera_combo
        combo.clear()
        combo.addItem("자동 (드라이버가 없는 카메라 중 먼저 열리는 것)", "")
        names = camera_names_by_serial() if self._zed_available else {}
        for serial, _model, available in list_zed_cameras() if self._zed_available else []:
            combo.addItem(
                f"{camera_label(serial, names.get(serial, ''))}"
                f" · {'사용 가능' if available else '사용 불가(드라이버 사용 중)'}", serial)
        if selected and combo.findData(selected) < 0:
            combo.addItem(f"{camera_label(selected)} · 연결 안 됨", selected)
        combo.setCurrentIndex(max(combo.findData(selected), 0))
        combo.setEnabled(self._zed_available)
        self.svo2_camera_refresh_btn.setEnabled(self._zed_available)

    def refresh_svo2_cameras(self):
        """Look for the connected ZED cameras again; the chosen one stays chosen."""
        self.svo2_camera_combo.blockSignals(True)  # the choice stays; nothing to save
        self._fill_svo2_cameras(self.svo2_camera_combo.currentData() or "")
        self.svo2_camera_combo.blockSignals(False)

    def _save_settings(self):
        """Save UI state to settings."""
        mode_map = {0: "size", 1: "time", 2: "none"}
        lidar_mode_map = {0: "bag", 1: "laz", 2: "both"}
        camera_mode_map = {0: "bag", 1: "svo2", 2: "both"}
        
        self._settings_manager.update(
            output_path=self.path_edit.text(),
            session_name=self.session_name_edit.text(),
            split_mode=mode_map[self.split_combo.currentIndex()],
            split_size_gb=self.split_size_spin.value(),
            split_time_minutes=self.split_time_spin.value(),
            lidar_boom_mode=lidar_mode_map[self.lidar_boom_mode_combo.currentIndex()],
            lidar_cabin_mode=lidar_mode_map[self.lidar_cabin_mode_combo.currentIndex()],
            camera_mode=camera_mode_map[self.camera_mode_combo.currentIndex()],
            svo2_camera_serial=self.svo2_camera_combo.currentData() or "",
            **{f'{sensor}_enabled': on for sensor, on in self.sensor_switches().items()},
        )
    
    def get_settings(self) -> AppSettings:
        """Get current settings."""
        return self._settings_manager.settings
