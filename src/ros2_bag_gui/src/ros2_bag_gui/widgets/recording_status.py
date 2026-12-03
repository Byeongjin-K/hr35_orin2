"""Recording status panel with live statistics."""
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QGroupBox,
    QTableWidget, QTableWidgetItem, QProgressBar, QHeaderView
)
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPalette
from typing import Dict, List, Optional, Union
from enum import Enum
import shutil

class RecordingState(Enum):
    READY = "Ready"
    RECORDING = "Recording"
    STOPPING = "Stopping..."  # closing the bag and the SVO2 files can take a minute
    STOPPED = "Stopped"
    ERROR = "ERROR - NOT RECORDING"

class DiskSpaceState(Enum):
    NORMAL = "normal"
    WARNING = "warning"
    CRITICAL = "critical"

class RecordingStatusPanel(QWidget):
    """Panel showing recording status and statistics."""
    
    disk_critical = Signal()  # free space fell below DISK_CRITICAL_GB (once per fall)
    disk_full = Signal()      # free space fell below DISK_STOP_GB while recording (once)

    DISK_LOW_GB = 20
    DISK_CRITICAL_GB = 5
    DISK_STOP_GB = 1

    # Per topic, what the bag holds: read from it after Stop. While recording the
    # GUI does not receive the recorded topics a second time to count them.
    HEADERS = ["Topic", "In bag"]
    COUNTED_AT_STOP_TIP = (
        "Read from the bag after Stop. While recording, the GUI does not receive the "
        "recorded topics a second time to count them (that cost about a CPU core)."
    )
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self._state = RecordingState.READY
        self._elapsed_seconds = 0
        self._target_path = "/"
        self._disk_critical_reported = False
        self._disk_full_reported = False
        self._setup_ui()
        self._setup_timer()
    
    def _setup_ui(self):
        layout = QVBoxLayout(self)
        
        state_group = QGroupBox("Recording Status")
        state_layout = QHBoxLayout(state_group)
        
        self.state_label = QLabel("Ready")
        self.state_label.setStyleSheet("font-size: 13px; font-weight: bold;")
        state_layout.addWidget(self.state_label)
        
        self.elapsed_label = QLabel("00:00:00")
        self.elapsed_label.setStyleSheet("font-size: 13px; font-family: monospace;")
        state_layout.addWidget(self.elapsed_label)
        state_layout.addStretch()
        
        layout.addWidget(state_group)

        # Stays on screen for the whole session: what is being recorded
        # differently from what was asked for.
        self.notice_label = QLabel("")
        self.notice_label.setWordWrap(True)
        self.notice_label.setStyleSheet(
            "color: #000; background-color: #f9e79f; padding: 4px; font-weight: bold;"
        )
        self.notice_label.setVisible(False)
        layout.addWidget(self.notice_label)
        
        storage_group = QGroupBox("Storage")
        storage_layout = QVBoxLayout(storage_group)
        
        sizes_layout = QHBoxLayout()
        self.rosbag_size = QLabel("Rosbag: 0 B")
        self.pointcloud_size = QLabel("PointCloud: 0 B")
        self.images_size = QLabel("SVO2: 0 B")
        sizes_layout.addWidget(self.rosbag_size)
        sizes_layout.addWidget(self.pointcloud_size)
        sizes_layout.addWidget(self.images_size)
        storage_layout.addLayout(sizes_layout)
        
        disk_layout = QHBoxLayout()
        self.disk_label = QLabel("Disk: -- GB free")
        self.disk_bar = QProgressBar()
        self.disk_bar.setMaximum(100)
        self.disk_bar.setMinimumWidth(100)
        disk_layout.addWidget(self.disk_label)
        disk_layout.addWidget(self.disk_bar)
        disk_layout.addStretch()
        storage_layout.addLayout(disk_layout)
        
        layout.addWidget(storage_group)
        
        stats_group = QGroupBox("Topic Statistics")
        stats_layout = QVBoxLayout(stats_group)
        
        self.stats_table = QTableWidget()
        self.stats_table.setColumnCount(2)
        self.stats_table.setHorizontalHeaderLabels(self.HEADERS)
        self.stats_table.setMinimumHeight(200)
        self.stats_table.verticalHeader().setDefaultSectionSize(22)
        self.stats_table.verticalHeader().setVisible(False)
        
        header = self.stats_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        header.resizeSection(1, 110)
        
        stats_layout.addWidget(self.stats_table)
        
        layout.addWidget(stats_group, 1)
    
    def _setup_timer(self):
        # Runs all the time: the free space is shown and warned about between
        # recordings too; the elapsed time counts only while recording.
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._on_timer_tick)
        self._timer.start(1000)
    
    def _on_timer_tick(self):
        if self._state == RecordingState.RECORDING:
            self._elapsed_seconds += 1
            self._update_elapsed_display()
        self._update_disk_space(self._target_path)
    
    def _update_elapsed_display(self):
        hours = self._elapsed_seconds // 3600
        minutes = (self._elapsed_seconds % 3600) // 60
        seconds = self._elapsed_seconds % 60
        self.elapsed_label.setText(f"{hours:02d}:{minutes:02d}:{seconds:02d}")
    
    @property
    def state(self) -> RecordingState:
        return self._state

    def set_state(self, state: RecordingState):
        self._state = state
        self.state_label.setText(state.value)
        
        if state == RecordingState.RECORDING:
            self.state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #e74c3c;"
            )
            # A new recording: its elapsed time starts at zero, and it gets its
            # own automatic stop even if the disk stayed below the warning level
            # since the last one.
            self._elapsed_seconds = 0
            self._update_elapsed_display()
            self._disk_full_reported = False
            self._timer.start(1000)
        elif state == RecordingState.STOPPING:
            self.state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #e67e22;"
            )
        elif state == RecordingState.STOPPED:
            self.state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #3498db;"
            )
        elif state == RecordingState.ERROR:
            self.state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: white;"
                " background-color: #c0392b; padding: 2px 6px;"
            )
        else:  # READY
            self.state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #27ae60;"
            )
            self._elapsed_seconds = 0
            self._update_elapsed_display()
            self._update_disk_space(self._target_path)
    
    def add_notice(self, text: str):
        current = self.notice_label.text()
        self.notice_label.setText(f"{current}\n⚠️ {text}" if current else f"⚠️ {text}")
        self.notice_label.setVisible(True)

    def clear_notices(self):
        self.notice_label.setText("")
        self.notice_label.setVisible(False)

    def show_recording_topics(self, topics: List[str]):
        """While recording: the topics going into the bag; their counts come at Stop."""
        self.stats_table.setRowCount(len(topics))
        for row, topic in enumerate(sorted(topics)):
            self.stats_table.setItem(row, 0, QTableWidgetItem(topic))
            pending = QTableWidgetItem("—")
            pending.setToolTip(self.COUNTED_AT_STOP_TIP)
            self.stats_table.setItem(row, 1, pending)

    def show_bag_counts(self, bag_counts: Optional[Dict[str, int]], topics: List[str]):
        """After Stop: per-topic counts read from the bag.

        bag_counts is None when the bag has no metadata (it was not closed properly).
        """
        rows = sorted(set(topics) | set(bag_counts or {}))
        self.stats_table.setRowCount(len(rows))
        for row, topic in enumerate(rows):
            in_bag = "unknown" if bag_counts is None else str(bag_counts.get(topic, 0))
            self.stats_table.setItem(row, 0, QTableWidgetItem(topic))
            self.stats_table.setItem(row, 1, QTableWidgetItem(in_bag))

    def update_storage_sizes(self, rosbag_bytes: int, pointcloud_bytes: int, images_bytes: int):
        self.rosbag_size.setText(f"Rosbag: {self._format_size(rosbag_bytes)}")
        self.pointcloud_size.setText(f"PointCloud: {self._format_size(pointcloud_bytes)}")
        self.images_size.setText(f"SVO2: {self._format_size(images_bytes)}")
    
    def _format_size(self, bytes_val: Union[int, float]) -> str:
        current_val = float(bytes_val)
        for unit in ['B', 'KB', 'MB', 'GB', 'TB']:
            if current_val < 1024:
                return f"{current_val:.1f} {unit}"
            current_val /= 1024
        return f"{current_val:.1f} PB"
    
    def _update_disk_space(self, path: str = "/"):
        try:
            usage = shutil.disk_usage(path)
            free_gb = usage.free / (1024**3)
            used_percent = int((usage.used / usage.total) * 100)
            
            self.disk_bar.setValue(used_percent)
            
            if free_gb < self.DISK_CRITICAL_GB:
                self.disk_label.setText(f"🛑 Disk critical! ({free_gb:.1f} GB)")
                self.disk_label.setStyleSheet("color: #e74c3c; font-weight: bold;")
                # This runs every second: report each state once, not once per tick.
                if (free_gb < self.DISK_STOP_GB and self._state == RecordingState.RECORDING
                        and not self._disk_full_reported):
                    self._disk_full_reported = True
                    self._disk_critical_reported = True
                    self.disk_full.emit()
                elif not self._disk_critical_reported:
                    self._disk_critical_reported = True
                    self.disk_critical.emit()
                return

            self._disk_critical_reported = False
            self._disk_full_reported = False
            if free_gb < self.DISK_LOW_GB:
                self.disk_label.setText(f"⚠️ Disk space low ({free_gb:.1f} GB)")
                self.disk_label.setStyleSheet("color: #f39c12; font-weight: bold;")
            else:
                self.disk_label.setText(f"Disk: {free_gb:.1f} GB free")
                self.disk_label.setStyleSheet("")
            
        except Exception:
            self.disk_label.setText("Disk: N/A")
    
    def set_target_path(self, path: str):
        self._target_path = path if path else "/"
        self._update_disk_space(self._target_path)
    
    def reset(self):
        self.set_state(RecordingState.READY)
        self.clear_notices()
        self.stats_table.setRowCount(0)
        self.update_storage_sizes(0, 0, 0)
