"""The question asked at Start when a recording is big or holds the same data twice."""
from PySide6.QtWidgets import QMessageBox, QWidget

from ros2_bag_gui.ros2.topic_notes import StartReport, describe_start


def confirm_start(parent: QWidget, report: StartReport) -> bool:
    """Show what the recording costs and what it holds twice; True to record anyway."""
    lines = describe_start(report)
    lines.append("")
    lines.append("이대로 녹화할까요?")
    reply = QMessageBox.question(
        parent, "용량·중복 확인", "\n".join(lines),
        QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        QMessageBox.StandardButton.Yes,
    )
    return reply == QMessageBox.StandardButton.Yes
