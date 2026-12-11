from typing import Any

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class SimulationPanel(QWidget):
    camera_view_requested = Signal(str)
    reset_camera_requested = Signal()
    toggle_axes_requested = Signal(bool)
    toggle_workspace_requested = Signal(bool)
    toggle_trajectory_requested = Signal(bool)
    toggle_meshes_requested = Signal(bool)
    recompute_workspace_requested = Signal(float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        root = QVBoxLayout(self)
        root.setSpacing(10)

        cam_group = QGroupBox("Góc nhìn Camera 3D")
        cam_layout = QHBoxLayout(cam_group)
        views = [
            ("Góc nghiêng 3D", "isometric"),
            ("Nhìn từ trên (Top)", "top"),
            ("Chính diện (Front)", "front"),
            ("Cạnh bên (Side)", "side"),
        ]
        for label, key in views:
            btn = QPushButton(label)
            btn.clicked.connect(lambda _chk=False, k=key: self.camera_view_requested.emit(k))
            cam_layout.addWidget(btn)
        reset_btn = QPushButton("Đặt lại Camera")
        reset_btn.setObjectName("primaryButton")
        reset_btn.clicked.connect(self.reset_camera_requested.emit)
        cam_layout.addWidget(reset_btn)
        root.addWidget(cam_group)

        layers_group = QGroupBox("Lớp hiển thị trong khung 3D")
        layers_layout = QVBoxLayout(layers_group)
        self._axes_cb = QCheckBox("Hiển thị hệ trục tọa độ gốc (Base) và TCP")
        self._axes_cb.setChecked(True)
        self._axes_cb.toggled.connect(self.toggle_axes_requested.emit)

        self._ws_cb = QCheckBox("Hiển thị vùng làm việc (Workspace)")
        self._ws_cb.setChecked(True)
        self._ws_cb.toggled.connect(self.toggle_workspace_requested.emit)

        self._traj_cb = QCheckBox("Hiển thị đường quỹ đạo xem trước (Trajectory Preview)")
        self._traj_cb.setChecked(True)
        self._traj_cb.toggled.connect(self.toggle_trajectory_requested.emit)

        self._mesh_cb = QCheckBox("Hiển thị mô hình STL CAD (nếu có)")
        self._mesh_cb.setChecked(True)
        self._mesh_cb.toggled.connect(self.toggle_meshes_requested.emit)

        for cb in (self._axes_cb, self._ws_cb, self._traj_cb, self._mesh_cb):
            layers_layout.addWidget(cb)

        ws_row = QHBoxLayout()
        ws_row.addWidget(QLabel("Bước lấy mẫu vùng làm việc (độ):"))
        self._ws_step_spin = QDoubleSpinBox()
        self._ws_step_spin.setRange(5.0, 45.0)
        self._ws_step_spin.setValue(20.0)
        self._ws_step_spin.setSuffix(" °")
        ws_row.addWidget(self._ws_step_spin)
        self._recompute_ws_btn = QPushButton("Tính lại vùng làm việc")
        self._recompute_ws_btn.clicked.connect(
            lambda: self.recompute_workspace_requested.emit(float(self._ws_step_spin.value()))
        )
        ws_row.addWidget(self._recompute_ws_btn)
        ws_row.addStretch(1)
        layers_layout.addLayout(ws_row)
        root.addWidget(layers_group)

        mesh_group = QGroupBox("Trạng thái mô hình 3D & Tệp STL")
        mesh_layout = QVBoxLayout(mesh_group)
        self._mesh_status_label = QLabel("Chưa kiểm tra tệp STL.")
        self._mesh_status_label.setWordWrap(True)
        mesh_layout.addWidget(self._mesh_status_label)
        root.addWidget(mesh_group)

        root.addStretch(1)

    def set_workspace_checked(self, checked: bool) -> None:
        self._ws_cb.blockSignals(True)
        self._ws_cb.setChecked(bool(checked))
        self._ws_cb.blockSignals(False)

    def update_mesh_status(self, status: dict[str, Any]) -> None:
        backend = status.get("backend", "matplotlib")
        meshes_dir = status.get("meshes_dir", "assets/meshes")
        available = status.get("available", [])
        missing = status.get("missing", [])
        avail_txt = ", ".join(available) if available else "Không có"
        miss_txt = ", ".join(missing) if missing else "Không có"
        self._mesh_status_label.setText(
            f"<b>Backend 3D đang chạy:</b> {backend}<br>"
            f"<b>Thư mục STL:</b> {meshes_dir}<br>"
            f"<b>Tệp STL đã nạp:</b> {avail_txt}<br>"
            f"<b>Tệp STL chưa bổ sung (đang vẽ bằng khung động học chính xác):</b> {miss_txt}"
        )
