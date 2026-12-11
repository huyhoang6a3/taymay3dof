from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from src.control.cartesian_controller import CartesianPreviewResult
from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState


class CartesianControlPanel(QWidget):
    preview_requested = Signal(float, float, float, float)
    move_requested = Signal(float, float, float, float)
    jog_requested = Signal(str, float, float)
    open_frame_dialog_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        root = QVBoxLayout(self)
        root.setSpacing(10)

        target_group = QGroupBox("Tọa độ mục tiêu đầu công tác TCP (mm)")
        target_grid = QGridLayout(target_group)

        self._x_spin = QDoubleSpinBox()
        self._y_spin = QDoubleSpinBox()
        self._z_spin = QDoubleSpinBox()
        for spin in (self._x_spin, self._y_spin, self._z_spin):
            spin.setRange(-600.0, 600.0)
            spin.setDecimals(2)
            spin.setSingleStep(5.0)
            spin.setSuffix(" mm")

        self._speed_scale_spin = QDoubleSpinBox()
        self._speed_scale_spin.setRange(0.1, 1.0)
        self._speed_scale_spin.setSingleStep(0.1)
        self._speed_scale_spin.setValue(1.0)
        self._speed_scale_spin.setDecimals(2)

        target_grid.addWidget(QLabel("Tọa độ X (mm):"), 0, 0)
        target_grid.addWidget(self._x_spin, 0, 1)
        target_grid.addWidget(QLabel("Tọa độ Y (mm):"), 0, 2)
        target_grid.addWidget(self._y_spin, 0, 3)
        target_grid.addWidget(QLabel("Tọa độ Z (mm):"), 1, 0)
        target_grid.addWidget(self._z_spin, 1, 1)
        target_grid.addWidget(QLabel("Hệ số tốc độ (0.1 - 1.0):"), 1, 2)
        target_grid.addWidget(self._speed_scale_spin, 1, 3)

        action_row = QHBoxLayout()
        self._use_current_btn = QPushButton("Lấy tọa độ ước tính hiện tại")
        self._use_current_btn.clicked.connect(self._fill_from_current)
        self._frame_btn = QPushButton("Xem hệ trục tọa độ")
        self._frame_btn.clicked.connect(self.open_frame_dialog_requested.emit)
        self._preview_btn = QPushButton("Xem trước (Preview)")
        self._preview_btn.setObjectName("primaryButton")
        self._preview_btn.clicked.connect(self._emit_preview)
        self._move_btn = QPushButton("Di chuyển (MOVE)")
        self._move_btn.setObjectName("successButton")
        self._move_btn.clicked.connect(self._emit_move)

        action_row.addWidget(self._use_current_btn)
        action_row.addWidget(self._frame_btn)
        action_row.addStretch(1)
        action_row.addWidget(self._preview_btn)
        action_row.addWidget(self._move_btn)
        target_grid.addLayout(action_row, 2, 0, 1, 4)

        root.addWidget(target_group)

        jog_group = QGroupBox("Dịch chuyển từng bước Descartes (Cartesian Jog)")
        jog_layout = QVBoxLayout(jog_group)

        step_row = QHBoxLayout()
        step_row.addWidget(QLabel("Bước dịch chuyển (mm):"))
        self._jog_step_combo = QComboBox()
        step_row.addWidget(self._jog_step_combo)
        step_row.addStretch(1)
        jog_layout.addLayout(step_row)

        btn_grid = QGridLayout()
        jog_specs = [
            ("X -", "x", -1.0, 0, 0),
            ("X +", "x", 1.0, 0, 1),
            ("Y -", "y", -1.0, 0, 2),
            ("Y +", "y", 1.0, 0, 3),
            ("Z -", "z", -1.0, 0, 4),
            ("Z +", "z", 1.0, 0, 5),
        ]
        for text, axis, sign, r, c in jog_specs:
            btn = QPushButton(text)
            btn.clicked.connect(lambda _chk=False, a=axis, s=sign: self._emit_jog(a, s))
            btn_grid.addWidget(btn, r, c)
        jog_layout.addLayout(btn_grid)
        root.addWidget(jog_group)

        preview_group = QGroupBox("Kết quả giải động học ngược (IK) & Kiểm tra quỹ đạo")
        preview_layout = QVBoxLayout(preview_group)
        self._status_label = QLabel("Nhấn 'Xem trước (Preview)' để kiểm tra tầm với, nghiệm IK và quỹ đạo.")
        self._status_label.setWordWrap(True)
        self._status_label.setStyleSheet("font-weight: bold;")
        self._solution_label = QLabel("Nghiệm khớp: --")
        self._solution_label.setWordWrap(True)
        self._lock_label = QLabel("")
        self._lock_label.setWordWrap(True)
        self._lock_label.setStyleSheet("color: #FDE68A;")

        preview_layout.addWidget(self._status_label)
        preview_layout.addWidget(self._solution_label)
        preview_layout.addWidget(self._lock_label)
        root.addWidget(preview_group)

        root.addStretch(1)
        self._current_xyz = (0.0, 0.0, 0.0)
        self._has_initialized_xyz = False

    def _emit_preview(self) -> None:
        self.preview_requested.emit(
            float(self._x_spin.value()),
            float(self._y_spin.value()),
            float(self._z_spin.value()),
            float(self._speed_scale_spin.value()),
        )

    def _emit_move(self) -> None:
        self.move_requested.emit(
            float(self._x_spin.value()),
            float(self._y_spin.value()),
            float(self._z_spin.value()),
            float(self._speed_scale_spin.value()),
        )

    def _emit_jog(self, axis: str, sign: float) -> None:
        data = self._jog_step_combo.currentData()
        step = float(data) if data is not None else 5.0
        self.jog_requested.emit(axis, sign * step, float(self._speed_scale_spin.value()))

    def _fill_from_current(self) -> None:
        x, y, z = self._current_xyz
        self._x_spin.setValue(x)
        self._y_spin.setValue(y)
        self._z_spin.setValue(z)

    def show_preview_result(self, result: CartesianPreviewResult) -> None:
        if result.valid and result.ik_solution is not None:
            angles = result.ik_solution.joint_angles_deg
            final_xyz = result.estimated_final_xyz_mm or result.target_xyz_mm
            wp_count = len(result.trajectory.waypoints) if result.trajectory is not None else 0
            dur = result.trajectory.duration_s if result.trajectory is not None else 0.0
            err = result.position_error_mm if result.position_error_mm is not None else 0.0
            self._status_label.setText("Hợp lệ: Điểm đích nằm trong tầm với và quỹ đạo an toàn.")
            self._status_label.setStyleSheet("font-weight: bold; color: #86EFAC;")
            self._solution_label.setText(
                f"• Góc IK: Base={angles['base']:.2f}°, Shoulder={angles['shoulder']:.2f}°, Elbow={angles['elbow']:.2f}°\n"
                f"• TCP ước tính cuối quỹ đạo: ({final_xyz[0]:.2f}, {final_xyz[1]:.2f}, {final_xyz[2]:.2f}) mm (sai số {err:.3f} mm)\n"
                f"• Quỹ đạo: {wp_count} điểm mẫu, thời gian ước tính {dur:.2f} s ({result.reason})"
            )
        else:
            self._status_label.setText(f"Không thể thực hiện: {result.reason}")
            self._status_label.setStyleSheet("font-weight: bold; color: #FCA5A5;")
            self._solution_label.setText("Nghiệm khớp: Không khả dụng.")

    def sync_from_model(self, model: RobotModel) -> None:
        self._jog_step_combo.clear()
        for step in model.profile.motion.cartesian_jog_steps_mm:
            self._jog_step_combo.addItem(f"{step:.1f} mm", float(step))

    def sync_from_state(
        self,
        state: RobotState,
        model: RobotModel,
        is_connected: bool,
        is_mock: bool,
    ) -> None:
        if state.estimated_cartesian is not None:
            self._current_xyz = state.estimated_cartesian
            if not self._has_initialized_xyz:
                self._fill_from_current()
                self._has_initialized_xyz = True

        real_hw_locked = is_connected and (not is_mock) and (not model.cartesian_hardware_allowed)
        if real_hw_locked:
            self._lock_label.setText(
                f"Khóa an toàn phần cứng thật: Profile '{model.profile_name}' đang ở trạng thái "
                f"'{model.calibration_status}'. Phải hoàn tất hiệu chuẩn ('calibrated') trước khi chạy Cartesian thật."
            )
        elif not is_connected:
            self._lock_label.setText(
                "Chế độ mô phỏng ngoại tuyến: Nút 'Di chuyển (MOVE)' sẽ cập nhật mô phỏng 3D mà không gửi phần cứng."
            )
        else:
            self._lock_label.setText("")
