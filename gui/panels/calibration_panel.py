from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
from PySide6.QtCore import Qt

from src.configuration.models import CANONICAL_JOINTS, RobotProfile
from src.domain.robot_model import RobotModel


class CalibrationPanel(QWidget):
    test_pulse_requested = Signal(int, int)
    disable_pwm_requested = Signal(int)
    save_calibration_requested = Signal(dict)
    confirm_calibrated_requested = Signal(dict)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        container = QWidget()
        root = QVBoxLayout(container)
        root.setSpacing(10)

        pulse_group = QGroupBox("Thử xung PWM trực tiếp cho Servo (Chỉ hoạt động khi đã Arm)")
        pulse_grid = QGridLayout(pulse_group)

        self._joint_combo = QComboBox()
        for name in CANONICAL_JOINTS:
            self._joint_combo.addItem(name, name)
        self._joint_combo.currentIndexChanged.connect(self._on_joint_selected)

        self._channel_spin = QSpinBox()
        self._channel_spin.setRange(0, 15)

        self._pulse_spin = QSpinBox()
        self._pulse_spin.setRange(500, 2500)
        self._pulse_spin.setValue(1500)
        self._pulse_spin.setSuffix(" us")

        self._pulse_slider = QSlider(Qt.Orientation.Horizontal)
        self._pulse_slider.setRange(500, 2500)
        self._pulse_slider.setValue(1500)
        self._pulse_slider.valueChanged.connect(self._pulse_spin.setValue)
        self._pulse_spin.valueChanged.connect(self._pulse_slider.setValue)

        self._test_pulse_btn = QPushButton("Gửi xung thử nghiệm")
        self._test_pulse_btn.setObjectName("warningButton")
        self._test_pulse_btn.clicked.connect(
            lambda: self.test_pulse_requested.emit(int(self._channel_spin.value()), int(self._pulse_spin.value()))
        )

        self._disable_pwm_btn = QPushButton("Tắt xung PWM kênh này")
        self._disable_pwm_btn.clicked.connect(
            lambda: self.disable_pwm_requested.emit(int(self._channel_spin.value()))
        )

        pulse_grid.addWidget(QLabel("Khớp hiệu chuẩn:"), 0, 0)
        pulse_grid.addWidget(self._joint_combo, 0, 1)
        pulse_grid.addWidget(QLabel("Kênh PCA9685:"), 0, 2)
        pulse_grid.addWidget(self._channel_spin, 0, 3)
        pulse_grid.addWidget(QLabel("Độ rộng xung (us):"), 1, 0)
        pulse_grid.addWidget(self._pulse_slider, 1, 1, 1, 2)
        pulse_grid.addWidget(self._pulse_spin, 1, 3)
        pulse_grid.addWidget(self._test_pulse_btn, 2, 0, 1, 2)
        pulse_grid.addWidget(self._disable_pwm_btn, 2, 2, 1, 2)
        root.addWidget(pulse_group)

        joint_group = QGroupBox("Thông số hiệu chuẩn khớp & servo đang chọn")
        j_grid = QGridLayout(joint_group)

        self._zero_offset_spin = QDoubleSpinBox()
        self._zero_offset_spin.setRange(-180.0, 180.0)
        self._zero_offset_spin.setDecimals(2)
        self._zero_offset_spin.setSuffix(" °")

        self._direction_combo = QComboBox()
        self._direction_combo.addItem("+1 (Thuận)", 1)
        self._direction_combo.addItem("-1 (Đảo chiều)", -1)

        self._min_angle_spin = QDoubleSpinBox()
        self._min_angle_spin.setRange(-360.0, 360.0)
        self._max_angle_spin = QDoubleSpinBox()
        self._max_angle_spin.setRange(-360.0, 360.0)
        self._home_angle_spin = QDoubleSpinBox()
        self._home_angle_spin.setRange(-360.0, 360.0)

        self._min_pulse_spin = QSpinBox()
        self._min_pulse_spin.setRange(500, 2500)
        self._max_pulse_spin = QSpinBox()
        self._max_pulse_spin.setRange(500, 2500)
        self._neutral_pulse_spin = QSpinBox()
        self._neutral_pulse_spin.setRange(500, 2500)

        j_grid.addWidget(QLabel("Độ lệch 0 (Zero offset):"), 0, 0)
        j_grid.addWidget(self._zero_offset_spin, 0, 1)
        j_grid.addWidget(QLabel("Chiều quay (Direction):"), 0, 2)
        j_grid.addWidget(self._direction_combo, 0, 3)

        j_grid.addWidget(QLabel("Góc khớp Min (°):"), 1, 0)
        j_grid.addWidget(self._min_angle_spin, 1, 1)
        j_grid.addWidget(QLabel("Góc khớp Max (°):"), 1, 2)
        j_grid.addWidget(self._max_angle_spin, 1, 3)

        j_grid.addWidget(QLabel("Góc Home (°):"), 2, 0)
        j_grid.addWidget(self._home_angle_spin, 2, 1)
        j_grid.addWidget(QLabel("Xung Neutral (us):"), 2, 2)
        j_grid.addWidget(self._neutral_pulse_spin, 2, 3)

        j_grid.addWidget(QLabel("Xung Min (us):"), 3, 0)
        j_grid.addWidget(self._min_pulse_spin, 3, 1)
        j_grid.addWidget(QLabel("Xung Max (us):"), 3, 2)
        j_grid.addWidget(self._max_pulse_spin, 3, 3)
        root.addWidget(joint_group)

        geom_group = QGroupBox("Hiệu chuẩn nhanh kích thước hình học thực tế (mm)")
        g_grid = QGridLayout(geom_group)
        self._base_h_spin = QDoubleSpinBox()
        self._link1_spin = QDoubleSpinBox()
        self._link2_spin = QDoubleSpinBox()
        self._rear_spin = QDoubleSpinBox()
        self._parallel_spin = QDoubleSpinBox()
        self._wrist_h_spin = QDoubleSpinBox()
        self._tcp_x_spin = QDoubleSpinBox()
        self._tcp_y_spin = QDoubleSpinBox()
        self._tcp_z_spin = QDoubleSpinBox()

        for spin in (
            self._base_h_spin,
            self._link1_spin,
            self._link2_spin,
            self._rear_spin,
            self._parallel_spin,
            self._wrist_h_spin,
        ):
            spin.setRange(0.0, 500.0)
            spin.setDecimals(2)
            spin.setSuffix(" mm")

        for spin in (self._tcp_x_spin, self._tcp_y_spin, self._tcp_z_spin):
            spin.setRange(-300.0, 300.0)
            spin.setDecimals(2)
            spin.setSuffix(" mm")

        g_grid.addWidget(QLabel("Độ cao đế (base_height):"), 0, 0)
        g_grid.addWidget(self._base_h_spin, 0, 1)
        g_grid.addWidget(QLabel("Thanh chính (link1):"), 0, 2)
        g_grid.addWidget(self._link1_spin, 0, 3)

        g_grid.addWidget(QLabel("Cẳng tay (link2):"), 1, 0)
        g_grid.addWidget(self._link2_spin, 1, 1)
        g_grid.addWidget(QLabel("Tay đòn sau (rear_lever):"), 1, 2)
        g_grid.addWidget(self._rear_spin, 1, 3)

        g_grid.addWidget(QLabel("Thanh song song (parallel):"), 2, 0)
        g_grid.addWidget(self._parallel_spin, 2, 1)
        g_grid.addWidget(QLabel("Lệch cổ tay ngang:"), 2, 2)
        g_grid.addWidget(self._wrist_h_spin, 2, 3)

        g_grid.addWidget(QLabel("TCP Offset X:"), 3, 0)
        g_grid.addWidget(self._tcp_x_spin, 3, 1)
        g_grid.addWidget(QLabel("TCP Offset Y:"), 3, 2)
        g_grid.addWidget(self._tcp_y_spin, 3, 3)
        g_grid.addWidget(QLabel("TCP Offset Z:"), 4, 0)
        g_grid.addWidget(self._tcp_z_spin, 4, 1)

        save_row = QHBoxLayout()
        self._save_calib_btn = QPushButton("Lưu thông số hiệu chuẩn vào Profile")
        self._save_calib_btn.setObjectName("primaryButton")
        self._save_calib_btn.clicked.connect(self._emit_save_calibration)
        save_row.addWidget(self._save_calib_btn)
        save_row.addStretch(1)
        g_grid.addLayout(save_row, 5, 0, 1, 4)
        root.addWidget(geom_group)

        check_group = QGroupBox("Danh sách kiểm tra xác nhận hoàn tất hiệu chuẩn (Mở khóa Cartesian phần cứng thật)")
        check_layout = QVBoxLayout(check_group)
        self._checks = {
            "geometry_verified": QCheckBox("Đã đo và xác nhận kích thước hình học thực tế (geometry_verified)"),
            "joint_limits_verified": QCheckBox("Đã kiểm tra giới hạn góc khớp an toàn không va chạm (joint_limits_verified)"),
            "servo_pulses_verified": QCheckBox("Đã thử xung PWM Min / Neutral / Max từng servo (servo_pulses_verified)"),
            "home_pose_verified": QCheckBox("Đã xác nhận tư thế Home an toàn (home_pose_verified)"),
        }
        for cb in self._checks.values():
            check_layout.addWidget(cb)

        self._confirm_calib_btn = QPushButton("Xác nhận hoàn tất hiệu chuẩn (Đánh dấu calibrated)")
        self._confirm_calib_btn.setObjectName("successButton")
        self._confirm_calib_btn.clicked.connect(self._emit_confirm_calibrated)
        check_layout.addWidget(self._confirm_calib_btn)
        root.addWidget(check_group)

        root.addStretch(1)
        scroll.setWidget(container)
        outer.addWidget(scroll)

        self._current_profile: RobotProfile | None = None

    def load_from_model(self, model: RobotModel) -> None:
        self._current_profile = model.profile
        geom = model.geometry
        self._base_h_spin.setValue(geom.base_height_mm)
        self._link1_spin.setValue(geom.link1_length_mm)
        self._link2_spin.setValue(geom.link2_length_mm)
        self._rear_spin.setValue(geom.rear_lever_length_mm)
        self._parallel_spin.setValue(geom.parallel_link_length_mm)
        self._wrist_h_spin.setValue(geom.wrist_horizontal_offset_mm)
        self._tcp_x_spin.setValue(geom.tcp_offset_mm[0])
        self._tcp_y_spin.setValue(geom.tcp_offset_mm[1])
        self._tcp_z_spin.setValue(geom.tcp_offset_mm[2])
        self._on_joint_selected()

    def _on_joint_selected(self) -> None:
        if self._current_profile is None:
            return
        joint_name = self._joint_combo.currentText()
        if joint_name not in self._current_profile.joints:
            return
        joint = self._current_profile.joints[joint_name]
        servo = self._current_profile.servos[joint_name]

        self._channel_spin.setValue(servo.channel)
        self._pulse_spin.setValue(servo.neutral_pulse_us)
        self._zero_offset_spin.setValue(servo.zero_offset_deg)
        idx = self._direction_combo.findData(servo.direction)
        self._direction_combo.setCurrentIndex(max(0, idx))
        self._min_angle_spin.setValue(joint.min_angle_deg)
        self._max_angle_spin.setValue(joint.max_angle_deg)
        self._home_angle_spin.setValue(joint.home_angle_deg)
        self._min_pulse_spin.setValue(servo.min_pulse_us)
        self._max_pulse_spin.setValue(servo.max_pulse_us)
        self._neutral_pulse_spin.setValue(servo.neutral_pulse_us)

    def _emit_save_calibration(self) -> None:
        payload = {
            "joint_name": self._joint_combo.currentText(),
            "channel": int(self._channel_spin.value()),
            "zero_offset_deg": float(self._zero_offset_spin.value()),
            "direction": int(self._direction_combo.currentData()),
            "min_angle_deg": float(self._min_angle_spin.value()),
            "max_angle_deg": float(self._max_angle_spin.value()),
            "home_angle_deg": float(self._home_angle_spin.value()),
            "min_pulse_us": int(self._min_pulse_spin.value()),
            "max_pulse_us": int(self._max_pulse_spin.value()),
            "neutral_pulse_us": int(self._neutral_pulse_spin.value()),
            "base_height_mm": float(self._base_h_spin.value()),
            "link1_length_mm": float(self._link1_spin.value()),
            "link2_length_mm": float(self._link2_spin.value()),
            "rear_lever_length_mm": float(self._rear_spin.value()),
            "parallel_link_length_mm": float(self._parallel_spin.value()),
            "wrist_horizontal_offset_mm": float(self._wrist_h_spin.value()),
            "tcp_offset_mm": [
                float(self._tcp_x_spin.value()),
                float(self._tcp_y_spin.value()),
                float(self._tcp_z_spin.value()),
            ],
        }
        self.save_calibration_requested.emit(payload)

    def _emit_confirm_calibrated(self) -> None:
        checks = {key: cb.isChecked() for key, cb in self._checks.items()}
        self.confirm_calibrated_requested.emit(checks)

    def set_hardware_controls_enabled(self, can_pulse: bool) -> None:
        self._test_pulse_btn.setEnabled(can_pulse)
