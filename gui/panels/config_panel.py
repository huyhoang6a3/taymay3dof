from copy import deepcopy
from pathlib import Path

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from src.configuration.models import CANONICAL_JOINTS, RobotProfile


class ConfigPanel(QWidget):
    load_profile_requested = Signal(str)
    save_profile_requested = Signal(object)
    save_as_requested = Signal(str, object)
    duplicate_requested = Signal(str, str)
    delete_requested = Signal(str)
    import_requested = Signal(str)
    export_requested = Signal(str, str)
    restore_default_requested = Signal()
    restore_backup_requested = Signal()
    validate_requested = Signal(object)
    apply_requested = Signal(object)
    open_frame_dialog_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._loaded_profile: RobotProfile | None = None
        self._is_moving = False

        outer = QVBoxLayout(self)
        outer.setSpacing(8)

        top_bar = QHBoxLayout()
        top_bar.addWidget(QLabel("Chọn Profile:"))
        self._profile_combo = QComboBox()
        self._profile_combo.setMinimumWidth(210)
        top_bar.addWidget(self._profile_combo)

        self._load_btn = QPushButton("Tải profile")
        self._load_btn.clicked.connect(lambda: self.load_profile_requested.emit(self._profile_combo.currentText()))
        self._frame_btn = QPushButton("Hệ trục tọa độ")
        self._frame_btn.clicked.connect(self.open_frame_dialog_requested.emit)
        top_bar.addWidget(self._load_btn)
        top_bar.addWidget(self._frame_btn)
        top_bar.addStretch(1)
        outer.addLayout(top_bar)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        container = QWidget()
        form_layout = QVBoxLayout(container)
        form_layout.setSpacing(10)

        geom_group = QGroupBox("1. Hình học cơ cấu IRB460 (Geometry - mm)")
        geom_grid = QGridLayout(geom_group)
        self._geom_spins: dict[str, QDoubleSpinBox] = {}
        geom_fields = [
            ("base_height_mm", "Độ cao đế (base_height_mm)", 0.0, 500.0),
            ("base_radial_offset_mm", "Độ lệch hướng tâm đế", -200.0, 200.0),
            ("link1_length_mm", "Thanh dẫn động chính (link1)", 10.0, 500.0),
            ("link2_length_mm", "Cẳng tay (link2)", 10.0, 500.0),
            ("rear_lever_length_mm", "Tay đòn sau (rear_lever)", 5.0, 300.0),
            ("parallel_link_length_mm", "Thanh song song (parallel)", 10.0, 500.0),
            ("wrist_horizontal_offset_mm", "Lệch cổ tay ngang", -200.0, 200.0),
            ("wrist_vertical_offset_mm", "Lệch cổ tay đứng", -200.0, 200.0),
        ]
        for idx, (key, title, lo, hi) in enumerate(geom_fields):
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setDecimals(2)
            spin.setSuffix(" mm")
            self._geom_spins[key] = spin
            r = idx // 2
            c = (idx % 2) * 2
            geom_grid.addWidget(QLabel(title + ":"), r, c)
            geom_grid.addWidget(spin, r, c + 1)

        self._tcp_spins = [QDoubleSpinBox(), QDoubleSpinBox(), QDoubleSpinBox()]
        for i, axis in enumerate(("TCP X (mm):", "TCP Y (mm):", "TCP Z (mm):")):
            self._tcp_spins[i].setRange(-300.0, 300.0)
            self._tcp_spins[i].setDecimals(2)
            self._tcp_spins[i].setSuffix(" mm")
            geom_grid.addWidget(QLabel(axis), 4 + i // 2, (i % 2) * 2)
            geom_grid.addWidget(self._tcp_spins[i], 4 + i // 2, (i % 2) * 2 + 1)
        form_layout.addWidget(geom_group)

        joints_group = QGroupBox("2. Giới hạn khớp & Ràng buộc tương đối")
        joints_grid = QGridLayout(joints_group)
        headers = ["Khớp", "Min (°)", "Max (°)", "Home (°)", "Offset (°)", "Chiều", "Tốc độ max", "Gia tốc max", "Bật"]
        for col, h in enumerate(headers):
            lbl = QLabel(h)
            lbl.setStyleSheet("font-weight: bold; color: #93C5FD;")
            joints_grid.addWidget(lbl, 0, col)

        self._joint_widgets: dict[str, dict[str, object]] = {}
        for row_idx, jname in enumerate(CANONICAL_JOINTS, start=1):
            min_s = QDoubleSpinBox()
            max_s = QDoubleSpinBox()
            home_s = QDoubleSpinBox()
            off_s = QDoubleSpinBox()
            spd_s = QDoubleSpinBox()
            acc_s = QDoubleSpinBox()
            for sp in (min_s, max_s, home_s, off_s):
                sp.setRange(-360.0, 360.0)
                sp.setDecimals(1)
            spd_s.setRange(1.0, 500.0)
            acc_s.setRange(1.0, 1000.0)
            dir_c = QComboBox()
            dir_c.addItem("+1", 1)
            dir_c.addItem("-1", -1)
            ena_cb = QCheckBox()

            self._joint_widgets[jname] = {
                "min": min_s,
                "max": max_s,
                "home": home_s,
                "offset": off_s,
                "dir": dir_c,
                "speed": spd_s,
                "accel": acc_s,
                "enabled": ena_cb,
            }
            joints_grid.addWidget(QLabel(jname), row_idx, 0)
            joints_grid.addWidget(min_s, row_idx, 1)
            joints_grid.addWidget(max_s, row_idx, 2)
            joints_grid.addWidget(home_s, row_idx, 3)
            joints_grid.addWidget(off_s, row_idx, 4)
            joints_grid.addWidget(dir_c, row_idx, 5)
            joints_grid.addWidget(spd_s, row_idx, 6)
            joints_grid.addWidget(acc_s, row_idx, 7)
            joints_grid.addWidget(ena_cb, row_idx, 8)

        self._rel_min_spin = QDoubleSpinBox()
        self._rel_min_spin.setRange(-180.0, 180.0)
        self._rel_max_spin = QDoubleSpinBox()
        self._rel_max_spin.setRange(-180.0, 180.0)
        joints_grid.addWidget(QLabel("Elbow - Shoulder Min (°):"), 5, 0, 1, 2)
        joints_grid.addWidget(self._rel_min_spin, 5, 2)
        joints_grid.addWidget(QLabel("Elbow - Shoulder Max (°):"), 5, 3, 1, 2)
        joints_grid.addWidget(self._rel_max_spin, 5, 5)
        form_layout.addWidget(joints_group)

        servo_group = QGroupBox("3. Ánh xạ Servo & PCA9685")
        servo_grid = QGridLayout(servo_group)
        s_headers = ["Khớp", "Kênh", "Địa chỉ I2C", "Tần số Hz", "Pulse Min", "Pulse Max", "Neutral", "Angle Min", "Angle Max", "Chiều", "Offset"]
        for col, h in enumerate(s_headers):
            lbl = QLabel(h)
            lbl.setStyleSheet("font-weight: bold; color: #93C5FD;")
            servo_grid.addWidget(lbl, 0, col)

        self._servo_widgets: dict[str, dict[str, object]] = {}
        for row_idx, jname in enumerate(CANONICAL_JOINTS, start=1):
            ch_s = QSpinBox()
            ch_s.setRange(0, 15)
            addr_e = QLineEdit()
            addr_e.setFixedWidth(64)
            freq_s = QSpinBox()
            freq_s.setRange(40, 400)
            pmin_s = QSpinBox()
            pmin_s.setRange(500, 2500)
            pmax_s = QSpinBox()
            pmax_s.setRange(500, 2500)
            pneu_s = QSpinBox()
            pneu_s.setRange(500, 2500)
            amin_s = QDoubleSpinBox()
            amin_s.setRange(-360.0, 360.0)
            amax_s = QDoubleSpinBox()
            amax_s.setRange(-360.0, 360.0)
            sdir_c = QComboBox()
            sdir_c.addItem("+1", 1)
            sdir_c.addItem("-1", -1)
            soff_s = QDoubleSpinBox()
            soff_s.setRange(-360.0, 360.0)

            self._servo_widgets[jname] = {
                "channel": ch_s,
                "addr": addr_e,
                "freq": freq_s,
                "pmin": pmin_s,
                "pmax": pmax_s,
                "pneu": pneu_s,
                "amin": amin_s,
                "amax": amax_s,
                "dir": sdir_c,
                "offset": soff_s,
            }
            servo_grid.addWidget(QLabel(jname), row_idx, 0)
            servo_grid.addWidget(ch_s, row_idx, 1)
            servo_grid.addWidget(addr_e, row_idx, 2)
            servo_grid.addWidget(freq_s, row_idx, 3)
            servo_grid.addWidget(pmin_s, row_idx, 4)
            servo_grid.addWidget(pmax_s, row_idx, 5)
            servo_grid.addWidget(pneu_s, row_idx, 6)
            servo_grid.addWidget(amin_s, row_idx, 7)
            servo_grid.addWidget(amax_s, row_idx, 8)
            servo_grid.addWidget(sdir_c, row_idx, 9)
            servo_grid.addWidget(soff_s, row_idx, 10)
        form_layout.addWidget(servo_group)

        grip_motion_group = QGroupBox("4. Đầu kẹp (Gripper), Chuyển động (Motion) & Truyền thông (Serial)")
        gm_grid = QGridLayout(grip_motion_group)

        self._grip_open_spin = QDoubleSpinBox()
        self._grip_close_spin = QDoubleSpinBox()
        self._grip_min_spin = QDoubleSpinBox()
        self._grip_max_spin = QDoubleSpinBox()
        self._grip_speed_spin = QDoubleSpinBox()
        for sp in (self._grip_open_spin, self._grip_close_spin, self._grip_min_spin, self._grip_max_spin):
            sp.setRange(-180.0, 180.0)
        self._grip_speed_spin.setRange(1.0, 300.0)
        self._grip_type_edit = QLineEdit()

        self._motion_speed_spin = QDoubleSpinBox()
        self._motion_speed_spin.setRange(1.0, 300.0)
        self._motion_mode_combo = QComboBox()
        self._motion_mode_combo.addItems(["linear", "trapezoidal"])
        self._motion_rate_spin = QDoubleSpinBox()
        self._motion_rate_spin.setRange(5.0, 200.0)
        self._cart_steps_edit = QLineEdit()
        self._joint_steps_edit = QLineEdit()

        self._comm_port_edit = QLineEdit()
        self._comm_baud_spin = QSpinBox()
        self._comm_baud_spin.setRange(9600, 2000000)
        self._comm_timeout_spin = QDoubleSpinBox()
        self._comm_timeout_spin.setRange(0.1, 30.0)
        self._comm_cmd_timeout_spin = QDoubleSpinBox()
        self._comm_cmd_timeout_spin.setRange(0.1, 30.0)

        gm_grid.addWidget(QLabel("Góc mở kẹp (°):"), 0, 0)
        gm_grid.addWidget(self._grip_open_spin, 0, 1)
        gm_grid.addWidget(QLabel("Góc đóng kẹp (°):"), 0, 2)
        gm_grid.addWidget(self._grip_close_spin, 0, 3)

        gm_grid.addWidget(QLabel("Giới hạn kẹp Min/Max (°):"), 1, 0)
        grip_mm_row = QHBoxLayout()
        grip_mm_row.addWidget(self._grip_min_spin)
        grip_mm_row.addWidget(self._grip_max_spin)
        gm_grid.addLayout(grip_mm_row, 1, 1)
        gm_grid.addWidget(QLabel("Tốc độ kẹp (°/s) / Loại:"), 1, 2)
        grip_st_row = QHBoxLayout()
        grip_st_row.addWidget(self._grip_speed_spin)
        grip_st_row.addWidget(self._grip_type_edit)
        gm_grid.addLayout(grip_st_row, 1, 3)

        gm_grid.addWidget(QLabel("Tốc độ mặc định (°/s):"), 2, 0)
        gm_grid.addWidget(self._motion_speed_spin, 2, 1)
        gm_grid.addWidget(QLabel("Chế độ nội suy:"), 2, 2)
        gm_grid.addWidget(self._motion_mode_combo, 2, 3)

        gm_grid.addWidget(QLabel("Tần số cập nhật (Hz):"), 3, 0)
        gm_grid.addWidget(self._motion_rate_spin, 3, 1)
        gm_grid.addWidget(QLabel("Bước Jog Cartesian (mm):"), 3, 2)
        gm_grid.addWidget(self._cart_steps_edit, 3, 3)

        gm_grid.addWidget(QLabel("Bước Jog Khớp (deg):"), 4, 0)
        gm_grid.addWidget(self._joint_steps_edit, 4, 1)
        gm_grid.addWidget(QLabel("Cổng Serial mặc định:"), 4, 2)
        gm_grid.addWidget(self._comm_port_edit, 4, 3)

        gm_grid.addWidget(QLabel("Baudrate mặc định:"), 5, 0)
        gm_grid.addWidget(self._comm_baud_spin, 5, 1)
        gm_grid.addWidget(QLabel("Timeout / Cmd Timeout (s):"), 5, 2)
        to_row = QHBoxLayout()
        to_row.addWidget(self._comm_timeout_spin)
        to_row.addWidget(self._comm_cmd_timeout_spin)
        gm_grid.addLayout(to_row, 5, 3)

        form_layout.addWidget(grip_motion_group)
        form_layout.addStretch(1)

        scroll.setWidget(container)
        outer.addWidget(scroll, 1)

        self._validation_label = QLabel("")
        self._validation_label.setWordWrap(True)
        outer.addWidget(self._validation_label)

        btn_grid = QGridLayout()
        self._save_btn = QPushButton("Lưu")
        self._save_as_btn = QPushButton("Lưu thành")
        self._dup_btn = QPushButton("Nhân bản")
        self._del_btn = QPushButton("Xóa")
        self._import_btn = QPushButton("Nhập JSON")
        self._export_btn = QPushButton("Xuất JSON")
        self._restore_default_btn = QPushButton("Khôi phục mặc định")
        self._restore_backup_btn = QPushButton("Khôi phục bản trước")
        self._validate_btn = QPushButton("Kiểm tra (Validate)")
        self._validate_btn.setObjectName("primaryButton")
        self._apply_btn = QPushButton("Áp dụng (Apply)")
        self._apply_btn.setObjectName("successButton")

        self._save_btn.clicked.connect(self._on_save)
        self._save_as_btn.clicked.connect(self._on_save_as)
        self._dup_btn.clicked.connect(self._on_duplicate)
        self._del_btn.clicked.connect(self._on_delete)
        self._import_btn.clicked.connect(self._on_import)
        self._export_btn.clicked.connect(self._on_export)
        self._restore_default_btn.clicked.connect(self.restore_default_requested.emit)
        self._restore_backup_btn.clicked.connect(self.restore_backup_requested.emit)
        self._validate_btn.clicked.connect(self._on_validate)
        self._apply_btn.clicked.connect(self._on_apply)

        buttons = [
            self._save_btn,
            self._save_as_btn,
            self._dup_btn,
            self._del_btn,
            self._import_btn,
            self._export_btn,
            self._restore_default_btn,
            self._restore_backup_btn,
            self._validate_btn,
            self._apply_btn,
        ]
        for idx, btn in enumerate(buttons):
            btn_grid.addWidget(btn, idx // 5, idx % 5)
        outer.addLayout(btn_grid)

    def load_profile(self, profile: RobotProfile, available_profiles: list[str], active_name: str) -> None:
        self._loaded_profile = deepcopy(profile)
        self._profile_combo.clear()
        self._profile_combo.addItems(available_profiles)
        if active_name in available_profiles:
            self._profile_combo.setCurrentText(active_name)

        g = profile.geometry
        for key, spin in self._geom_spins.items():
            spin.setValue(float(getattr(g, key)))
        for idx in range(3):
            self._tcp_spins[idx].setValue(float(g.tcp_offset_mm[idx]))

        for jname in CANONICAL_JOINTS:
            j = profile.joints[jname]
            jw = self._joint_widgets[jname]
            jw["min"].setValue(j.min_angle_deg)
            jw["max"].setValue(j.max_angle_deg)
            jw["home"].setValue(j.home_angle_deg)
            jw["offset"].setValue(j.zero_offset_deg)
            jw["dir"].setCurrentIndex(max(0, jw["dir"].findData(j.direction)))
            jw["speed"].setValue(j.max_speed_deg_s)
            jw["accel"].setValue(j.max_accel_deg_s2)
            jw["enabled"].setChecked(j.enabled)

            s = profile.servos[jname]
            sw = self._servo_widgets[jname]
            sw["channel"].setValue(s.channel)
            sw["addr"].setText(s.pca9685_address)
            sw["freq"].setValue(s.pwm_frequency_hz)
            sw["pmin"].setValue(s.min_pulse_us)
            sw["pmax"].setValue(s.max_pulse_us)
            sw["pneu"].setValue(s.neutral_pulse_us)
            sw["amin"].setValue(s.min_angle_deg)
            sw["amax"].setValue(s.max_angle_deg)
            sw["dir"].setCurrentIndex(max(0, sw["dir"].findData(s.direction)))
            sw["offset"].setValue(s.zero_offset_deg)

        self._rel_min_spin.setValue(profile.relative_constraints.elbow_minus_shoulder_min_deg)
        self._rel_max_spin.setValue(profile.relative_constraints.elbow_minus_shoulder_max_deg)

        self._grip_open_spin.setValue(profile.gripper.open_angle_deg)
        self._grip_close_spin.setValue(profile.gripper.close_angle_deg)
        self._grip_min_spin.setValue(profile.gripper.min_angle_deg)
        self._grip_max_spin.setValue(profile.gripper.max_angle_deg)
        self._grip_speed_spin.setValue(profile.gripper.speed_deg_s)
        self._grip_type_edit.setText(profile.gripper.tool_type)

        self._motion_speed_spin.setValue(profile.motion.default_speed_deg_s)
        m_idx = self._motion_mode_combo.findText(profile.motion.interpolation_mode)
        self._motion_mode_combo.setCurrentIndex(max(0, m_idx))
        self._motion_rate_spin.setValue(profile.motion.update_rate_hz)
        self._cart_steps_edit.setText(", ".join(str(x) for x in profile.motion.cartesian_jog_steps_mm))
        self._joint_steps_edit.setText(", ".join(str(x) for x in profile.motion.joint_jog_steps_deg))

        self._comm_port_edit.setText(profile.communication.port)
        self._comm_baud_spin.setValue(profile.communication.baudrate)
        self._comm_timeout_spin.setValue(profile.communication.timeout_s)
        self._comm_cmd_timeout_spin.setValue(profile.communication.command_timeout_s)

    def build_candidate_profile(self) -> RobotProfile:
        if self._loaded_profile is None:
            raise ValueError("Chưa tải profile cấu hình")
        candidate = deepcopy(self._loaded_profile)

        for key, spin in self._geom_spins.items():
            setattr(candidate.geometry, key, float(spin.value()))
        candidate.geometry.tcp_offset_mm = [float(sp.value()) for sp in self._tcp_spins]

        for jname in CANONICAL_JOINTS:
            jw = self._joint_widgets[jname]
            j = candidate.joints[jname]
            j.min_angle_deg = float(jw["min"].value())
            j.max_angle_deg = float(jw["max"].value())
            j.home_angle_deg = float(jw["home"].value())
            j.zero_offset_deg = float(jw["offset"].value())
            j.direction = int(jw["dir"].currentData())
            j.max_speed_deg_s = float(jw["speed"].value())
            j.max_accel_deg_s2 = float(jw["accel"].value())
            j.enabled = bool(jw["enabled"].isChecked())

            sw = self._servo_widgets[jname]
            s = candidate.servos[jname]
            s.channel = int(sw["channel"].value())
            s.pca9685_address = sw["addr"].text().strip()
            s.pwm_frequency_hz = int(sw["freq"].value())
            s.min_pulse_us = int(sw["pmin"].value())
            s.max_pulse_us = int(sw["pmax"].value())
            s.neutral_pulse_us = int(sw["pneu"].value())
            s.min_angle_deg = float(sw["amin"].value())
            s.max_angle_deg = float(sw["amax"].value())
            s.direction = int(sw["dir"].currentData())
            s.zero_offset_deg = float(sw["offset"].value())

        candidate.relative_constraints.elbow_minus_shoulder_min_deg = float(self._rel_min_spin.value())
        candidate.relative_constraints.elbow_minus_shoulder_max_deg = float(self._rel_max_spin.value())

        candidate.gripper.open_angle_deg = float(self._grip_open_spin.value())
        candidate.gripper.close_angle_deg = float(self._grip_close_spin.value())
        candidate.gripper.min_angle_deg = float(self._grip_min_spin.value())
        candidate.gripper.max_angle_deg = float(self._grip_max_spin.value())
        candidate.gripper.speed_deg_s = float(self._grip_speed_spin.value())
        candidate.gripper.tool_type = self._grip_type_edit.text().strip()

        candidate.motion.default_speed_deg_s = float(self._motion_speed_spin.value())
        candidate.motion.interpolation_mode = self._motion_mode_combo.currentText()
        candidate.motion.update_rate_hz = float(self._motion_rate_spin.value())
        candidate.motion.cartesian_jog_steps_mm = [
            float(part.strip()) for part in self._cart_steps_edit.text().split(",") if part.strip()
        ]
        candidate.motion.joint_jog_steps_deg = [
            float(part.strip()) for part in self._joint_steps_edit.text().split(",") if part.strip()
        ]

        candidate.communication.port = self._comm_port_edit.text().strip()
        candidate.communication.baudrate = int(self._comm_baud_spin.value())
        candidate.communication.timeout_s = float(self._comm_timeout_spin.value())
        candidate.communication.command_timeout_s = float(self._comm_cmd_timeout_spin.value())
        return candidate

    def set_moving_state(self, is_moving: bool) -> None:
        self._is_moving = bool(is_moving)

    def show_validation_message(self, ok: bool, message: str) -> None:
        self._validation_label.setText(message)
        if ok:
            self._validation_label.setStyleSheet("color: #86EFAC; font-weight: bold;")
        else:
            self._validation_label.setStyleSheet("color: #FCA5A5; font-weight: bold;")

    def _safe_build(self) -> RobotProfile | None:
        try:
            return self.build_candidate_profile()
        except Exception as exc:
            self.show_validation_message(False, f"Dữ liệu nhập không hợp lệ: {exc}")
            return None

    def _on_save(self) -> None:
        candidate = self._safe_build()
        if candidate is not None:
            self.save_profile_requested.emit(candidate)

    def _on_save_as(self) -> None:
        candidate = self._safe_build()
        if candidate is None:
            return
        name, ok = QInputDialog.getText(self, "Lưu thành Profile mới", "Nhập tên profile mới:")
        if ok and name.strip():
            self.save_as_requested.emit(name.strip(), candidate)

    def _on_duplicate(self) -> None:
        src = self._profile_combo.currentText().strip()
        if not src:
            return
        name, ok = QInputDialog.getText(self, "Nhân bản Profile", f"Tên bản sao của '{src}':")
        if ok and name.strip():
            self.duplicate_requested.emit(src, name.strip())

    def _on_delete(self) -> None:
        target = self._profile_combo.currentText().strip()
        if not target:
            return
        reply = QMessageBox.question(
            self,
            "Xóa Profile",
            f"Bạn có chắc chắn muốn xóa profile '{target}'?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if reply == QMessageBox.StandardButton.Yes:
            self.delete_requested.emit(target)

    def _on_import(self) -> None:
        file_path, _ = QFileDialog.getOpenFileName(
            self,
            "Nhập Profile từ tệp JSON",
            "",
            "JSON Files (*.json)",
        )
        if file_path:
            self.import_requested.emit(file_path)

    def _on_export(self) -> None:
        src = self._profile_combo.currentText().strip()
        if not src:
            return
        default_name = str(Path.cwd() / f"{src}.json")
        file_path, _ = QFileDialog.getSaveFileName(
            self,
            "Xuất Profile ra tệp JSON",
            default_name,
            "JSON Files (*.json)",
        )
        if file_path:
            self.export_requested.emit(src, file_path)

    def _on_validate(self) -> None:
        candidate = self._safe_build()
        if candidate is not None:
            self.validate_requested.emit(candidate)

    def _on_apply(self) -> None:
        if self._is_moving:
            self.show_validation_message(
                False,
                "Từ chối áp dụng cấu hình: Robot đang chuyển động. Hãy chờ đứng yên hoặc nhấn STOP.",
            )
            return
        candidate = self._safe_build()
        if candidate is not None:
            self.apply_requested.emit(candidate)
