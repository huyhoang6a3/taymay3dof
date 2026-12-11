from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from gui.widgets.joint_slider_widget import JointSliderWidget
from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState


class JointControlPanel(QWidget):
    move_joint_requested = Signal(str, float, float)
    move_all_joints_requested = Signal(dict, float)
    jog_joint_requested = Signal(str, float, float)
    home_requested = Signal()
    gripper_angle_requested = Signal(float)
    gripper_open_requested = Signal()
    gripper_close_requested = Signal()
    preset_apply_requested = Signal(str)
    preset_save_requested = Signal(str, dict)
    preset_delete_requested = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        root = QVBoxLayout(self)
        root.setSpacing(8)

        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("Bước nhảy (deg):"))
        self._step_combo = QComboBox()
        self._step_combo.currentIndexChanged.connect(self._on_step_changed)
        toolbar.addWidget(self._step_combo)

        toolbar.addWidget(QLabel("Tốc độ (độ/s):"))
        self._speed_spin = QDoubleSpinBox()
        self._speed_spin.setRange(1.0, 300.0)
        self._speed_spin.setValue(25.0)
        self._speed_spin.setSuffix(" °/s")
        toolbar.addWidget(self._speed_spin)

        toolbar.addStretch(1)

        self._apply_all_btn = QPushButton("Chạy đồng thời 3 khớp")
        self._apply_all_btn.setObjectName("primaryButton")
        self._apply_all_btn.clicked.connect(self._emit_move_all)

        self._home_btn = QPushButton("Về vị trí Home")
        self._home_btn.setObjectName("warningButton")
        self._home_btn.clicked.connect(self._confirm_and_emit_home)

        toolbar.addWidget(self._apply_all_btn)
        toolbar.addWidget(self._home_btn)
        root.addLayout(toolbar)

        kin_group = QGroupBox("Các khớp động học chính (Base / Shoulder / Elbow)")
        kin_layout = QVBoxLayout(kin_group)
        self._sliders: dict[str, JointSliderWidget] = {}
        labels = {
            "base": "Khớp Đế (Base - J1)",
            "shoulder": "Khớp Vai (Shoulder - J2)",
            "elbow": "Khớp Khuỷu (Elbow - J3)",
        }
        for joint_name, label in labels.items():
            slider = JointSliderWidget(joint_name=joint_name, display_name=label)
            slider.value_committed.connect(self._on_joint_committed)
            slider.step_requested.connect(self._on_joint_step)
            self._sliders[joint_name] = slider
            kin_layout.addWidget(slider)

        self._rel_label = QLabel("Ràng buộc cơ khí tương đối (Elbow - Shoulder): --")
        self._rel_label.setStyleSheet("color: #93C5FD;")
        kin_layout.addWidget(self._rel_label)
        root.addWidget(kin_group)

        grip_group = QGroupBox("Cơ cấu đầu kẹp độc lập (Gripper - không ảnh hưởng tọa độ XYZ)")
        grip_layout = QVBoxLayout(grip_group)
        self._gripper_slider = JointSliderWidget(
            joint_name="gripper",
            display_name="Đầu kẹp (Gripper)",
            min_angle=10.0,
            max_angle=80.0,
        )
        self._gripper_slider.value_committed.connect(lambda _j, val: self.gripper_angle_requested.emit(val))
        self._gripper_slider.step_requested.connect(self._on_gripper_step)
        grip_layout.addWidget(self._gripper_slider)

        grip_btns = QHBoxLayout()
        self._open_grip_btn = QPushButton("Mở kẹp")
        self._open_grip_btn.setObjectName("successButton")
        self._open_grip_btn.clicked.connect(self.gripper_open_requested.emit)
        self._close_grip_btn = QPushButton("Đóng kẹp")
        self._close_grip_btn.clicked.connect(self.gripper_close_requested.emit)
        grip_btns.addWidget(self._open_grip_btn)
        grip_btns.addWidget(self._close_grip_btn)
        grip_btns.addStretch(1)
        grip_layout.addLayout(grip_btns)
        root.addWidget(grip_group)

        preset_group = QGroupBox("Quản lý tư thế mẫu (Presets)")
        preset_layout = QHBoxLayout(preset_group)
        self._preset_combo = QComboBox()
        self._preset_combo.setMinimumWidth(160)
        self._apply_preset_btn = QPushButton("Chạy Preset")
        self._apply_preset_btn.setObjectName("primaryButton")
        self._apply_preset_btn.clicked.connect(self._emit_apply_preset)
        self._delete_preset_btn = QPushButton("Xóa Preset")
        self._delete_preset_btn.clicked.connect(self._emit_delete_preset)

        self._preset_name_edit = QLineEdit()
        self._preset_name_edit.setPlaceholderText("Tên preset mới...")
        self._save_preset_btn = QPushButton("Lưu tư thế hiện tại")
        self._save_preset_btn.clicked.connect(self._emit_save_preset)

        preset_layout.addWidget(QLabel("Preset:"))
        preset_layout.addWidget(self._preset_combo)
        preset_layout.addWidget(self._apply_preset_btn)
        preset_layout.addWidget(self._delete_preset_btn)
        preset_layout.addWidget(self._preset_name_edit, 1)
        preset_layout.addWidget(self._save_preset_btn)
        root.addWidget(preset_group)

        root.addStretch(1)

    def _selected_step(self) -> float:
        data = self._step_combo.currentData()
        return float(data) if data is not None else 5.0

    def _on_step_changed(self) -> None:
        step = self._selected_step()
        for slider in self._sliders.values():
            slider.set_step_deg(step)
        self._gripper_slider.set_step_deg(step)

    def _on_joint_committed(self, joint_name: str, angle_deg: float) -> None:
        self.move_joint_requested.emit(joint_name, angle_deg, float(self._speed_spin.value()))

    def _on_joint_step(self, joint_name: str, delta_deg: float) -> None:
        self.jog_joint_requested.emit(joint_name, delta_deg, float(self._speed_spin.value()))

    def _on_gripper_step(self, _joint_name: str, delta_deg: float) -> None:
        target = self._gripper_slider.current_value() + float(delta_deg)
        self.gripper_angle_requested.emit(target)

    def _emit_move_all(self) -> None:
        targets = {name: slider.current_value() for name, slider in self._sliders.items()}
        self.move_all_joints_requested.emit(targets, float(self._speed_spin.value()))

    def _confirm_and_emit_home(self) -> None:
        reply = QMessageBox.question(
            self,
            "Xác nhận về Home",
            "Bạn có chắc chắn muốn di chuyển robot về vị trí Home của profile hiện tại không?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if reply == QMessageBox.StandardButton.Yes:
            self.home_requested.emit()

    def _emit_apply_preset(self) -> None:
        name = self._preset_combo.currentText().strip()
        if name:
            self.preset_apply_requested.emit(name)

    def _emit_delete_preset(self) -> None:
        name = self._preset_combo.currentText().strip()
        if name:
            self.preset_delete_requested.emit(name)

    def _emit_save_preset(self) -> None:
        name = self._preset_name_edit.text().strip()
        if not name:
            QMessageBox.warning(self, "Thiếu tên Preset", "Vui lòng nhập tên cho preset mới.")
            return
        angles = {name_j: slider.current_value() for name_j, slider in self._sliders.items()}
        angles["gripper"] = self._gripper_slider.current_value()
        self.preset_save_requested.emit(name, angles)
        self._preset_name_edit.clear()

    def sync_from_model(self, model: RobotModel, preset_names: list[str]) -> None:
        for joint_name, slider in self._sliders.items():
            cfg = model.get_joint_config(joint_name)
            slider.set_limits(cfg.min_angle_deg, cfg.max_angle_deg)

        grip_cfg = model.profile.gripper
        grip_joint = model.get_joint_config("gripper")
        self._gripper_slider.set_limits(
            max(grip_cfg.min_angle_deg, grip_joint.min_angle_deg),
            min(grip_cfg.max_angle_deg, grip_joint.max_angle_deg),
        )

        self._step_combo.blockSignals(True)
        self._step_combo.clear()
        for step in model.profile.motion.joint_jog_steps_deg:
            self._step_combo.addItem(f"{step:.1f}°", float(step))
        self._step_combo.blockSignals(False)
        self._on_step_changed()

        self._speed_spin.setValue(model.profile.motion.default_speed_deg_s)
        rel = model.profile.relative_constraints
        self._rel_label.setText(
            f"Ràng buộc cơ khí tương đối (Elbow - Shoulder): [{rel.elbow_minus_shoulder_min_deg:.1f}°, {rel.elbow_minus_shoulder_max_deg:.1f}°]"
        )

        current_preset = self._preset_combo.currentText()
        self._preset_combo.clear()
        self._preset_combo.addItems(preset_names)
        if current_preset in preset_names:
            self._preset_combo.setCurrentText(current_preset)

    def sync_from_state(self, state: RobotState) -> None:
        est = state.estimated_joints
        cmd = state.commanded_joints
        for joint_name, slider in self._sliders.items():
            est_val = est.get(joint_name)
            cmd_val = cmd.get(joint_name)
            if est_val is not None:
                slider.set_value(est_val, commanded_deg=cmd_val, estimated_deg=est_val)
            else:
                slider.update_readout(commanded_deg=cmd_val, estimated_deg=None)

        grip_est = est.get("gripper")
        grip_cmd = cmd.get("gripper")
        if grip_est is not None:
            self._gripper_slider.set_value(grip_est, commanded_deg=grip_cmd, estimated_deg=grip_est)
        else:
            self._gripper_slider.update_readout(commanded_deg=grip_cmd, estimated_deg=None)
