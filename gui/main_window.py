from pathlib import Path
from typing import Any, Callable

from PySide6.QtCore import QObject, Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from app.application import RobotApplication
from gui.panels.calibration_panel import CalibrationPanel
from gui.panels.cartesian_panel import CartesianControlPanel
from gui.panels.config_panel import ConfigPanel
from gui.panels.dashboard_panel import DashboardPanel
from gui.panels.joint_panel import JointControlPanel
from gui.panels.logs_panel import LogsPanel
from gui.panels.simulation_panel import SimulationPanel
from gui.widgets.coordinate_frame_dialog import CoordinateFrameDialog
from gui.widgets.safety_banner import SafetyBanner
from src.control.calibration_service import REQUIRED_CALIBRATION_CHECKS
from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState
from src.kinematics.workspace import WorkspaceSummary
from src.motion.trajectory import Trajectory
from src.visualization.robot_visualizer import RobotVisualizerWidget


class _ControllerSignalBridge(QObject):
    state_changed = Signal(object)
    profile_changed = Signal(object)


class MainWindow(QMainWindow):
    def __init__(
        self,
        app: RobotApplication,
        visualizer_backend: str = "auto",
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._app = app
        self._controller = app.controller
        self._preview_trajectory: Trajectory | None = None
        self._workspace_summary: WorkspaceSummary | None = None
        self._closed = False

        self.setWindowTitle("Điều khiển EEZYbotARM Mk2 - Mô phỏng 3D & Phần cứng Arduino/PCA9685")
        self.resize(1360, 860)
        self._load_stylesheet()

        self._bridge = _ControllerSignalBridge(self)
        self._bridge.state_changed.connect(self._on_state_changed_ui)
        self._bridge.profile_changed.connect(self._on_profile_changed_ui)

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(10, 10, 10, 8)
        main_layout.setSpacing(8)

        main_layout.addWidget(self._build_top_header())

        self._safety_banner = SafetyBanner()
        main_layout.addWidget(self._safety_banner)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        self._tabs = QTabWidget()
        self._dashboard_panel = DashboardPanel()
        self._joint_panel = JointControlPanel()
        self._cartesian_panel = CartesianControlPanel()
        self._calibration_panel = CalibrationPanel()
        self._config_panel = ConfigPanel()
        self._simulation_panel = SimulationPanel()
        self._logs_panel = LogsPanel(event_handler=self._app.log_event_handler)

        self._tabs.addTab(self._dashboard_panel, "Tổng quan")
        self._tabs.addTab(self._joint_panel, "Điều khiển khớp")
        self._tabs.addTab(self._cartesian_panel, "Điều khiển tọa độ")
        self._tabs.addTab(self._calibration_panel, "Hiệu chuẩn")
        self._tabs.addTab(self._config_panel, "Cấu hình robot")
        self._tabs.addTab(self._simulation_panel, "Mô phỏng 3D")
        self._tabs.addTab(self._logs_panel, "Nhật ký")

        viz_container = QFrame()
        viz_container.setFrameShape(QFrame.Shape.StyledPanel)
        viz_layout = QVBoxLayout(viz_container)
        viz_layout.setContentsMargins(6, 6, 6, 6)
        viz_layout.setSpacing(6)

        self._visualizer = RobotVisualizerWidget(backend=visualizer_backend)
        self._viz_readout = QLabel("TCP ước tính: --")
        self._viz_readout.setStyleSheet("font-weight: bold; color: #93C5FD;")
        viz_layout.addWidget(self._visualizer, 1)
        viz_layout.addWidget(self._viz_readout)

        splitter.addWidget(self._tabs)
        splitter.addWidget(viz_container)
        splitter.setStretchFactor(0, 5)
        splitter.setStretchFactor(1, 4)
        main_layout.addWidget(splitter, 1)

        self._connect_signals()
        self._controller.subscribe_state_changed(self._bridge.state_changed.emit)
        self._controller.subscribe_profile_changed(self._bridge.profile_changed.emit)

        self._refresh_ports()
        self._recompute_workspace(step_deg=20.0, render=False)
        self._sync_all_from_model(self._controller.robot_model)
        self._sync_all_from_state(self._controller.robot_state)
        self.statusBar().showMessage("Hệ thống khởi động ở chế độ an toàn ngoại tuyến (chưa kết nối, chưa về Home).")

    @property
    def tabs(self) -> QTabWidget:
        return self._tabs

    @property
    def visualizer(self) -> RobotVisualizerWidget:
        return self._visualizer

    @property
    def dashboard_panel(self) -> DashboardPanel:
        return self._dashboard_panel

    @property
    def joint_panel(self) -> JointControlPanel:
        return self._joint_panel

    @property
    def cartesian_panel(self) -> CartesianControlPanel:
        return self._cartesian_panel

    @property
    def calibration_panel(self) -> CalibrationPanel:
        return self._calibration_panel

    @property
    def config_panel(self) -> ConfigPanel:
        return self._config_panel

    @property
    def simulation_panel(self) -> SimulationPanel:
        return self._simulation_panel

    @property
    def logs_panel(self) -> LogsPanel:
        return self._logs_panel

    @property
    def safety_banner(self) -> SafetyBanner:
        return self._safety_banner

    def _load_stylesheet(self) -> None:
        qss_path = Path(__file__).resolve().parent / "styles" / "theme.qss"
        if qss_path.is_file():
            self.setStyleSheet(qss_path.read_text(encoding="utf-8"))

    def _build_top_header(self) -> QFrame:
        header = QFrame()
        header.setObjectName("topHeaderBar")
        layout = QHBoxLayout(header)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(8)

        layout.addWidget(QLabel("Chế độ:"))
        self._mode_combo = QComboBox()
        self._mode_combo.addItem("Mô phỏng ngoại tuyến (Offline Mock)", "mock")
        self._mode_combo.addItem("Phần cứng thật (Serial COM)", "serial")
        self._mode_combo.currentIndexChanged.connect(self._on_connection_mode_changed)
        layout.addWidget(self._mode_combo)

        layout.addWidget(QLabel("Cổng COM:"))
        self._port_combo = QComboBox()
        self._port_combo.setMinimumWidth(130)
        layout.addWidget(self._port_combo)

        self._refresh_ports_btn = QPushButton("Làm mới")
        self._refresh_ports_btn.clicked.connect(self._refresh_ports)
        layout.addWidget(self._refresh_ports_btn)

        layout.addWidget(QLabel("Baud:"))
        self._baud_combo = QComboBox()
        for baud in (9600, 57600, 115200, 250000):
            self._baud_combo.addItem(str(baud), baud)
        self._baud_combo.setCurrentText("115200")
        layout.addWidget(self._baud_combo)

        self._connect_btn = QPushButton("Kết nối")
        self._connect_btn.setObjectName("primaryButton")
        self._connect_btn.clicked.connect(self._toggle_connect)
        layout.addWidget(self._connect_btn)

        self._arm_btn = QPushButton("Arm Robot")
        self._arm_btn.setObjectName("warningButton")
        self._arm_btn.clicked.connect(self._toggle_arm)
        layout.addWidget(self._arm_btn)

        self._profile_badge = QLabel("Profile: --")
        self._profile_badge.setObjectName("badgeNeutral")
        layout.addWidget(self._profile_badge)

        layout.addStretch(1)

        self._reset_estop_btn = QPushButton("Đặt lại E-STOP")
        self._reset_estop_btn.clicked.connect(self._on_clear_estop)
        layout.addWidget(self._reset_estop_btn)

        self._estop_btn = QPushButton("DỪNG KHẨN CẤP (STOP)")
        self._estop_btn.setObjectName("estopButton")
        self._estop_btn.clicked.connect(self._on_emergency_stop)
        layout.addWidget(self._estop_btn)

        self._on_connection_mode_changed()
        return header

    def _connect_signals(self) -> None:
        self._dashboard_panel.open_frame_dialog_requested.connect(self.open_coordinate_frame_dialog)
        self._dashboard_panel.ping_requested.connect(self._on_ping)

        self._joint_panel.move_joint_requested.connect(self._on_move_joint)
        self._joint_panel.move_all_joints_requested.connect(self._on_move_all_joints)
        self._joint_panel.jog_joint_requested.connect(self._on_jog_joint)
        self._joint_panel.home_requested.connect(self._on_home)
        self._joint_panel.gripper_angle_requested.connect(self._on_gripper_angle)
        self._joint_panel.gripper_open_requested.connect(self._on_gripper_open)
        self._joint_panel.gripper_close_requested.connect(self._on_gripper_close)
        self._joint_panel.preset_apply_requested.connect(self._on_apply_preset)
        self._joint_panel.preset_save_requested.connect(self._on_save_preset)
        self._joint_panel.preset_delete_requested.connect(self._on_delete_preset)

        self._cartesian_panel.preview_requested.connect(self._on_cartesian_preview)
        self._cartesian_panel.move_requested.connect(self._on_cartesian_move)
        self._cartesian_panel.jog_requested.connect(self._on_cartesian_jog)
        self._cartesian_panel.open_frame_dialog_requested.connect(self.open_coordinate_frame_dialog)

        self._calibration_panel.test_pulse_requested.connect(self._on_test_pulse)
        self._calibration_panel.disable_pwm_requested.connect(self._on_disable_pwm)
        self._calibration_panel.save_calibration_requested.connect(self._on_save_calibration)
        self._calibration_panel.confirm_calibrated_requested.connect(self._on_confirm_calibrated)

        self._config_panel.load_profile_requested.connect(self._on_load_profile)
        self._config_panel.save_profile_requested.connect(self._on_save_profile)
        self._config_panel.save_as_requested.connect(self._on_save_as_profile)
        self._config_panel.duplicate_requested.connect(self._on_duplicate_profile)
        self._config_panel.delete_requested.connect(self._on_delete_profile)
        self._config_panel.import_requested.connect(self._on_import_profile)
        self._config_panel.export_requested.connect(self._on_export_profile)
        self._config_panel.restore_default_requested.connect(self._on_restore_default_profile)
        self._config_panel.restore_backup_requested.connect(self._on_restore_backup_profile)
        self._config_panel.validate_requested.connect(self._on_validate_profile)
        self._config_panel.apply_requested.connect(self._on_apply_profile)
        self._config_panel.open_frame_dialog_requested.connect(self.open_coordinate_frame_dialog)

        self._simulation_panel.camera_view_requested.connect(self._visualizer.set_camera_view)
        self._simulation_panel.reset_camera_requested.connect(self._visualizer.reset_camera)
        self._simulation_panel.toggle_axes_requested.connect(self._visualizer.set_show_axes)
        self._simulation_panel.toggle_workspace_requested.connect(self._visualizer.set_show_workspace)
        self._simulation_panel.toggle_trajectory_requested.connect(self._visualizer.set_show_trajectory)
        self._simulation_panel.toggle_meshes_requested.connect(self._visualizer.set_show_meshes)
        self._simulation_panel.recompute_workspace_requested.connect(
            lambda step: self._recompute_workspace(step_deg=step, render=True)
        )

    def _run_action(self, fn: Callable[[], Any], success_msg: str | None = None) -> Any:
        try:
            result = fn()
            if success_msg:
                self.statusBar().showMessage(success_msg)
            return result
        except Exception as exc:
            self._controller.logger.error("Thao tác GUI thất bại: %s", exc)
            self.statusBar().showMessage(f"Lỗi: {exc}")
            return None
        finally:
            self._sync_all_from_state(self._controller.robot_state)

    def _on_connection_mode_changed(self) -> None:
        is_serial = self._mode_combo.currentData() == "serial"
        self._port_combo.setEnabled(is_serial)
        self._refresh_ports_btn.setEnabled(is_serial)
        self._baud_combo.setEnabled(is_serial)

    def _refresh_ports(self) -> None:
        self._port_combo.clear()
        try:
            ports = self._controller.list_available_ports()
            for info in ports:
                label = f"{info.device} ({info.description})" if info.description else info.device
                self._port_combo.addItem(label, info.device)
            if not ports:
                self._port_combo.addItem("Không tìm thấy cổng COM", "")
        except Exception as exc:
            self._controller.logger.warning("Không thể quét cổng COM: %s", exc)
            self._port_combo.addItem("Lỗi quét cổng COM", "")

    def _toggle_connect(self) -> None:
        if self._controller.hardware.is_connected():
            self._run_action(self._controller.disconnect, "Đã ngắt kết nối phần cứng an toàn.")
            return

        use_mock = self._mode_combo.currentData() == "mock"
        baudrate = int(self._baud_combo.currentData())
        if use_mock:
            self._run_action(
                lambda: self._controller.connect(port="MOCK", use_mock=True, baudrate=baudrate),
                "Đã kết nối chế độ mô phỏng ngoại tuyến (Offline Mock) - trạng thái Disarmed.",
            )
            return

        port_val = str(self._port_combo.currentData() or "").strip()
        if not port_val:
            self.statusBar().showMessage("Lỗi: Vui lòng chọn cổng COM hợp lệ trước khi kết nối phần cứng thật.")
            return
        self._run_action(
            lambda: self._controller.connect(port=port_val, use_mock=False, baudrate=baudrate),
            f"Đã kết nối cổng {port_val} (chưa Arm).",
        )

    def _toggle_arm(self) -> None:
        if not self._controller.hardware.is_connected():
            self.statusBar().showMessage("Cảnh báo: Chưa kết nối phần cứng. Hãy kết nối trước khi Arm.")
            return
        if self._controller.hardware.is_armed():
            self._run_action(self._controller.disarm, "Đã chuyển phần cứng sang trạng thái Disarmed.")
        else:
            self._run_action(self._controller.arm, "Đã Arm Robot (cho phép xuất lệnh chuyển động).")

    def _on_emergency_stop(self) -> None:
        self._preview_trajectory = None
        self._run_action(self._controller.emergency_stop, "ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP (E-STOP)!")

    def _on_clear_estop(self) -> None:
        self._run_action(
            self._controller.clear_emergency_stop,
            "Đã đặt lại cờ E-STOP (Robot vẫn giữ trạng thái Disarmed để đảm bảo an toàn).",
        )

    def _on_ping(self) -> None:
        resp = self._run_action(self._controller.hardware.ping)
        if resp is not None:
            self.statusBar().showMessage(f"PING: {resp.status.value} - {resp.message}")

    def open_coordinate_frame_dialog(self) -> None:
        dialog = CoordinateFrameDialog(self._controller.robot_model, self)
        dialog.exec()

    def _on_move_joint(self, joint_name: str, angle_deg: float, speed_deg_s: float) -> None:
        self._preview_trajectory = None
        self._run_action(
            lambda: self._controller.joint_controller.move_joint(joint_name, angle_deg, speed_deg_s=speed_deg_s),
            f"Đã đặt khớp {joint_name} = {angle_deg:.1f}°.",
        )

    def _on_move_all_joints(self, targets: dict, speed_deg_s: float) -> None:
        self._preview_trajectory = None
        self._run_action(
            lambda: self._controller.joint_controller.move_joints(targets, speed_deg_s=speed_deg_s),
            "Đã di chuyển đồng bộ các khớp động học.",
        )

    def _on_jog_joint(self, joint_name: str, delta_deg: float, speed_deg_s: float) -> None:
        self._preview_trajectory = None
        self._run_action(
            lambda: self._controller.joint_controller.jog_joint(joint_name, delta_deg, speed_deg_s=speed_deg_s),
            f"Jog khớp {joint_name} ({delta_deg:+.1f}°).",
        )

    def _on_home(self) -> None:
        self._preview_trajectory = None
        self._run_action(
            lambda: self._controller.joint_controller.move_to_home(confirmed=True),
            "Đã đưa robot về tư thế Home.",
        )

    def _on_gripper_angle(self, angle_deg: float) -> None:
        self._run_action(
            lambda: self._controller.gripper_controller.set_angle(angle_deg),
            f"Đã đặt đầu kẹp = {angle_deg:.1f}°.",
        )

    def _on_gripper_open(self) -> None:
        self._run_action(self._controller.gripper_controller.open_gripper, "Đã mở đầu kẹp.")

    def _on_gripper_close(self) -> None:
        self._run_action(self._controller.gripper_controller.close_gripper, "Đã đóng đầu kẹp.")

    def _on_apply_preset(self, name: str) -> None:
        def _run() -> None:
            preset = self._controller.preset_manager.get_preset(self._controller.robot_model.profile, name)
            self._controller.joint_controller.execute_preset(preset)

        self._preview_trajectory = None
        self._run_action(_run, f"Đã chạy preset '{name}'.")

    def _on_save_preset(self, name: str, angles: dict) -> None:
        def _run() -> None:
            profile = self._controller.robot_model.profile
            if name in self._controller.preset_manager.list_presets(profile):
                self._controller.preset_manager.update_preset(profile, name, angles=angles)
            else:
                self._controller.preset_manager.create_preset(profile, name, angles=angles)
            self._joint_panel.sync_from_model(
                self._controller.robot_model,
                self._controller.preset_manager.list_presets(profile),
            )

        self._run_action(_run, f"Đã lưu preset '{name}'.")

    def _on_delete_preset(self, name: str) -> None:
        def _run() -> None:
            profile = self._controller.robot_model.profile
            self._controller.preset_manager.delete_preset(profile, name)
            self._joint_panel.sync_from_model(
                self._controller.robot_model,
                self._controller.preset_manager.list_presets(profile),
            )

        self._run_action(_run, f"Đã xóa preset '{name}'.")

    def _on_cartesian_preview(self, x: float, y: float, z: float, speed_scale: float) -> None:
        result = self._run_action(
            lambda: self._controller.cartesian_controller.preview_move((x, y, z), speed_scale=speed_scale)
        )
        if result is not None:
            self._cartesian_panel.show_preview_result(result)
            self._preview_trajectory = result.trajectory if result.valid else None
            self._render_3d()
            if result.valid:
                self.statusBar().showMessage(f"Xem trước Cartesian ({x:.1f}, {y:.1f}, {z:.1f}) mm hợp lệ.")
            else:
                self.statusBar().showMessage(f"Xem trước Cartesian không hợp lệ: {result.reason}")

    def _on_cartesian_move(self, x: float, y: float, z: float, speed_scale: float) -> None:
        send_hw = self._controller.hardware.is_connected()
        move_res = self._run_action(
            lambda: self._controller.cartesian_controller.move_to(
                (x, y, z),
                speed_scale=speed_scale,
                send_to_hardware=send_hw,
            ),
            f"Đã thực thi di chuyển Cartesian tới ({x:.1f}, {y:.1f}, {z:.1f}) mm.",
        )
        if move_res is not None:
            self._cartesian_panel.show_preview_result(move_res.preview)
            self._preview_trajectory = move_res.preview.trajectory
            self._render_3d()

    def _on_cartesian_jog(self, axis: str, delta_mm: float, speed_scale: float) -> None:
        send_hw = self._controller.hardware.is_connected()
        move_res = self._run_action(
            lambda: self._controller.cartesian_controller.jog(
                axis,
                delta_mm,
                speed_scale=speed_scale,
                send_to_hardware=send_hw,
            ),
            f"Đã Jog trục {axis.upper()} {delta_mm:+.1f} mm.",
        )
        if move_res is not None:
            self._cartesian_panel.show_preview_result(move_res.preview)
            self._preview_trajectory = move_res.preview.trajectory
            self._render_3d()

    def _on_test_pulse(self, channel: int, pulse_us: int) -> None:
        self._run_action(
            lambda: self._controller.calibration_service.test_servo_pulse(channel, pulse_us),
            f"Đã gửi xung thử nghiệm CH{channel} -> {pulse_us} us.",
        )

    def _on_disable_pwm(self, channel: int) -> None:
        self._run_action(
            lambda: self._controller.calibration_service.disable_pwm(channel),
            f"Đã tắt xung PWM trên kênh CH{channel}.",
        )

    def _on_save_calibration(self, payload: dict) -> None:
        def _run() -> None:
            calib = self._controller.calibration_service
            profile = self._controller.robot_model.profile
            joint_name = str(payload["joint_name"])
            updated = calib.update_servo_calibration(
                profile,
                joint_name,
                channel=int(payload["channel"]),
                min_pulse_us=int(payload["min_pulse_us"]),
                max_pulse_us=int(payload["max_pulse_us"]),
                neutral_pulse_us=int(payload["neutral_pulse_us"]),
                direction=int(payload["direction"]),
                zero_offset_deg=float(payload["zero_offset_deg"]),
                sync_hardware=self._controller.hardware.is_connected(),
            )
            updated = calib.update_joint_calibration(
                updated,
                joint_name,
                min_angle_deg=float(payload["min_angle_deg"]),
                max_angle_deg=float(payload["max_angle_deg"]),
                home_angle_deg=float(payload["home_angle_deg"]),
                direction=int(payload["direction"]),
                zero_offset_deg=float(payload["zero_offset_deg"]),
            )
            updated = calib.update_geometry(
                updated,
                base_height_mm=float(payload["base_height_mm"]),
                link1_length_mm=float(payload["link1_length_mm"]),
                link2_length_mm=float(payload["link2_length_mm"]),
                rear_lever_length_mm=float(payload["rear_lever_length_mm"]),
                parallel_link_length_mm=float(payload["parallel_link_length_mm"]),
                wrist_horizontal_offset_mm=float(payload["wrist_horizontal_offset_mm"]),
                tcp_offset_mm=payload["tcp_offset_mm"],
            )
            self._controller.apply_profile(updated)

        self._run_action(_run, "Đã cập nhật và lưu thông số hiệu chuẩn vào profile đang dùng.")

    def _on_confirm_calibrated(self, checks: dict) -> None:
        def _run() -> None:
            checked_keys = [k for k in REQUIRED_CALIBRATION_CHECKS if checks.get(k, False)]
            updated = self._controller.calibration_service.mark_calibrated(
                self._controller.robot_model.profile,
                checked_keys,
            )
            self._controller.apply_profile(updated)

        self._run_action(_run, "Đã xác nhận hoàn tất hiệu chuẩn (calibrated) cho profile hiện tại!")

    def _on_load_profile(self, profile_name: str) -> None:
        self._preview_trajectory = None
        self._run_action(
            lambda: self._controller.switch_profile(profile_name),
            f"Đã tải và kích hoạt profile '{profile_name}'.",
        )

    def _on_save_profile(self, candidate: Any) -> None:
        def _run() -> None:
            self._controller.config_manager.save_profile(
                candidate,
                robot_is_moving=self._controller.robot_state.is_moving,
            )
            self._config_panel.show_validation_message(True, f"Đã lưu profile '{candidate.profile_name}'.")
            self._refresh_config_panel()

        self._run_action(_run, f"Đã lưu profile '{candidate.profile_name}'.")

    def _on_save_as_profile(self, new_name: str, candidate: Any) -> None:
        def _run() -> None:
            created = self._controller.config_manager.create_profile(
                new_name,
                base_profile=candidate,
                calibration_status=candidate.calibration_status,
            )
            self._controller.switch_profile(created.profile_name)
            self._config_panel.show_validation_message(True, f"Đã lưu thành profile mới '{new_name}'.")

        self._run_action(_run, f"Đã tạo và kích hoạt profile '{new_name}'.")

    def _on_duplicate_profile(self, src_name: str, target_name: str) -> None:
        def _run() -> None:
            self._controller.config_manager.duplicate_profile(src_name, target_name)
            self._refresh_config_panel()
            self._config_panel.show_validation_message(True, f"Đã nhân bản '{src_name}' thành '{target_name}'.")

        self._run_action(_run, f"Đã nhân bản profile '{target_name}'.")

    def _on_delete_profile(self, target_name: str) -> None:
        def _run() -> None:
            self._controller.config_manager.delete_profile(target_name)
            self._refresh_config_panel()
            self._config_panel.show_validation_message(True, f"Đã xóa profile '{target_name}'.")

        self._run_action(_run, f"Đã xóa profile '{target_name}'.")

    def _on_import_profile(self, file_path: str) -> None:
        def _run() -> None:
            imported = self._controller.config_manager.import_profile(
                Path(file_path),
                overwrite=True,
                robot_is_moving=self._controller.robot_state.is_moving,
            )
            self._refresh_config_panel()
            self._config_panel.show_validation_message(True, f"Đã nhập profile '{imported.profile_name}'.")

        self._run_action(_run, "Đã nhập profile JSON thành công.")

    def _on_export_profile(self, profile_name: str, dest_path: str) -> None:
        self._run_action(
            lambda: self._controller.config_manager.export_profile(profile_name, Path(dest_path)),
            f"Đã xuất profile '{profile_name}' ra '{dest_path}'.",
        )

    def _on_restore_default_profile(self) -> None:
        self._preview_trajectory = None
        self._run_action(
            self._controller.restore_default_profile,
            "Đã khôi phục profile mặc định.",
        )

    def _on_restore_backup_profile(self) -> None:
        self._preview_trajectory = None
        self._run_action(
            self._controller.restore_backup_profile,
            "Đã khôi phục bản sao lưu cấu hình gần nhất.",
        )

    def _on_validate_profile(self, candidate: Any) -> None:
        try:
            validated = self._controller.config_manager.validator.validate_profile(candidate)
            report = self._controller.config_manager.preview_workspace_impact(validated)
            if report.has_significant_change:
                warn_txt = " | ".join(report.warnings)
                self._config_panel.show_validation_message(
                    True,
                    f"Hợp lệ! Lưu ý thay đổi vùng làm việc (Δreach={report.max_reach_delta_mm:.1f} mm): {warn_txt}",
                )
            else:
                self._config_panel.show_validation_message(True, "Cấu hình hợp lệ theo JSON Schema và ràng buộc an toàn.")
        except Exception as exc:
            self._config_panel.show_validation_message(False, f"Kiểm tra thất bại: {exc}")

    def _on_apply_profile(self, candidate: Any) -> None:
        def _run() -> None:
            self._controller.apply_profile(candidate)
            self._config_panel.show_validation_message(
                True,
                f"Đã áp dụng profile '{candidate.profile_name}' và tái tạo đồng bộ FK/IK/Workspace.",
            )

        self._preview_trajectory = None
        self._run_action(_run, f"Đã áp dụng profile '{candidate.profile_name}'.")

    def _recompute_workspace(self, step_deg: float = 20.0, render: bool = True) -> None:
        try:
            self._workspace_summary = self._controller.workspace.sample_workspace(step_deg=step_deg)
        except Exception as exc:
            self._controller.logger.warning("Không thể lấy mẫu vùng làm việc: %s", exc)
            self._workspace_summary = None
        if render:
            self._render_3d()

    def _refresh_config_panel(self) -> None:
        model = self._controller.robot_model
        profiles = self._controller.config_manager.list_profiles()
        self._config_panel.load_profile(model.profile, profiles, model.profile_name)

    def _sync_all_from_model(self, model: RobotModel) -> None:
        self._profile_badge.setText(f"Profile: {model.profile_name}")
        presets = self._controller.preset_manager.list_presets(model.profile)
        self._joint_panel.sync_from_model(model, presets)
        self._cartesian_panel.sync_from_model(model)
        self._calibration_panel.load_from_model(model)
        self._refresh_config_panel()

        show_ws = bool(model.profile.visualization.show_workspace)
        self._visualizer.set_show_workspace(show_ws)
        self._simulation_panel.set_workspace_checked(show_ws)
        self._baud_combo.setCurrentText(str(model.profile.communication.baudrate))
        self._render_3d()

    def _sync_all_from_state(self, state: RobotState) -> None:
        hw_status = self._controller.hardware.get_status()
        is_connected = self._controller.hardware.is_connected()
        is_mock = hw_status.is_mock
        model = self._controller.robot_model

        self._connect_btn.setText("Ngắt kết nối" if is_connected else "Kết nối")
        self._arm_btn.setText("Disarm Robot" if state.is_armed else "Arm Robot")
        self._arm_btn.setEnabled(is_connected and not state.is_estopped)

        self._safety_banner.update_status(
            is_connected=is_connected,
            is_mock=is_mock,
            port=hw_status.port,
            is_armed=state.is_armed,
            calibration_status=model.calibration_status,
            is_estopped=state.is_estopped,
        )

        self._dashboard_panel.refresh(
            state=state,
            model=model,
            is_connected=is_connected,
            is_mock=is_mock,
            port=hw_status.port,
            baudrate=model.profile.communication.baudrate,
        )
        self._joint_panel.sync_from_state(state)
        self._cartesian_panel.sync_from_state(state, model, is_connected, is_mock)
        self._calibration_panel.set_hardware_controls_enabled(is_connected and state.is_armed and not state.is_estopped)
        self._config_panel.set_moving_state(state.is_moving)
        self._render_3d()

    def _render_3d(self) -> None:
        angles = self._controller.joint_controller.get_current_angles()
        try:
            fk_result = self._controller.fk.compute(angles, validate=False)
        except Exception:
            return
        self._visualizer.update_scene(
            fk_result=fk_result,
            robot_model=self._controller.robot_model,
            workspace_summary=self._workspace_summary,
            preview_trajectory=self._preview_trajectory,
        )
        self._simulation_panel.update_mesh_status(self._visualizer.get_mesh_status())
        tx, ty, tz = fk_result.tcp_position_mm
        self._viz_readout.setText(
            f"TCP ước tính theo lệnh: X={tx:.1f} mm | Y={ty:.1f} mm | Z={tz:.1f} mm "
            f"(Base={angles['base']:.1f}°, Shoulder={angles['shoulder']:.1f}°, Elbow={angles['elbow']:.1f}°)"
        )

    def _on_state_changed_ui(self, state: RobotState) -> None:
        if not self._closed:
            self._sync_all_from_state(state)

    def _on_profile_changed_ui(self, model: RobotModel) -> None:
        if not self._closed:
            self._recompute_workspace(step_deg=20.0, render=False)
            self._sync_all_from_model(model)
            self._sync_all_from_state(self._controller.robot_state)

    def cleanup(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._controller.unsubscribe_state_changed(self._bridge.state_changed.emit)
        self._controller.unsubscribe_profile_changed(self._bridge.profile_changed.emit)
        self._logs_panel.detach()
        self._visualizer.close_visualizer()

    def closeEvent(self, event: Any) -> None:
        self.cleanup()
        super().closeEvent(event)
