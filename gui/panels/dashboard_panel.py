from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState


class DashboardPanel(QWidget):
    open_frame_dialog_requested = Signal()
    ping_requested = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        root = QVBoxLayout(self)
        root.setSpacing(10)

        status_group = QGroupBox("Trạng thái hệ thống hiện tại")
        status_grid = QGridLayout(status_group)
        status_grid.setSpacing(8)

        self._conn_val = QLabel("--")
        self._port_baud_val = QLabel("--")
        self._mode_val = QLabel("--")
        self._profile_val = QLabel("--")
        self._calib_val = QLabel("--")
        self._moving_val = QLabel("--")
        self._arm_val = QLabel("--")
        self._estop_val = QLabel("--")

        rows = [
            ("Kết nối phần cứng:", self._conn_val, "Cổng COM / Baudrate:", self._port_baud_val),
            ("Chế độ điều khiển:", self._mode_val, "Profile đang dùng:", self._profile_val),
            ("Trạng thái hiệu chuẩn:", self._calib_val, "Trạng thái chuyển động:", self._moving_val),
            ("Trạng thái Arm:", self._arm_val, "Trạng thái E-STOP:", self._estop_val),
        ]
        for r_idx, (l1, w1, l2, w2) in enumerate(rows):
            lbl1 = QLabel(l1)
            lbl1.setStyleSheet("color: #94A3B8;")
            lbl2 = QLabel(l2)
            lbl2.setStyleSheet("color: #94A3B8;")
            w1.setStyleSheet("font-weight: bold;")
            w2.setStyleSheet("font-weight: bold;")
            status_grid.addWidget(lbl1, r_idx, 0)
            status_grid.addWidget(w1, r_idx, 1)
            status_grid.addWidget(lbl2, r_idx, 2)
            status_grid.addWidget(w2, r_idx, 3)

        root.addWidget(status_group)

        pose_group = QGroupBox("Giá trị ước tính theo lệnh (chưa có encoder)")
        pose_layout = QVBoxLayout(pose_group)

        source_note = QLabel(
            "Lưu ý: Servo RC không có phản hồi vị trí vật lý. Mọi tọa độ XYZ và góc khớp dưới đây "
            "là Giá trị ước tính theo lệnh (chưa có encoder)."
        )
        source_note.setWordWrap(True)
        source_note.setStyleSheet("color: #FDE68A; font-weight: 600;")
        pose_layout.addWidget(source_note)

        pose_grid = QGridLayout()
        self._xyz_est_val = QLabel("--")
        self._xyz_est_val.setStyleSheet("font-size: 15px; font-weight: bold; color: #93C5FD;")
        self._xyz_req_val = QLabel("--")
        self._joint_est_val = QLabel("--")
        self._joint_est_val.setStyleSheet("font-weight: bold;")
        self._joint_cmd_val = QLabel("--")

        pose_grid.addWidget(QLabel("Tọa độ TCP ước tính (mm):"), 0, 0)
        pose_grid.addWidget(self._xyz_est_val, 0, 1)
        pose_grid.addWidget(QLabel("Tọa độ mục tiêu gần nhất:"), 1, 0)
        pose_grid.addWidget(self._xyz_req_val, 1, 1)
        pose_grid.addWidget(QLabel("Góc khớp ước tính (độ):"), 2, 0)
        pose_grid.addWidget(self._joint_est_val, 2, 1)
        pose_grid.addWidget(QLabel("Góc khớp đã gửi lệnh (độ):"), 3, 0)
        pose_grid.addWidget(self._joint_cmd_val, 3, 1)
        pose_layout.addLayout(pose_grid)

        root.addWidget(pose_group)

        safety_group = QGroupBox("Cảnh báo an toàn & Giới hạn Dừng khẩn cấp phần mềm")
        safety_layout = QVBoxLayout(safety_group)

        self._warnings_label = QLabel("")
        self._warnings_label.setWordWrap(True)
        self._warnings_label.setStyleSheet("color: #FDE68A;")
        safety_layout.addWidget(self._warnings_label)

        estop_note = QLabel(
            "Giới hạn của E-STOP phần mềm: Nút 'DỪNG KHẨN CẤP (STOP)' sẽ hủy quỹ đạo nội suy, "
            "xóa hàng đợi lệnh, đưa phần mềm về trạng thái Disarmed và gửi lệnh STOP ưu tiên qua Serial "
            "để Arduino dừng nội suy ngay và giữ nguyên xung PWM hiện tại (tránh rơi cánh tay; tắt PWM "
            "hoàn toàn thực hiện riêng qua lệnh DISABLE_PWM). Nút này KHÔNG thay thế công tắc ngắt nguồn "
            "vật lý trên mạch công suất servo; luôn bố trí công tắc ngắt nguồn phần cứng khi vận hành thật."
        )
        estop_note.setWordWrap(True)
        estop_note.setStyleSheet("color: #CBD5E1;")
        safety_layout.addWidget(estop_note)

        btn_row = QHBoxLayout()
        self._ping_btn = QPushButton("Kiểm tra kết nối (PING)")
        self._ping_btn.clicked.connect(self.ping_requested.emit)
        self._frame_btn = QPushButton("Xem hệ trục tọa độ chuẩn")
        self._frame_btn.clicked.connect(self.open_frame_dialog_requested.emit)
        btn_row.addWidget(self._ping_btn)
        btn_row.addWidget(self._frame_btn)
        btn_row.addStretch(1)
        safety_layout.addLayout(btn_row)

        root.addWidget(safety_group)
        root.addStretch(1)

    def refresh(
        self,
        *,
        state: RobotState,
        model: RobotModel,
        is_connected: bool,
        is_mock: bool,
        port: str | None,
        baudrate: int,
    ) -> None:
        if not is_connected:
            self._conn_val.setText("Chưa kết nối (Ngoại tuyến)")
        elif is_mock:
            self._conn_val.setText("Đã kết nối (Offline Mock)")
        else:
            self._conn_val.setText("Đã kết nối (Serial COM thật)")

        port_text = port or ("MOCK" if is_mock and is_connected else "Chưa chọn")
        self._port_baud_val.setText(f"{port_text} @ {baudrate} bps")

        mode_names = {
            "JOINT": "Điều khiển khớp (JOINT)",
            "CARTESIAN": "Điều khiển tọa độ (CARTESIAN)",
            "CALIBRATION": "Hiệu chuẩn (CALIBRATION)",
        }
        self._mode_val.setText(mode_names.get(state.mode.value, state.mode.value))
        self._profile_val.setText(model.profile_name)

        calib_names = {
            "provisional": "Chưa hiệu chuẩn (provisional)",
            "in_progress": "Đang hiệu chuẩn (in_progress)",
            "calibrated": "Đã hiệu chuẩn (calibrated)",
        }
        self._calib_val.setText(calib_names.get(model.calibration_status, model.calibration_status))
        self._moving_val.setText("Đang di chuyển" if state.is_moving else "Đứng yên")
        self._arm_val.setText("ĐÃ ARM" if state.is_armed else "CHƯA ARM (Disarmed)")
        self._estop_val.setText("ĐANG KÍCH HOẠT E-STOP" if state.is_estopped else "Bình thường")

        if state.estimated_cartesian is not None:
            x, y, z = state.estimated_cartesian
            self._xyz_est_val.setText(f"X = {x:.2f} mm | Y = {y:.2f} mm | Z = {z:.2f} mm")
        else:
            self._xyz_est_val.setText("Chưa có dữ liệu")

        if state.requested_cartesian is not None:
            rx, ry, rz = state.requested_cartesian
            self._xyz_req_val.setText(f"X = {rx:.2f} mm | Y = {ry:.2f} mm | Z = {rz:.2f} mm")
        else:
            self._xyz_req_val.setText("Chưa có lệnh Cartesian")

        est = state.estimated_joints
        if est:
            self._joint_est_val.setText(
                f"Base: {est.get('base', 0.0):.1f}° | Shoulder: {est.get('shoulder', 0.0):.1f}° | "
                f"Elbow: {est.get('elbow', 0.0):.1f}° | Gripper: {est.get('gripper', 0.0):.1f}°"
            )
        else:
            self._joint_est_val.setText("--")

        cmd = state.commanded_joints
        if cmd:
            self._joint_cmd_val.setText(
                f"Base: {cmd.get('base', 0.0):.1f}° | Shoulder: {cmd.get('shoulder', 0.0):.1f}° | "
                f"Elbow: {cmd.get('elbow', 0.0):.1f}° | Gripper: {cmd.get('gripper', 0.0):.1f}°"
            )
        else:
            self._joint_cmd_val.setText("Chưa gửi lệnh nào")

        warnings: list[str] = []
        if not model.is_calibrated:
            warnings.append(
                "• Profile hiện tại ở trạng thái chưa hiệu chuẩn hoàn tất: điều khiển Cartesian trên phần cứng thật bị khóa."
            )
        if state.is_estopped:
            warnings.append("• Dừng khẩn cấp (E-STOP) đang bật: mọi chuyển động đều bị chặn.")
        if is_connected and not state.is_armed:
            warnings.append("• Phần cứng đang ở trạng thái Disarmed: nhấn 'Arm Robot' để cho phép xuất lệnh.")
        if not warnings:
            warnings.append("• Không có cảnh báo an toàn tức thời.")
        self._warnings_label.setText("\n".join(warnings))
        self._ping_btn.setEnabled(is_connected)
