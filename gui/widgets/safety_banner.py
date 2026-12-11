from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QWidget


class SafetyBanner(QFrame):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("safetyBanner")
        self.setProperty("estop", "false")

        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(8)

        self._conn_badge = QLabel("Chưa kết nối (Ngoại tuyến)")
        self._conn_badge.setObjectName("badgeNeutral")

        self._arm_badge = QLabel("CHƯA ARM (Disarmed)")
        self._arm_badge.setObjectName("badgeNeutral")

        self._calib_badge = QLabel("Chưa hiệu chuẩn (provisional)")
        self._calib_badge.setObjectName("badgeWarn")

        self._estop_badge = QLabel("E-STOP: BÌNH THƯỜNG")
        self._estop_badge.setObjectName("badgeOk")

        self._note_label = QLabel("Lưu ý: Không tự động kết nối hoặc về Home khi khởi động.")
        self._note_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        layout.addWidget(self._conn_badge)
        layout.addWidget(self._arm_badge)
        layout.addWidget(self._calib_badge)
        layout.addWidget(self._estop_badge)
        layout.addStretch(1)
        layout.addWidget(self._note_label)

    def update_status(
        self,
        *,
        is_connected: bool,
        is_mock: bool,
        port: str | None,
        is_armed: bool,
        calibration_status: str,
        is_estopped: bool,
    ) -> None:
        if is_connected:
            if is_mock:
                self._conn_badge.setText("Chế độ: Mô phỏng ngoại tuyến (Offline Mock)")
                self._conn_badge.setObjectName("badgeOk")
            else:
                port_text = port or "COM"
                self._conn_badge.setText(f"Chế độ: Phần cứng thật ({port_text})")
                self._conn_badge.setObjectName("badgeOk")
        else:
            self._conn_badge.setText("Chưa kết nối (An toàn ngoại tuyến)")
            self._conn_badge.setObjectName("badgeNeutral")

        if is_armed:
            self._arm_badge.setText("ĐÃ ARM (Cho phép xuất lệnh)")
            self._arm_badge.setObjectName("badgeWarn")
        else:
            self._arm_badge.setText("CHƯA ARM (Disarmed)")
            self._arm_badge.setObjectName("badgeNeutral")

        if calibration_status == "calibrated":
            self._calib_badge.setText("Đã hiệu chuẩn (calibrated)")
            self._calib_badge.setObjectName("badgeOk")
        elif calibration_status == "in_progress":
            self._calib_badge.setText("Đang hiệu chuẩn (chưa xác nhận)")
            self._calib_badge.setObjectName("badgeWarn")
        else:
            self._calib_badge.setText("Chưa hiệu chuẩn (provisional)")
            self._calib_badge.setObjectName("badgeWarn")

        if is_estopped:
            self._estop_badge.setText("CẢNH BÁO: DỪNG KHẨN CẤP (E-STOP)")
            self._estop_badge.setObjectName("badgeDanger")
            self._note_label.setText("Đang khóa chuyển động! Hãy kiểm tra an toàn trước khi đặt lại E-STOP.")
            self.setProperty("estop", "true")
        else:
            self._estop_badge.setText("E-STOP: Sẵn sàng")
            self._estop_badge.setObjectName("badgeOk")
            if calibration_status != "calibrated" and is_connected and not is_mock:
                self._note_label.setText("Cartesian phần cứng thật bị khóa khi chưa hiệu chuẩn.")
            else:
                self._note_label.setText("Số liệu vị trí là ước tính theo lệnh (chưa có encoder).")
            self.setProperty("estop", "false")

        for widget in (self._conn_badge, self._arm_badge, self._calib_badge, self._estop_badge, self):
            widget.style().unpolish(widget)
            widget.style().polish(widget)
