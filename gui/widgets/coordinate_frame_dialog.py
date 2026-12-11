from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QFrame,
    QLabel,
    QVBoxLayout,
    QWidget,
)

from src.domain.robot_model import RobotModel


class CoordinateFrameDialog(QDialog):
    def __init__(
        self,
        robot_model: RobotModel,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Hệ trục tọa độ chuẩn & Quy ước góc (EEZYbotARM Mk2)")
        self.setMinimumSize(560, 440)

        layout = QVBoxLayout(self)
        layout.setSpacing(10)

        frame = robot_model.profile.coordinate_frame
        geom = robot_model.geometry
        tcp = geom.tcp_offset_mm

        intro = QLabel(
            "Vui lòng kiểm tra hệ trục tọa độ gốc trước khi gửi lệnh điều khiển Descartes (X, Y, Z):"
        )
        intro.setWordWrap(True)
        intro.setStyleSheet("font-weight: bold;")
        layout.addWidget(intro)

        card = QFrame()
        card.setFrameShape(QFrame.Shape.StyledPanel)
        card_layout = QVBoxLayout(card)

        handed = "Hệ tọa độ thuận tay phải (Right-handed)" if frame.right_handed else "Hệ tọa độ tay trái"
        details = QLabel(
            f"<b>Gốc tọa độ (O):</b> {frame.origin_description}<br>"
            f"<b>Trục +X (Đỏ):</b> {frame.x_axis}<br>"
            f"<b>Trục +Y (Xanh lá):</b> {frame.y_axis}<br>"
            f"<b>Trục +Z (Xanh dương):</b> {frame.z_axis}<br>"
            f"<b>Quy ước:</b> {handed} | Đơn vị dài: {frame.length_unit} | Đơn vị góc: {frame.angle_unit}<br>"
            f"<b>Hướng Base 0°:</b> {frame.base_zero_direction}"
        )
        details.setWordWrap(True)
        card_layout.addWidget(details)
        layout.addWidget(card)

        diagram = QLabel(
            "<pre style='font-family: Consolas, monospace; color: #93C5FD;'>"
            "          +Z (Lên trên)\n"
            "           |\n"
            "           |   +Y (Sang trái khi nhìn theo +X)\n"
            "           |  /\n"
            "           | /\n"
            "           O ---------> +X (Phía trước khi Base = 0°)\n"
            "</pre>"
        )
        layout.addWidget(diagram)

        angles_note = QLabel(
            "<b>Quy ước góc khớp:</b><br>"
            "• <b>Base (đế xoay):</b> 0° hướng +X, quay dương theo chiều ngược kim đồng hồ nhìn từ +Z.<br>"
            "• <b>Shoulder (vai):</b> góc nâng thanh dẫn động chính (Link 1) so với mặt phẳng ngang.<br>"
            "• <b>Elbow (khuỷu):</b> góc điều khiển cẳng tay (Link 2) thông qua cơ cấu liên kết song song ABB IRB460.<br>"
            "• <b>Gripper (đầu kẹp):</b> bậc tự do độc lập, không ảnh hưởng vị trí XYZ của cổ tay.<br><br>"
            f"<b>Độ lệch công cụ (TCP offset):</b> X={tcp[0]:.1f} mm, Y={tcp[1]:.1f} mm, Z={tcp[2]:.1f} mm "
            f"(độ cao đế {geom.base_height_mm:.1f} mm, Link1={geom.link1_length_mm:.1f} mm, Link2={geom.link2_length_mm:.1f} mm)."
        )
        angles_note.setWordWrap(True)
        layout.addWidget(angles_note)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.button(QDialogButtonBox.StandardButton.Close).setText("Đóng")
        buttons.rejected.connect(self.reject)
        buttons.accepted.connect(self.accept)
        layout.addWidget(buttons)
