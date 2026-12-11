from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QDoubleSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)


class JointSliderWidget(QFrame):
    value_committed = Signal(str, float)
    step_requested = Signal(str, float)

    def __init__(
        self,
        joint_name: str,
        display_name: str,
        min_angle: float = -90.0,
        max_angle: float = 90.0,
        step_deg: float = 5.0,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._joint_name = joint_name
        self._display_name = display_name
        self._min_angle = float(min_angle)
        self._max_angle = float(max_angle)
        self._step_deg = float(step_deg)
        self._scale = 10.0
        self._updating = False

        self.setFrameShape(QFrame.Shape.StyledPanel)

        root = QVBoxLayout(self)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(4)

        top_row = QHBoxLayout()
        self._title_label = QLabel(display_name)
        self._title_label.setStyleSheet("font-weight: bold;")
        self._range_label = QLabel(f"[{self._min_angle:.1f}° .. {self._max_angle:.1f}°]")
        self._state_label = QLabel("Lệnh: -- | Ước tính: --")
        top_row.addWidget(self._title_label)
        top_row.addWidget(self._range_label)
        top_row.addStretch(1)
        top_row.addWidget(self._state_label)
        root.addLayout(top_row)

        ctrl_row = QHBoxLayout()
        self._minus_btn = QPushButton("-")
        self._minus_btn.setFixedWidth(34)
        self._minus_btn.clicked.connect(lambda: self.step_requested.emit(self._joint_name, -self._step_deg))

        self._slider = QSlider(Qt.Orientation.Horizontal)
        self._slider.valueChanged.connect(self._on_slider_changed)
        self._slider.sliderReleased.connect(self._on_slider_released)

        self._plus_btn = QPushButton("+")
        self._plus_btn.setFixedWidth(34)
        self._plus_btn.clicked.connect(lambda: self.step_requested.emit(self._joint_name, self._step_deg))

        self._spin = QDoubleSpinBox()
        self._spin.setDecimals(1)
        self._spin.setSingleStep(1.0)
        self._spin.setSuffix(" °")
        self._spin.setFixedWidth(95)
        self._spin.valueChanged.connect(self._on_spin_changed)

        self._apply_btn = QPushButton("Đặt")
        self._apply_btn.setFixedWidth(56)
        self._apply_btn.clicked.connect(lambda: self.value_committed.emit(self._joint_name, float(self._spin.value())))

        ctrl_row.addWidget(self._minus_btn)
        ctrl_row.addWidget(self._slider, 1)
        ctrl_row.addWidget(self._plus_btn)
        ctrl_row.addWidget(self._spin)
        ctrl_row.addWidget(self._apply_btn)
        root.addLayout(ctrl_row)

        self.set_limits(min_angle, max_angle)

    @property
    def joint_name(self) -> str:
        return self._joint_name

    def set_step_deg(self, step_deg: float) -> None:
        self._step_deg = float(step_deg)
        self._minus_btn.setToolTip(f"Giảm {self._step_deg:.1f}°")
        self._plus_btn.setToolTip(f"Tăng {self._step_deg:.1f}°")

    def set_limits(self, min_angle: float, max_angle: float) -> None:
        self._min_angle = float(min_angle)
        self._max_angle = float(max_angle)
        self._updating = True
        try:
            self._slider.setMinimum(int(round(self._min_angle * self._scale)))
            self._slider.setMaximum(int(round(self._max_angle * self._scale)))
            self._spin.setRange(self._min_angle, self._max_angle)
            self._range_label.setText(f"[{self._min_angle:.1f}° .. {self._max_angle:.1f}°]")
        finally:
            self._updating = False

    def set_value(
        self,
        angle_deg: float,
        commanded_deg: float | None = None,
        estimated_deg: float | None = None,
    ) -> None:
        self._updating = True
        try:
            clamped = max(self._min_angle, min(self._max_angle, float(angle_deg)))
            self._spin.setValue(clamped)
            self._slider.setValue(int(round(clamped * self._scale)))
        finally:
            self._updating = False
        self.update_readout(commanded_deg=commanded_deg, estimated_deg=estimated_deg)

    def update_readout(
        self,
        commanded_deg: float | None,
        estimated_deg: float | None,
    ) -> None:
        cmd_str = f"{commanded_deg:.1f}°" if commanded_deg is not None else "--"
        est_str = f"{estimated_deg:.1f}°" if estimated_deg is not None else "--"
        self._state_label.setText(f"Lệnh: {cmd_str} | Ước tính: {est_str}")

    def current_value(self) -> float:
        return float(self._spin.value())

    def _on_slider_changed(self, raw_val: int) -> None:
        if self._updating:
            return
        self._updating = True
        try:
            self._spin.setValue(raw_val / self._scale)
        finally:
            self._updating = False

    def _on_slider_released(self) -> None:
        if self._updating:
            return
        self.value_committed.emit(self._joint_name, float(self._spin.value()))

    def _on_spin_changed(self, value: float) -> None:
        if self._updating:
            return
        self._updating = True
        try:
            self._slider.setValue(int(round(value * self._scale)))
        finally:
            self._updating = False
