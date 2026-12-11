from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from src.utils.logger import EventBusLogHandler, LogRecordEvent


class _LogSignalBridge(QObject):
    log_received = Signal(object)


class LogsPanel(QWidget):
    def __init__(
        self,
        event_handler: EventBusLogHandler | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._event_handler = event_handler
        self._events: list[LogRecordEvent] = []
        self._bridge = _LogSignalBridge(self)
        self._bridge.log_received.connect(self._append_event)

        root = QVBoxLayout(self)
        root.setSpacing(8)

        bar = QHBoxLayout()
        bar.addWidget(QLabel("Mức lọc nhật ký:"))
        self._level_combo = QComboBox()
        self._level_combo.addItems(["Tất cả", "DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"])
        self._level_combo.currentTextChanged.connect(self._rerender)
        bar.addWidget(self._level_combo)

        bar.addStretch(1)
        self._clear_btn = QPushButton("Xóa nhật ký hiển thị")
        self._clear_btn.clicked.connect(self.clear_logs)
        bar.addWidget(self._clear_btn)
        root.addLayout(bar)

        self._text = QPlainTextEdit()
        self._text.setReadOnly(True)
        self._text.setMaximumBlockCount(1000)
        root.addWidget(self._text, 1)

        if self._event_handler is not None:
            for existing in self._event_handler.get_recent_events():
                self._events.append(existing)
            self._rerender()
            self._event_handler.subscribe(self._on_bus_event)

    def _on_bus_event(self, event: LogRecordEvent) -> None:
        self._bridge.log_received.emit(event)

    def _append_event(self, event: LogRecordEvent) -> None:
        self._events.append(event)
        if len(self._events) > 1000:
            self._events = self._events[-1000:]
        if self._matches_filter(event):
            self._text.appendPlainText(self._format_event(event))

    def _matches_filter(self, event: LogRecordEvent) -> bool:
        selected = self._level_combo.currentText()
        if selected == "Tất cả":
            return True
        return event.level == selected

    def _format_event(self, event: LogRecordEvent) -> str:
        return f"[{event.timestamp}] [{event.level}] {event.logger_name}: {event.message}"

    def _rerender(self) -> None:
        lines = [self._format_event(ev) for ev in self._events if self._matches_filter(ev)]
        self._text.setPlainText("\n".join(lines))

    def clear_logs(self) -> None:
        self._events.clear()
        self._text.clear()

    def detach(self) -> None:
        if self._event_handler is not None:
            self._event_handler.unsubscribe(self._on_bus_event)
