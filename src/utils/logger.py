from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import threading
from typing import Callable


@dataclass(frozen=True)
class LogRecordEvent:
    timestamp: str
    level: str
    logger_name: str
    message: str


class EventBusLogHandler(logging.Handler):
    def __init__(self, max_records: int = 500) -> None:
        super().__init__()
        self._records: deque[LogRecordEvent] = deque(maxlen=max_records)
        self._subscribers: list[Callable[[LogRecordEvent], None]] = []
        self._lock = threading.RLock()

    def subscribe(self, callback: Callable[[LogRecordEvent], None]) -> None:
        with self._lock:
            if callback not in self._subscribers:
                self._subscribers.append(callback)

    def unsubscribe(self, callback: Callable[[LogRecordEvent], None]) -> None:
        with self._lock:
            if callback in self._subscribers:
                self._subscribers.remove(callback)

    def get_recent_events(self) -> list[LogRecordEvent]:
        with self._lock:
            return list(self._records)

    def clear(self) -> None:
        with self._lock:
            self._records.clear()

    def emit(self, record: logging.LogRecord) -> None:
        timestamp = datetime.fromtimestamp(record.created, tz=timezone.utc).isoformat()
        event = LogRecordEvent(
            timestamp=timestamp,
            level=record.levelname,
            logger_name=record.name,
            message=self.format(record),
        )
        with self._lock:
            self._records.append(event)
            subscribers = list(self._subscribers)
        for callback in subscribers:
            try:
                callback(event)
            except Exception:
                pass


def close_logging(logger: logging.Logger) -> None:
    handlers = list(logger.handlers)
    for handler in handlers:
        logger.removeHandler(handler)
        try:
            handler.flush()
        except Exception:
            pass
        try:
            handler.close()
        except Exception:
            pass


def setup_logging(
    log_dir: Path,
    logger_name: str = "eezybotarm",
    level: int = logging.INFO,
    max_bytes: int = 1_048_576,
    backup_count: int = 5,
    max_memory_records: int = 500,
) -> tuple[logging.Logger, EventBusLogHandler]:
    resolved_dir = Path(log_dir)
    resolved_dir.mkdir(parents=True, exist_ok=True)
    log_file = resolved_dir / f"{logger_name}.log"

    logger = logging.getLogger(logger_name)
    close_logging(logger)
    logger.setLevel(level)
    logger.propagate = False

    formatter = logging.Formatter(
        fmt="%(asctime)s | %(levelname)s | %(name)s | %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )

    file_handler = RotatingFileHandler(
        log_file,
        maxBytes=max_bytes,
        backupCount=backup_count,
        encoding="utf-8",
    )
    file_handler.setLevel(level)
    file_handler.setFormatter(formatter)

    stream_handler = logging.StreamHandler()
    stream_handler.setLevel(level)
    stream_handler.setFormatter(formatter)

    event_handler = EventBusLogHandler(max_records=max_memory_records)
    event_handler.setLevel(level)
    event_handler.setFormatter(logging.Formatter("%(message)s"))

    logger.addHandler(file_handler)
    logger.addHandler(stream_handler)
    logger.addHandler(event_handler)

    return logger, event_handler
