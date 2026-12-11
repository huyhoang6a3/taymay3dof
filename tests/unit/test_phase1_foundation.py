import ast
import inspect
import logging
from pathlib import Path

import pytest

from app.main import get_project_root, main, run_self_check
from src.hardware.hardware_interface import (
    CommandStatus,
    ConnectionState,
    HardwareInterface,
    HardwareResponse,
    HardwareStatusSnapshot,
)
from src.utils.exceptions import (
    CommandTimeoutError,
    CommunicationError,
    ConfigurationError,
    EmergencyStopActiveError,
    HardwareError,
    JointLimitError,
    KinematicsError,
    MotionError,
    RobotAppError,
    SafetyViolationError,
    SingularityError,
    UnreachableTargetError,
    ValidationError,
)
from src.utils.logger import EventBusLogHandler, LogRecordEvent, close_logging, setup_logging


def test_exception_hierarchy() -> None:
    expected_subclasses = [
        ConfigurationError,
        ValidationError,
        KinematicsError,
        UnreachableTargetError,
        SingularityError,
        JointLimitError,
        MotionError,
        SafetyViolationError,
        EmergencyStopActiveError,
        HardwareError,
        CommunicationError,
        CommandTimeoutError,
    ]
    for exc_cls in expected_subclasses:
        assert issubclass(exc_cls, RobotAppError)

    assert issubclass(UnreachableTargetError, KinematicsError)
    assert issubclass(SingularityError, KinematicsError)
    assert issubclass(EmergencyStopActiveError, SafetyViolationError)
    assert issubclass(CommunicationError, HardwareError)
    assert issubclass(CommandTimeoutError, CommunicationError)


def test_logger_setup_file_and_event_bus(tmp_log_dir: Path) -> None:
    logger, event_handler = setup_logging(
        log_dir=tmp_log_dir,
        logger_name="test_phase1_logger",
        level=logging.DEBUG,
        max_memory_records=3,
    )
    received: list[LogRecordEvent] = []

    def broken_subscriber(_event: LogRecordEvent) -> None:
        raise RuntimeError("subscriber failure should not break logging")

    def healthy_subscriber(event: LogRecordEvent) -> None:
        received.append(event)

    try:
        event_handler.subscribe(broken_subscriber)
        event_handler.subscribe(healthy_subscriber)

        logger.info("Thông điệp tiếng Việt 1")
        logger.warning("Thông điệp 2")
        logger.error("Thông điệp 3")
        logger.debug("Thông điệp 4")

        events = event_handler.get_recent_events()
        assert len(events) == 3
        assert events[0].message == "Thông điệp 2"
        assert events[-1].message == "Thông điệp 4"
        assert len(received) == 4

        event_handler.unsubscribe(healthy_subscriber)
        logger.info("Sau khi hủy đăng ký")
        assert len(received) == 4

        log_file = tmp_log_dir / "test_phase1_logger.log"
        assert log_file.is_file()
        content = log_file.read_text(encoding="utf-8")
        assert "Thông điệp tiếng Việt 1" in content

        event_handler.clear()
        assert event_handler.get_recent_events() == []
    finally:
        close_logging(logger)


def test_hardware_interface_contract() -> None:
    assert inspect.isabstract(HardwareInterface)
    with pytest.raises(TypeError):
        HardwareInterface()

    expected_methods = {
        "connect",
        "disconnect",
        "is_connected",
        "get_status",
        "arm",
        "disarm",
        "is_armed",
        "send_joint_targets",
        "send_servo_pulse",
        "emergency_stop",
        "clear_emergency_stop",
        "ping",
    }
    assert expected_methods.issubset(HardwareInterface.__abstractmethods__)

    response = HardwareResponse(command_id=1, status=CommandStatus.ACCEPTED, message="ok")
    assert response.payload == {}
    snapshot = HardwareStatusSnapshot(
        connection_state=ConnectionState.DISCONNECTED,
        port=None,
        is_mock=True,
        is_armed=False,
        is_estopped=False,
    )
    assert snapshot.last_error is None


def test_app_self_check_and_cli(project_root: Path) -> None:
    assert get_project_root() == project_root
    result = run_self_check(project_root)
    assert result["ok"] is True
    assert result["hardware_auto_connect"] is False
    assert result["auto_home_on_startup"] is False
    assert main(["--check"]) == 0


def test_phase1_dependency_boundaries(project_root: Path) -> None:
    forbidden_roots = {"PySide6", "serial", "gui", "pyvista", "pyvistaqt"}
    checked_files = [
        project_root / "src" / "utils" / "exceptions.py",
        project_root / "src" / "utils" / "logger.py",
        project_root / "src" / "hardware" / "hardware_interface.py",
    ]
    for file_path in checked_files:
        tree = ast.parse(file_path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top_pkg = alias.name.split(".")[0]
                    assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                top_pkg = node.module.split(".")[0]
                assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"
