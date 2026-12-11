import json
import shutil
import threading
import time
from pathlib import Path

import pytest

from app.application import RobotApplication
from src.configuration.config_manager import DEFAULT_PROFILE_NAME
from src.control.calibration_service import REQUIRED_CALIBRATION_CHECKS
from src.domain.robot_state import ControlMode
from src.hardware.hardware_interface import CommandStatus
from src.hardware.mock_hardware import MockHardware
from src.hardware.protocol import decode_command
from src.hardware.serial_hardware import SerialHardware
from src.hardware.serial_manager import SerialManager
from src.utils.exceptions import (
    EmergencyStopActiveError,
    SafetyViolationError,
    SingularityError,
    UnreachableTargetError,
    ValidationError,
)


class _FakeSerialPort:
    def __init__(self) -> None:
        self.is_open = True
        self.written_commands: list[dict] = []
        self._rx_queue: list[bytes] = []

    def write(self, data: bytes) -> int:
        cmd = decode_command(data)
        self.written_commands.append(cmd)
        status = "STOPPED" if cmd["command"] == "STOP" else "COMPLETED"
        reply = (
            json.dumps(
                {
                    "id": cmd["id"],
                    "status": status,
                    "message": f"{cmd['command']} ok",
                },
                separators=(",", ":"),
            ).encode("utf-8")
            + b"\n"
        )
        self._rx_queue.append(reply)
        return len(data)

    def flush(self) -> None:
        return None

    def readline(self) -> bytes:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        return b""

    def close(self) -> None:
        self.is_open = False


def _create_workspace(project_root: Path, tmp_path: Path) -> Path:
    workspace = tmp_path / "cart_ws"
    (workspace / "configs" / "profiles").mkdir(parents=True, exist_ok=True)
    (workspace / "data" / "presets").mkdir(parents=True, exist_ok=True)
    (workspace / "data" / "logs").mkdir(parents=True, exist_ok=True)

    shutil.copyfile(
        project_root / "configs" / "app_config.json",
        workspace / "configs" / "app_config.json",
    )
    shutil.copyfile(
        project_root / "configs" / "config_schema.json",
        workspace / "configs" / "config_schema.json",
    )
    shutil.copyfile(
        project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
        workspace / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
    )
    return workspace


def test_robot_application_safe_startup_and_cartesian_preview_offline(
    project_root: Path,
    tmp_path: Path,
) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    mock_hw = MockHardware()

    with RobotApplication(project_root=workspace, hardware=mock_hw) as app:
        ctrl = app.controller
        assert ctrl.hardware.is_connected() is False
        assert ctrl.hardware.is_armed() is False
        assert ctrl.robot_state.is_armed is False
        assert ctrl.robot_state.is_moving is False
        assert mock_hw.command_history == []

        reachable_xyz = ctrl.fk.compute_tcp(
            {"base": 15.0, "shoulder": 80.0, "elbow": 100.0}
        )
        preview = ctrl.cartesian_controller.preview_move(reachable_xyz, speed_scale=0.5)
        assert preview.valid is True
        assert preview.ik_solution is not None
        assert preview.trajectory is not None
        assert preview.position_error_mm is not None
        assert preview.position_error_mm < 0.5
        assert mock_hw.command_history == []

        bad_preview = ctrl.cartesian_controller.preview_move((900.0, 0.0, 200.0))
        assert bad_preview.valid is False
        assert bad_preview.trajectory is None

        move_res = ctrl.cartesian_controller.move_to(
            reachable_xyz,
            speed_scale=0.5,
            send_to_hardware=False,
        )
        assert move_res.sent_to_hardware is False
        assert ctrl.robot_state.mode == ControlMode.CARTESIAN
        assert ctrl.robot_state.requested_cartesian == pytest.approx(reachable_xyz)
        assert ctrl.robot_state.estimated_cartesian == pytest.approx(
            move_res.preview.estimated_final_xyz_mm
        )

        jog_res = ctrl.cartesian_controller.jog("z", -10.0, send_to_hardware=False)
        assert jog_res.preview.valid is True
        assert ctrl.robot_state.estimated_cartesian[2] == pytest.approx(
            reachable_xyz[2] - 10.0,
            abs=0.5,
        )

        with pytest.raises(ValidationError):
            ctrl.cartesian_controller.jog("w", 5.0)
        with pytest.raises(UnreachableTargetError):
            ctrl.cartesian_controller.move_to((900.0, 0.0, 200.0))
        with pytest.raises(SingularityError):
            ctrl.cartesian_controller.move_to((0.0, 0.0, 200.0))


def test_real_hardware_cartesian_blocked_until_calibrated(
    project_root: Path,
    tmp_path: Path,
) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    fake_stream = _FakeSerialPort()
    serial_mgr = SerialManager(serial_factory=lambda **kw: fake_stream)
    serial_hw = SerialHardware(serial_manager=serial_mgr)

    with RobotApplication(
        project_root=workspace,
        serial_hardware=serial_hw,
    ) as app:
        ctrl = app.controller
        target_xyz = ctrl.fk.compute_tcp(
            {"base": 10.0, "shoulder": 85.0, "elbow": 105.0}
        )

        assert ctrl.connect(port="COM5") is True
        assert ctrl.hardware.get_status().is_mock is False
        assert ctrl.hardware.is_armed() is False

        with pytest.raises(SafetyViolationError):
            ctrl.cartesian_controller.move_to(target_xyz, send_to_hardware=True)

        ctrl.arm()
        with pytest.raises(SafetyViolationError):
            ctrl.cartesian_controller.move_to(target_xyz, send_to_hardware=True)
        assert fake_stream.written_commands == []

        calibrated_profile = ctrl.calibration_service.mark_calibrated(
            ctrl.robot_model.profile,
            {key: True for key in REQUIRED_CALIBRATION_CHECKS},
        )
        ctrl.apply_profile(calibrated_profile)
        assert ctrl.robot_model.cartesian_hardware_allowed is True

        res = ctrl.cartesian_controller.move_to(target_xyz, send_to_hardware=True)
        assert res.sent_to_hardware is True
        assert res.hardware_responses[0].status == CommandStatus.COMPLETED
        assert len(fake_stream.written_commands) == 1
        assert fake_stream.written_commands[0]["source"] == "CARTESIAN"


def test_cartesian_mock_hardware_and_priority_estop(
    project_root: Path,
    tmp_path: Path,
) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    mock_hw = MockHardware(response_delay_s=0.35, servo_pulse_mode=True)

    with RobotApplication(project_root=workspace, hardware=mock_hw) as app:
        ctrl = app.controller
        target_xyz = ctrl.fk.compute_tcp(
            {"base": -20.0, "shoulder": 75.0, "elbow": 110.0}
        )

        assert ctrl.connect(use_mock=True) is True
        ctrl.arm()

        results = []

        def run_move() -> None:
            results.append(
                ctrl.cartesian_controller.move_to(target_xyz, send_to_hardware=True)
            )

        thread = threading.Thread(target=run_move)
        thread.start()
        time.sleep(0.05)

        stop_resp = ctrl.emergency_stop()
        thread.join(timeout=1.0)

        assert stop_resp.status == CommandStatus.STOPPED
        assert len(results) == 1
        assert results[0].hardware_responses[0].status == CommandStatus.STOPPED
        assert ctrl.robot_state.is_estopped is True
        assert ctrl.robot_state.is_armed is False
        assert ctrl.robot_state.is_moving is False

        with pytest.raises(EmergencyStopActiveError):
            ctrl.cartesian_controller.move_to(target_xyz, send_to_hardware=True)

        ctrl.clear_emergency_stop()
        assert ctrl.robot_state.is_estopped is False
        assert ctrl.robot_state.is_armed is False
