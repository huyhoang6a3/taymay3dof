import shutil
from pathlib import Path

import pytest

from src.configuration.config_manager import ConfigManager, DEFAULT_PROFILE_NAME
from src.control.calibration_service import (
    CalibrationService,
    REQUIRED_CALIBRATION_CHECKS,
)
from src.hardware.mock_hardware import MockHardware
from src.utils.exceptions import (
    EmergencyStopActiveError,
    SafetyViolationError,
    ValidationError,
)


def _create_temp_config_manager(project_root: Path, tmp_path: Path) -> ConfigManager:
    workspace = tmp_path / "calib_ws"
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
    return ConfigManager(project_root=workspace)


def test_servo_pulse_safety_guards_and_bounds(project_root: Path, tmp_path: Path) -> None:
    cfg = _create_temp_config_manager(project_root, tmp_path)
    hw = MockHardware()
    service = CalibrationService(cfg, hw)

    with pytest.raises(SafetyViolationError):
        service.test_servo_pulse(0, 1500)

    assert hw.connect() is True
    with pytest.raises(SafetyViolationError):
        service.test_servo_pulse(0, 1500)

    hw.arm()
    with pytest.raises(ValidationError):
        service.test_servo_pulse(0, 499)
    with pytest.raises(ValidationError):
        service.test_servo_pulse(0, 2501)
    with pytest.raises(ValidationError):
        service.test_servo_pulse(16, 1500)
    with pytest.raises(ValidationError):
        service.test_servo_pulse(True, 1500)

    resp = service.test_servo_pulse(0, 1520)
    assert resp.payload["pulse_us"] == 1520
    assert hw.servo_pulses_us[0] == 1520

    hw.emergency_stop()
    with pytest.raises(EmergencyStopActiveError):
        service.test_servo_pulse(0, 1500)


def test_calibration_updates_verification_and_save(project_root: Path, tmp_path: Path) -> None:
    cfg = _create_temp_config_manager(project_root, tmp_path)
    hw = MockHardware()
    hw.connect()
    hw.arm()
    service = CalibrationService(cfg, hw)

    profile = cfg.create_profile("EEZYbotARM_Mk2_CalibTest")
    assert profile.calibration_status == "provisional"

    with pytest.raises(ValidationError):
        service.update_servo_calibration(
            profile,
            "base",
            min_pulse_us=2000,
            max_pulse_us=1000,
        )

    step1 = service.update_servo_calibration(
        profile,
        "base",
        min_pulse_us=620,
        max_pulse_us=2380,
        neutral_pulse_us=1510,
        sync_hardware=True,
    )
    assert step1.calibration_status == "in_progress"
    assert step1.servos["base"].neutral_pulse_us == 1510

    step2 = service.update_joint_calibration(
        step1,
        "shoulder",
        min_angle_deg=25.0,
        max_angle_deg=130.0,
        home_angle_deg=85.0,
    )
    assert step2.calibration_status == "in_progress"
    assert step2.joints["shoulder"].home_angle_deg == 85.0

    with pytest.raises(ValidationError):
        service.update_geometry(step2, link1_length_mm=-10.0)

    step3 = service.update_geometry(
        step2,
        link1_length_mm=136.0,
        tcp_offset_mm=[42.0, 0.0, -12.0],
    )
    assert step3.geometry.link1_length_mm == 136.0
    assert step3.geometry.tcp_offset_mm == [42.0, 0.0, -12.0]

    with pytest.raises(ValidationError):
        service.mark_calibrated(step3, {"geometry_verified": True})

    incomplete_checks = {key: True for key in REQUIRED_CALIBRATION_CHECKS}
    incomplete_checks["servo_pulses_verified"] = False
    with pytest.raises(SafetyViolationError):
        service.mark_calibrated(step3, incomplete_checks)

    calibrated = service.mark_calibrated(
        step3,
        {key: True for key in REQUIRED_CALIBRATION_CHECKS},
    )
    assert calibrated.calibration_status == "calibrated"

    saved_path = service.save_to_profile(calibrated, apply_active=True)
    assert saved_path.is_file()
    reloaded = cfg.get_active_profile()
    assert reloaded.calibration_status == "calibrated"
    assert reloaded.geometry.link1_length_mm == 136.0

    with pytest.raises(SafetyViolationError):
        service.save_to_profile(calibrated, robot_is_moving=True)
