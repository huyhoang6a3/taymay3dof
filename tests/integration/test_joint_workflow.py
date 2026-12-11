import shutil
from pathlib import Path

import pytest

from src.configuration.config_manager import ConfigManager, DEFAULT_PROFILE_NAME
from src.configuration.preset_manager import PresetManager
from src.control.gripper_controller import GripperController
from src.control.joint_controller import JointController
from src.domain.robot_model import RobotModel
from src.domain.robot_state import ControlMode, RobotState
from src.hardware.mock_hardware import MockHardware
from src.utils.exceptions import (
    EmergencyStopActiveError,
    JointLimitError,
    SafetyViolationError,
    ValidationError,
)


def _setup_env(project_root: Path, tmp_path: Path) -> tuple[ConfigManager, PresetManager, RobotModel, RobotState]:
    workspace = tmp_path / "joint_ws"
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

    cfg = ConfigManager(project_root=workspace)
    presets = PresetManager(presets_dir=cfg.presets_dir)
    profile = cfg.get_active_profile()
    model = RobotModel(profile)
    state = RobotState(
        estimated_joints=dict(model.home_angles),
        active_profile_name=model.profile_name,
        is_calibrated=model.is_calibrated,
    )
    return cfg, presets, model, state


def test_joint_controller_offline_limits_home_and_presets(project_root: Path, tmp_path: Path) -> None:
    cfg, presets, model, state = _setup_env(project_root, tmp_path)
    hw = MockHardware(servo_pulse_mode=True)
    ctrl = JointController(model, state, hw)

    res_single = ctrl.move_joint("base", 25.0)
    assert res_single.sent_to_hardware is False
    assert state.estimated_joints["base"] == pytest.approx(25.0)
    assert state.mode == ControlMode.JOINT

    res_jog = ctrl.jog_joint("base", -10.0)
    assert res_jog.target_angles["base"] == pytest.approx(15.0)
    assert state.estimated_joints["base"] == pytest.approx(15.0)

    with pytest.raises(JointLimitError):
        ctrl.move_joint("base", 120.0)

    with pytest.raises(JointLimitError):
        ctrl.move_joints({"shoulder": 130.0, "elbow": 40.0})

    with pytest.raises(SafetyViolationError):
        ctrl.move_to_home(confirmed=False)

    home_res = ctrl.move_to_home(confirmed=True)
    assert home_res.target_angles == model.home_angles
    assert state.estimated_joints == model.home_angles

    preset = presets.create_preset(
        model.profile,
        "PickReady",
        {"base": -30.0, "shoulder": 70.0, "elbow": 110.0, "gripper": 50.0},
    )
    preset_res = ctrl.execute_preset(preset)
    assert preset_res.source == "PRESET"
    assert state.estimated_joints["base"] == pytest.approx(-30.0)
    assert state.estimated_joints["elbow"] == pytest.approx(110.0)

    other_profile = cfg.create_profile("OtherProfile")
    foreign_preset = presets.create_preset(
        other_profile,
        "ForeignPose",
        {"base": 10.0, "shoulder": 80.0, "elbow": 95.0, "gripper": 40.0},
    )
    with pytest.raises(ValidationError):
        ctrl.execute_preset(foreign_preset)


def test_joint_controller_hardware_arming_and_estop(project_root: Path, tmp_path: Path) -> None:
    _, _, model, state = _setup_env(project_root, tmp_path)
    hw = MockHardware(servo_pulse_mode=True)
    ctrl = JointController(model, state, hw)

    hw.connect()
    with pytest.raises(SafetyViolationError):
        ctrl.move_joint("base", 0.0)

    hw.arm()
    res = ctrl.move_joints({"base": 0.0, "shoulder": 80.0, "elbow": 100.0})
    assert res.sent_to_hardware is True
    assert hw.joint_angles_deg["base"] == pytest.approx(90.0)
    assert hw.servo_pulses_us[0] == 1500
    assert state.estimated_joints["base"] == pytest.approx(0.0)

    hw.emergency_stop()
    with pytest.raises(EmergencyStopActiveError):
        ctrl.move_joint("base", 10.0)


def test_gripper_controller_independence(project_root: Path, tmp_path: Path) -> None:
    _, _, model, state = _setup_env(project_root, tmp_path)
    state.requested_cartesian = (180.0, 20.0, 120.0)
    state.estimated_cartesian = (180.0, 20.0, 120.0)
    before_kinematics = {
        k: state.estimated_joints[k] for k in ("base", "shoulder", "elbow")
    }

    hw = MockHardware()
    gripper = GripperController(model, state, hw)

    open_res = gripper.open_gripper()
    assert open_res.angle_deg == pytest.approx(model.profile.gripper.open_angle_deg)
    assert state.estimated_joints["gripper"] == pytest.approx(model.profile.gripper.open_angle_deg)

    close_res = gripper.close_gripper()
    assert close_res.angle_deg == pytest.approx(model.profile.gripper.close_angle_deg)
    assert state.estimated_joints["gripper"] == pytest.approx(model.profile.gripper.close_angle_deg)

    for k, val in before_kinematics.items():
        assert state.estimated_joints[k] == pytest.approx(val)
    assert state.requested_cartesian == (180.0, 20.0, 120.0)
    assert state.estimated_cartesian == (180.0, 20.0, 120.0)

    with pytest.raises(JointLimitError):
        gripper.set_angle(5.0)
    with pytest.raises(JointLimitError):
        gripper.set_angle(85.0)

    hw.connect()
    with pytest.raises(SafetyViolationError):
        gripper.open_gripper()
    hw.arm()
    hw_res = gripper.set_angle(45.0)
    assert hw_res.sent_to_hardware is True
    assert hw.joint_angles_deg["gripper"] == pytest.approx(45.0)
