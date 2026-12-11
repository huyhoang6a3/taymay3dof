import ast
import shutil
from pathlib import Path

import pytest

from app.application import RobotApplication
from src.configuration.config_manager import DEFAULT_PROFILE_NAME
from src.hardware.mock_hardware import MockHardware
from src.utils.exceptions import SafetyViolationError


def _create_workspace(project_root: Path, tmp_path: Path) -> Path:
    workspace = tmp_path / "profile_ws"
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


def test_profile_switching_locked_while_moving_and_rebuilds_atomically(
    project_root: Path,
    tmp_path: Path,
) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    mock_hw = MockHardware()

    with RobotApplication(project_root=workspace, hardware=mock_hw) as app:
        ctrl = app.controller
        profile_events: list[str] = []
        state_events: list[str] = []
        ctrl.subscribe_profile_changed(lambda m: profile_events.append(m.profile_name))
        ctrl.subscribe_state_changed(lambda s: state_events.append(s.active_profile_name))

        base_xyz = ctrl.fk.compute_tcp({"base": 0.0, "shoulder": 90.0, "elbow": 90.0})

        custom = ctrl.config_manager.create_profile("EEZYbotARM_Mk2_LongArm")
        custom.geometry.link1_length_mm = 160.0
        custom.joints["base"].min_angle_deg = -45.0
        custom.joints["base"].max_angle_deg = 45.0
        custom.servos["base"].min_angle_deg = 45.0
        custom.servos["base"].max_angle_deg = 135.0
        ctrl.config_manager.save_profile(custom)

        ctrl.joint_controller.move_joint("base", -75.0)
        assert ctrl.robot_state.estimated_joints["base"] == pytest.approx(-75.0)

        ctrl.robot_state.is_moving = True
        with pytest.raises(SafetyViolationError):
            ctrl.switch_profile("EEZYbotARM_Mk2_LongArm")
        with pytest.raises(SafetyViolationError):
            ctrl.apply_profile(custom)
        with pytest.raises(SafetyViolationError):
            ctrl.restore_default_profile()
        with pytest.raises(SafetyViolationError):
            ctrl.restore_backup_profile()
        ctrl.robot_state.is_moving = False

        rebuilt_model = ctrl.switch_profile("EEZYbotARM_Mk2_LongArm")
        assert rebuilt_model.profile_name == "EEZYbotARM_Mk2_LongArm"
        assert ctrl.robot_model.geometry.link1_length_mm == 160.0
        assert ctrl.fk.robot_model is ctrl.robot_model
        assert ctrl.ik.robot_model is ctrl.robot_model
        assert ctrl.workspace.robot_model is ctrl.robot_model
        assert ctrl.interpolator.robot_model is ctrl.robot_model
        assert ctrl.motion_validator.robot_model is ctrl.robot_model
        assert ctrl.joint_controller.robot_model is ctrl.robot_model
        assert ctrl.gripper_controller.robot_model is ctrl.robot_model
        assert ctrl.cartesian_controller.robot_model is ctrl.robot_model

        new_xyz = ctrl.fk.compute_tcp({"base": 0.0, "shoulder": 90.0, "elbow": 90.0})
        assert new_xyz[2] == pytest.approx(base_xyz[2] + 25.0)
        assert ctrl.robot_state.active_profile_name == "EEZYbotARM_Mk2_LongArm"
        assert ctrl.robot_state.estimated_joints["base"] == pytest.approx(
            rebuilt_model.home_angles["base"]
        )
        assert profile_events == ["EEZYbotARM_Mk2_LongArm"]
        assert "EEZYbotARM_Mk2_LongArm" in state_events

        restored = ctrl.restore_default_profile()
        assert restored.profile_name == DEFAULT_PROFILE_NAME
        assert ctrl.robot_model.geometry.link1_length_mm == 135.0
        assert profile_events[-1] == DEFAULT_PROFILE_NAME


def test_disconnect_clears_motion_and_disarms(
    project_root: Path,
    tmp_path: Path,
) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    mock_hw = MockHardware()

    with RobotApplication(project_root=workspace, hardware=mock_hw) as app:
        ctrl = app.controller
        assert ctrl.connect(use_mock=True) is True
        ctrl.arm()
        assert ctrl.robot_state.is_armed is True

        ctrl.robot_state.is_moving = True
        ctrl.disconnect()
        assert ctrl.hardware.is_connected() is False
        assert ctrl.hardware.is_armed() is False
        assert ctrl.robot_state.is_armed is False
        assert ctrl.robot_state.is_moving is False


def test_control_and_app_dependency_boundaries(project_root: Path) -> None:
    forbidden_roots = {"PySide6", "serial", "gui", "pyvista", "pyvistaqt"}
    checked_dirs = [
        project_root / "src" / "control",
        project_root / "app",
    ]
    for folder in checked_dirs:
        for file_path in sorted(folder.rglob("*.py")):
            tree = ast.parse(file_path.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        top_pkg = alias.name.split(".")[0]
                        assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"
                elif isinstance(node, ast.ImportFrom) and node.module:
                    top_pkg = node.module.split(".")[0]
                    assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"
