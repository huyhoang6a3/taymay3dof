import ast
import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.configuration.models import CANONICAL_JOINTS, GeometryConfig, KINEMATIC_JOINTS
from src.domain.geometry import RobotGeometry
from src.domain.robot_model import RobotModel
from src.domain.robot_state import ControlMode, RobotState
from src.utils.exceptions import ValidationError


def _load_default_profile(project_root: Path):
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    return validator.validate_profile(raw)


def test_robot_geometry_from_config_and_validation() -> None:
    cfg = GeometryConfig()
    geom = RobotGeometry.from_config(cfg)
    assert geom.base_height_mm == 95.0
    assert geom.link1_length_mm == 135.0
    assert geom.link2_length_mm == 147.0
    assert geom.rear_lever_length_mm == 50.0
    assert geom.parallel_link_length_mm == 135.0
    assert geom.wrist_horizontal_offset_mm == 35.0
    assert geom.wrist_vertical_offset_mm == 0.0
    assert geom.tcp_offset_mm == (45.0, 0.0, -15.0)
    assert geom.shoulder_pivot_local() == (0.0, 0.0, 95.0)
    assert geom.max_planar_reach_mm == pytest.approx(362.0)
    assert geom.min_planar_reach_mm == pytest.approx(12.0)
    assert geom.to_config() == cfg

    with pytest.raises(ValidationError):
        RobotGeometry.from_config(GeometryConfig(link1_length_mm=0.0))

    with pytest.raises(ValidationError):
        RobotGeometry.from_config(GeometryConfig(tcp_offset_mm=[1.0, 2.0]))


def test_robot_model_calibration_status_and_canonical_joints(project_root: Path) -> None:
    profile = _load_default_profile(project_root)
    model = RobotModel(profile)
    assert model.is_calibrated is False
    assert model.is_provisional is True
    assert model.cartesian_hardware_allowed is False
    assert model.canonical_joints == CANONICAL_JOINTS
    assert model.kinematic_joints == KINEMATIC_JOINTS
    assert "gripper" not in model.kinematic_joints

    profile.calibration_status = "in_progress"
    model_progress = RobotModel(profile)
    assert model_progress.is_calibrated is False
    assert model_progress.is_provisional is False
    assert model_progress.cartesian_hardware_allowed is False

    profile.calibration_status = "calibrated"
    model_cal = RobotModel(profile)
    assert model_cal.is_calibrated is True
    assert model_cal.cartesian_hardware_allowed is True

    validated = model_cal.validate_joint_targets(model_cal.home_angles)
    assert validated == model_cal.home_angles


def test_robot_state_explicit_feedback_tracking() -> None:
    state = RobotState()
    assert state.requested_cartesian is None
    assert state.calculated_target_joints == {}
    assert state.commanded_joints == {}
    assert state.estimated_joints == {}
    assert state.estimated_cartesian is None
    assert state.measured_joints is None
    assert state.measured_cartesian is None
    assert state.has_position_feedback is False
    assert state.position_source_label == "estimated_from_command"
    assert state.is_moving is False
    assert state.is_armed is False
    assert state.is_estopped is False

    state.record_command(
        target_joints={"base": 10.0, "shoulder": 80.0, "elbow": 95.0, "gripper": 30.0},
        requested_cartesian=(150.0, 20.0, 120.0),
        mode=ControlMode.CARTESIAN,
    )
    state.update_estimated_state(
        estimated_joints={"base": 10.0, "shoulder": 80.0, "elbow": 95.0, "gripper": 30.0},
        estimated_cartesian=(150.0, 20.0, 120.0),
        is_moving=True,
    )
    assert state.has_position_feedback is False
    assert state.measured_joints is None
    assert state.measured_cartesian is None
    assert state.position_source_label == "estimated_from_command"
    assert state.is_moving is True

    snap = state.snapshot()
    snap.commanded_joints["base"] = 99.0
    assert state.commanded_joints["base"] == 10.0

    state.set_measured_feedback(
        measured_joints={"base": 9.8, "shoulder": 80.1, "elbow": 94.9, "gripper": 30.0},
        measured_cartesian=(149.5, 19.8, 120.2),
    )
    assert state.has_position_feedback is True
    assert state.position_source_label == "measured"


def test_phase2_3_dependency_boundaries(project_root: Path) -> None:
    forbidden_roots = {"PySide6", "serial", "gui", "pyvista", "pyvistaqt"}
    checked_dirs = [
        project_root / "src" / "configuration",
        project_root / "src" / "domain",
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
