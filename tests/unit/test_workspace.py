import copy
import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import ForwardKinematics
from src.kinematics.workspace import WorkspaceAnalyzer, WorkspaceSummary
from src.utils.exceptions import ValidationError


def _load_default_model(project_root: Path) -> RobotModel:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    return RobotModel(validator.validate_profile(raw))


def test_workspace_sampling_bounds_and_constraints(project_root: Path) -> None:
    model = _load_default_model(project_root)
    fk = ForwardKinematics(model)
    analyzer = WorkspaceAnalyzer(model, fk=fk)

    summary = analyzer.sample_workspace(step_deg=30.0)
    assert isinstance(summary, WorkspaceSummary)
    assert len(summary.sample_points) > 0
    assert summary.min_radius_mm <= summary.max_radius_mm
    assert summary.max_radius_mm <= model.geometry.max_planar_reach_mm + 1e-6

    xs = [pt.x_mm for pt in summary.sample_points]
    ys = [pt.y_mm for pt in summary.sample_points]
    zs = [pt.z_mm for pt in summary.sample_points]
    assert summary.x_range_mm == pytest.approx((min(xs), max(xs)))
    assert summary.y_range_mm == pytest.approx((min(ys), max(ys)))
    assert summary.z_range_mm == pytest.approx((min(zs), max(zs)))

    for pt in summary.sample_points:
        assert model.constraints.is_within_limits(pt.joint_angles_deg)
        assert analyzer.is_roughly_reachable(pt.xyz_mm) is True


def test_workspace_rough_reachability_and_geometry_sensitivity(project_root: Path) -> None:
    model = _load_default_model(project_root)
    analyzer = WorkspaceAnalyzer(model)

    assert analyzer.is_roughly_reachable((227.0, 0.0, 215.0)) is True
    assert analyzer.is_roughly_reachable((550.0, 0.0, 200.0)) is False
    assert analyzer.is_roughly_reachable((-250.0, 0.0, 200.0)) is False
    assert analyzer.is_roughly_reachable((0.0, 0.0, 200.0)) is False

    profile_longer = copy.deepcopy(model.profile)
    profile_longer.geometry.link1_length_mm = 180.0
    profile_longer.geometry.link2_length_mm = 180.0
    longer_analyzer = WorkspaceAnalyzer(RobotModel(profile_longer))
    summary_default = analyzer.sample_workspace(step_deg=45.0)
    summary_longer = longer_analyzer.sample_workspace(step_deg=45.0)
    assert summary_longer.max_radius_mm > summary_default.max_radius_mm

    with pytest.raises(ValidationError):
        analyzer.sample_workspace(step_deg=0.0)

    with pytest.raises(ValidationError):
        analyzer.is_roughly_reachable((float("inf"), 0.0, 100.0))
