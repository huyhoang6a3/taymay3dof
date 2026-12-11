import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.domain.constraints import JointConstraints
from src.utils.exceptions import JointLimitError, ValidationError


def _load_default_constraints(project_root: Path) -> JointConstraints:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    profile = validator.validate_profile(raw)
    return JointConstraints.from_profile(profile)


def test_single_joint_and_relative_constraints(project_root: Path) -> None:
    constraints = _load_default_constraints(project_root)

    valid = constraints.validate_joints(
        {"base": 0.0, "shoulder": 90.0, "elbow": 90.0, "gripper": 30.0},
        require_all=True,
    )
    assert valid["shoulder"] == 90.0
    assert constraints.is_within_limits(valid, require_all=True) is True

    with pytest.raises(JointLimitError):
        constraints.validate_joints({"base": 95.0})

    with pytest.raises(JointLimitError):
        constraints.validate_joints({"shoulder": 130.0, "elbow": 60.0})

    with pytest.raises(JointLimitError):
        constraints.validate_joints({"shoulder": 30.0, "elbow": 130.0})

    with pytest.raises(ValidationError):
        constraints.validate_joints({"unknown_joint": 0.0})

    with pytest.raises(ValidationError):
        constraints.validate_joints({"base": 0.0}, require_all=True)

    with pytest.raises(ValidationError):
        constraints.validate_joints({"base": float("nan")})


def test_clamp_joints_enforces_single_and_relative_bounds(project_root: Path) -> None:
    constraints = _load_default_constraints(project_root)

    clamped = constraints.clamp_joints(
        {"base": 150.0, "shoulder": 130.0, "elbow": 40.0, "gripper": 5.0}
    )
    assert clamped["base"] == 90.0
    assert clamped["shoulder"] == 130.0
    assert clamped["gripper"] == 10.0
    assert clamped["elbow"] - clamped["shoulder"] >= constraints.elbow_minus_shoulder_min_deg
    assert constraints.is_within_limits(clamped, require_all=True) is True
