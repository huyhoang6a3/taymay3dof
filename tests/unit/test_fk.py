import copy
import json
import math
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import FKResult, ForwardKinematics
from src.utils.exceptions import JointLimitError, ValidationError


def _load_default_model(project_root: Path) -> RobotModel:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    return RobotModel(validator.validate_profile(raw))


def _dist(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def test_fk_home_pose_and_parallel_linkage_geometry(project_root: Path) -> None:
    model = _load_default_model(project_root)
    fk = ForwardKinematics(model)
    res = fk.compute(model.home_angles)
    assert isinstance(res, FKResult)

    assert res.base_pivot_mm == pytest.approx((0.0, 0.0, 0.0))
    assert res.shoulder_pivot_mm == pytest.approx((0.0, 0.0, 95.0))
    assert res.elbow_joint_mm == pytest.approx((0.0, 0.0, 230.0))
    assert res.wrist_position_mm == pytest.approx((182.0, 0.0, 230.0))
    assert res.tcp_position_mm == pytest.approx((227.0, 0.0, 215.0))

    assert _dist(res.shoulder_pivot_mm, res.elbow_joint_mm) == pytest.approx(model.geometry.link1_length_mm)
    assert _dist(res.shoulder_pivot_mm, res.rear_lever_tip_mm) == pytest.approx(model.geometry.rear_lever_length_mm)
    assert _dist(res.elbow_joint_mm, res.parallel_anchor_mm) == pytest.approx(model.geometry.rear_lever_length_mm)
    assert _dist(res.rear_lever_tip_mm, res.parallel_anchor_mm) == pytest.approx(model.geometry.parallel_link_length_mm)
    assert len(res.link_segments) >= 7
    assert res.link_segments[-1][1] == res.tcp_position_mm


def test_fk_base_rotation_and_lateral_tcp_offset(project_root: Path) -> None:
    model = _load_default_model(project_root)
    profile = copy.deepcopy(model.profile)
    profile.geometry.tcp_offset_mm = [40.0, 15.0, -10.0]
    custom_model = RobotModel(profile)
    fk = ForwardKinematics(custom_model)

    res_zero = fk.compute({"base": 0.0, "shoulder": 90.0, "elbow": 90.0})
    assert res_zero.tcp_position_mm == pytest.approx((147.0 + 35.0 + 40.0, 15.0, 95.0 + 135.0 - 10.0))

    res_90 = fk.compute({"base": 90.0, "shoulder": 90.0, "elbow": 90.0})
    assert res_90.tcp_position_mm == pytest.approx((-15.0, 222.0, 220.0), abs=1e-6)


def test_fk_parameterized_by_profile_geometry(project_root: Path) -> None:
    base_model = _load_default_model(project_root)
    altered_profile = copy.deepcopy(base_model.profile)
    altered_profile.geometry.base_height_mm = 110.0
    altered_profile.geometry.base_radial_offset_mm = 12.0
    altered_profile.geometry.link1_length_mm = 150.0
    altered_profile.geometry.link2_length_mm = 160.0
    altered_profile.geometry.parallel_link_length_mm = 140.0
    altered_model = RobotModel(altered_profile)

    fk_base = ForwardKinematics(base_model)
    fk_alt = ForwardKinematics(altered_model)

    res1 = fk_base.compute({"base": 20.0, "shoulder": 75.0, "elbow": 100.0})
    res2 = fk_alt.compute({"base": 20.0, "shoulder": 75.0, "elbow": 100.0})

    assert res1.tcp_position_mm != pytest.approx(res2.tcp_position_mm)
    assert _dist(res2.shoulder_pivot_mm, res2.elbow_joint_mm) == pytest.approx(150.0)
    assert _dist(res2.elbow_joint_mm, res2.parallel_anchor_mm) == pytest.approx(
        altered_model.geometry.rear_lever_length_mm
    )
    assert _dist(res2.rear_lever_tip_mm, res2.parallel_anchor_mm) == pytest.approx(140.0, abs=1e-4)


def test_fk_validation_and_non_kinematic_validate_flag(project_root: Path) -> None:
    model = _load_default_model(project_root)
    fk = ForwardKinematics(model)

    with pytest.raises(ValidationError):
        fk.compute({"base": 0.0, "shoulder": 90.0})

    with pytest.raises(ValidationError):
        fk.compute({"base": 0.0, "shoulder": float("nan"), "elbow": 90.0})

    with pytest.raises(JointLimitError):
        fk.compute({"base": 120.0, "shoulder": 90.0, "elbow": 90.0})

    with pytest.raises(JointLimitError):
        fk.compute({"base": 0.0, "shoulder": 130.0, "elbow": 40.0})

    raw_res = fk.compute({"base": 120.0, "shoulder": 90.0, "elbow": 90.0}, validate=False)
    assert raw_res.joint_angles_deg["base"] == 120.0
