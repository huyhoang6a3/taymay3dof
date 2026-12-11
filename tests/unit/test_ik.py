import copy
import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import ForwardKinematics
from src.kinematics.inverse_kinematics import IKSolution, InverseKinematics
from src.utils.exceptions import (
    JointLimitError,
    SingularityError,
    UnreachableTargetError,
    ValidationError,
)


def _load_default_model(project_root: Path) -> RobotModel:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    return RobotModel(validator.validate_profile(raw))


def test_ik_roundtrip_across_reachable_grid(project_root: Path) -> None:
    model = _load_default_model(project_root)
    fk = ForwardKinematics(model)
    ik = InverseKinematics(model, fk=fk)

    tested = 0
    for base in (-60.0, -20.0, 0.0, 35.0, 75.0):
        for shoulder in (35.0, 60.0, 90.0, 120.0):
            for elbow in (45.0, 75.0, 105.0, 135.0):
                angles = {"base": base, "shoulder": shoulder, "elbow": elbow}
                if not model.constraints.is_within_limits(angles):
                    continue
                target_xyz = fk.compute_tcp(angles)
                sol = ik.solve(target_xyz, current_angles_deg=angles, tolerance_mm=0.5)
                assert isinstance(sol, IKSolution)
                assert sol.position_error_mm <= 1e-3
                assert model.constraints.is_within_limits(sol.joint_angles_deg)
                reconstructed = fk.compute_tcp(sol.joint_angles_deg)
                assert reconstructed == pytest.approx(target_xyz, abs=1e-3)
                tested += 1

    assert tested >= 30


def test_ik_roundtrip_with_nonzero_lateral_tcp_and_radial_offset(project_root: Path) -> None:
    model = _load_default_model(project_root)
    profile = copy.deepcopy(model.profile)
    profile.geometry.base_radial_offset_mm = 15.0
    profile.geometry.wrist_vertical_offset_mm = 8.0
    profile.geometry.tcp_offset_mm = [35.0, 18.0, -12.0]
    custom_model = RobotModel(profile)

    fk = ForwardKinematics(custom_model)
    ik = InverseKinematics(custom_model, fk=fk)

    pose = {"base": -30.0, "shoulder": 70.0, "elbow": 100.0}
    target = fk.compute_tcp(pose)
    sol = ik.solve(target, current_angles_deg={"base": -25.0, "shoulder": 72.0, "elbow": 95.0})
    assert sol.position_error_mm <= 1e-3
    assert sol.fk_result.tcp_position_mm == pytest.approx(target, abs=1e-3)


def test_ik_detects_singularity_unreachable_and_joint_limit_rejection(project_root: Path) -> None:
    model = _load_default_model(project_root)
    ik = InverseKinematics(model)

    with pytest.raises(SingularityError):
        ik.solve((0.0, 0.0, 200.0))

    with pytest.raises(UnreachableTargetError):
        ik.solve((500.0, 0.0, 200.0))

    with pytest.raises(UnreachableTargetError):
        ik.solve((100.0, 0.0, 600.0))

    with pytest.raises(JointLimitError):
        ik.solve((-227.0, 0.0, 215.0))

    with pytest.raises(ValidationError):
        ik.solve((float("nan"), 0.0, 200.0))


def test_ik_multi_solution_selects_nearest_to_current(project_root: Path) -> None:
    model = _load_default_model(project_root)
    profile = copy.deepcopy(model.profile)
    profile.joints["shoulder"].min_angle_deg = -30.0
    profile.joints["shoulder"].max_angle_deg = 160.0
    profile.joints["elbow"].min_angle_deg = -60.0
    profile.joints["elbow"].max_angle_deg = 210.0
    profile.relative_constraints.elbow_minus_shoulder_min_deg = -180.0
    profile.relative_constraints.elbow_minus_shoulder_max_deg = 180.0
    wide_model = RobotModel(profile)

    fk = ForwardKinematics(wide_model)
    ik = InverseKinematics(wide_model, fk=fk)

    target = (240.0, 0.0, 220.0)
    sol_up = ik.solve(target, current_angles_deg={"base": 0.0, "shoulder": 100.0, "elbow": 90.0})
    sol_down = ik.solve(target, current_angles_deg={"base": 0.0, "shoulder": 10.0, "elbow": 150.0})

    assert sol_up.candidates_count >= 2
    assert sol_down.candidates_count >= 2
    assert sol_up.joint_angles_deg["shoulder"] != pytest.approx(sol_down.joint_angles_deg["shoulder"], abs=5.0)
    assert sol_up.joint_angles_deg["shoulder"] > sol_down.joint_angles_deg["shoulder"]
    assert sol_up.fk_result.tcp_position_mm == pytest.approx(target, abs=1e-3)
    assert sol_down.fk_result.tcp_position_mm == pytest.approx(target, abs=1e-3)


def test_ik_changes_when_profile_geometry_changes(project_root: Path) -> None:
    model_a = _load_default_model(project_root)
    profile_b = copy.deepcopy(model_a.profile)
    profile_b.geometry.link1_length_mm = 155.0
    profile_b.geometry.link2_length_mm = 165.0
    model_b = RobotModel(profile_b)

    ik_a = InverseKinematics(model_a)
    ik_b = InverseKinematics(model_b)

    target = (227.0, 0.0, 215.0)
    sol_a = ik_a.solve(target)
    sol_b = ik_b.solve(target)

    assert sol_a.joint_angles_deg["shoulder"] != pytest.approx(sol_b.joint_angles_deg["shoulder"], abs=1.0)
    assert sol_b.fk_result.tcp_position_mm == pytest.approx(target, abs=1e-3)
