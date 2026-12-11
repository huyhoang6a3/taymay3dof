import ast
import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.domain.robot_model import RobotModel
from src.motion.interpolation import MotionInterpolator
from src.motion.motion_validator import MotionValidator
from src.motion.trajectory import Trajectory, TrajectoryWaypoint
from src.utils.exceptions import JointLimitError, MotionError, ValidationError


def _load_default_model(project_root: Path) -> RobotModel:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    return RobotModel(validator.validate_profile(raw))


def test_linear_and_trapezoidal_interpolation_respect_limits_and_sync(project_root: Path) -> None:
    model = _load_default_model(project_root)
    interpolator = MotionInterpolator(model)
    validator = MotionValidator(model)

    start = {"base": -30.0, "shoulder": 60.0, "elbow": 70.0, "gripper": 20.0}
    target = {"base": 60.0, "shoulder": 110.0, "elbow": 130.0, "gripper": 60.0}

    traj_linear = interpolator.interpolate(start, target, mode="linear", speed_scale=1.0, update_rate_hz=50.0)
    assert validator.validate(traj_linear) is traj_linear
    assert traj_linear.duration_s == pytest.approx(2.0, abs=1e-6)
    assert traj_linear.start_angles == pytest.approx(start)
    assert traj_linear.end_angles == pytest.approx(target)

    traj_trap = interpolator.interpolate(start, target, mode="trapezoidal", speed_scale=0.5, update_rate_hz=50.0)
    assert validator.validate(traj_trap) is traj_trap
    assert traj_trap.duration_s > traj_linear.duration_s
    assert traj_trap.start_angles == pytest.approx(start)
    assert traj_trap.end_angles == pytest.approx(target)

    for idx in range(1, len(traj_trap.waypoints)):
        prev_wp = traj_trap.waypoints[idx - 1]
        curr_wp = traj_trap.waypoints[idx]
        dt = curr_wp.time_s - prev_wp.time_s
        for joint in traj_trap.joint_names:
            speed = abs(curr_wp.angles_deg[joint] - prev_wp.angles_deg[joint]) / dt
            assert speed <= model.get_joint_config(joint).max_speed_deg_s * 0.5 + 1e-6

    mid = traj_trap.sample_at(0.5 * traj_trap.duration_s)
    assert mid["base"] == pytest.approx(15.0, abs=1.5)


def test_trapezoidal_short_triangular_and_zero_move_and_waypoints(project_root: Path) -> None:
    model = _load_default_model(project_root)
    interpolator = MotionInterpolator(model)
    validator = MotionValidator(model)

    start = {"base": 0.0, "shoulder": 90.0, "elbow": 90.0}
    zero_traj = interpolator.interpolate(start, start, mode="trapezoidal")
    assert zero_traj.duration_s == 0.0
    assert len(zero_traj.waypoints) == 1
    assert validator.is_valid(zero_traj) is True

    short_target = {"base": 3.0, "shoulder": 92.0, "elbow": 91.0}
    short_traj = interpolator.interpolate(start, short_target, mode="trapezoidal", update_rate_hz=50.0)
    assert validator.is_valid(short_traj) is True
    assert short_traj.end_angles == pytest.approx(short_target)

    multi = interpolator.interpolate_waypoints(
        [
            {"base": 0.0, "shoulder": 90.0, "elbow": 90.0},
            {"base": 20.0, "shoulder": 80.0, "elbow": 95.0},
            {"base": -10.0, "shoulder": 70.0, "elbow": 85.0},
        ],
        mode="trapezoidal",
        source="CARTESIAN",
    )
    assert validator.is_valid(multi) is True
    assert multi.source == "CARTESIAN"
    assert multi.end_angles == pytest.approx({"base": -10.0, "shoulder": 70.0, "elbow": 85.0})


def test_motion_validator_rejects_invalid_trajectories(project_root: Path) -> None:
    model = _load_default_model(project_root)
    validator = MotionValidator(model)

    with pytest.raises(MotionError):
        validator.validate(Trajectory(waypoints=[], duration_s=0.0, joint_names=("base",)))

    bad_time = Trajectory(
        waypoints=[
            TrajectoryWaypoint(time_s=0.5, angles_deg={"base": 0.0, "shoulder": 90.0, "elbow": 90.0}),
            TrajectoryWaypoint(time_s=0.4, angles_deg={"base": 1.0, "shoulder": 90.0, "elbow": 90.0}),
        ],
        duration_s=0.4,
        joint_names=("base", "shoulder", "elbow"),
    )
    with pytest.raises(MotionError):
        validator.validate(bad_time)

    bad_jump = Trajectory(
        waypoints=[
            TrajectoryWaypoint(time_s=0.0, angles_deg={"base": 0.0, "shoulder": 90.0, "elbow": 90.0}),
            TrajectoryWaypoint(time_s=0.02, angles_deg={"base": 50.0, "shoulder": 90.0, "elbow": 90.0}),
        ],
        duration_s=0.02,
        joint_names=("base", "shoulder", "elbow"),
    )
    with pytest.raises(MotionError):
        validator.validate(bad_jump)

    bad_limit = Trajectory(
        waypoints=[
            TrajectoryWaypoint(time_s=0.0, angles_deg={"base": 0.0, "shoulder": 130.0, "elbow": 40.0}),
        ],
        duration_s=0.0,
        joint_names=("base", "shoulder", "elbow"),
    )
    with pytest.raises(JointLimitError):
        validator.validate(bad_limit)

    bad_nan = Trajectory(
        waypoints=[
            TrajectoryWaypoint(time_s=0.0, angles_deg={"base": float("nan"), "shoulder": 90.0, "elbow": 90.0}),
        ],
        duration_s=0.0,
        joint_names=("base", "shoulder", "elbow"),
    )
    with pytest.raises(ValidationError):
        validator.validate(bad_nan)
    assert validator.is_valid(bad_nan) is False


def test_phase5_6_dependency_boundaries(project_root: Path) -> None:
    forbidden_roots = {"PySide6", "serial", "gui", "pyvista", "pyvistaqt"}
    checked_dirs = [
        project_root / "src" / "kinematics",
        project_root / "src" / "motion",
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
