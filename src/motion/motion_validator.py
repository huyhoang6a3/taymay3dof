import math

from src.domain.robot_model import RobotModel
from src.motion.trajectory import Trajectory
from src.utils.exceptions import JointLimitError, MotionError, ValidationError


class MotionValidator:
    def __init__(
        self,
        robot_model: RobotModel,
        speed_tolerance_ratio: float = 0.05,
        angle_tolerance_deg: float = 1e-4,
    ) -> None:
        if (
            isinstance(speed_tolerance_ratio, bool)
            or not isinstance(speed_tolerance_ratio, (int, float))
            or not math.isfinite(float(speed_tolerance_ratio))
            or float(speed_tolerance_ratio) < 0.0
        ):
            raise ValidationError("speed_tolerance_ratio must be a non-negative finite number")
        if (
            isinstance(angle_tolerance_deg, bool)
            or not isinstance(angle_tolerance_deg, (int, float))
            or not math.isfinite(float(angle_tolerance_deg))
            or float(angle_tolerance_deg) < 0.0
        ):
            raise ValidationError("angle_tolerance_deg must be a non-negative finite number")
        self._robot_model = robot_model
        self._speed_tolerance_ratio = float(speed_tolerance_ratio)
        self._angle_tolerance_deg = float(angle_tolerance_deg)

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    def validate(self, trajectory: Trajectory) -> Trajectory:
        if not isinstance(trajectory, Trajectory):
            raise MotionError("Expected a Trajectory instance")
        if not trajectory.waypoints:
            raise MotionError("Trajectory cannot be empty")
        if (
            isinstance(trajectory.duration_s, bool)
            or not isinstance(trajectory.duration_s, (int, float))
            or not math.isfinite(float(trajectory.duration_s))
            or float(trajectory.duration_s) < 0.0
        ):
            raise MotionError(f"Invalid trajectory duration_s: {trajectory.duration_s!r}")

        expected_joints = set(trajectory.joint_names)
        if not expected_joints:
            raise MotionError("Trajectory joint_names cannot be empty")

        constraints = self._robot_model.constraints
        prev_time: float | None = None
        prev_angles: dict[str, float] | None = None

        for idx, wp in enumerate(trajectory.waypoints):
            if (
                isinstance(wp.time_s, bool)
                or not isinstance(wp.time_s, (int, float))
                or not math.isfinite(float(wp.time_s))
            ):
                raise MotionError(f"Waypoint {idx} has non-finite time_s: {wp.time_s!r}")
            t = float(wp.time_s)
            if idx == 0 and t < 0.0:
                raise MotionError(f"Trajectory cannot start at negative time {t}")
            if prev_time is not None and t <= prev_time:
                raise MotionError(
                    f"Trajectory timestamps must be strictly monotonic: waypoint {idx} ({t}) <= previous ({prev_time})"
                )

            if set(wp.angles_deg.keys()) != expected_joints:
                raise MotionError(
                    f"Waypoint {idx} joint keys {sorted(wp.angles_deg.keys())} do not match {sorted(expected_joints)}"
                )

            validated_angles = constraints.validate_joints(wp.angles_deg, require_all=False)

            if prev_angles is not None and prev_time is not None:
                dt = t - prev_time
                for joint_name, angle in validated_angles.items():
                    max_speed = self._robot_model.get_joint_config(joint_name).max_speed_deg_s
                    allowed_delta = (
                        max_speed * dt * (1.0 + self._speed_tolerance_ratio)
                        + self._angle_tolerance_deg
                    )
                    delta = abs(angle - prev_angles[joint_name])
                    if delta > allowed_delta:
                        raise MotionError(
                            f"Waypoint {idx} step jump on joint '{joint_name}': "
                            f"delta={delta:.3f} deg in dt={dt:.4f} s exceeds limit {allowed_delta:.3f} deg"
                        )

            prev_time = t
            prev_angles = validated_angles

        if abs(trajectory.waypoints[-1].time_s - trajectory.duration_s) > 1e-6:
            raise MotionError(
                f"Trajectory duration_s ({trajectory.duration_s}) does not match last waypoint time ({trajectory.waypoints[-1].time_s})"
            )

        return trajectory

    def is_valid(self, trajectory: Trajectory) -> bool:
        try:
            self.validate(trajectory)
            return True
        except (MotionError, ValidationError, JointLimitError):
            return False
