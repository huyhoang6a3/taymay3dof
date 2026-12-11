from typing import Mapping

from src.configuration.models import (
    CANONICAL_JOINTS,
    KINEMATIC_JOINTS,
    JointConfig,
    RobotProfile,
    ServoConfig,
)
from src.domain.constraints import JointConstraints
from src.domain.geometry import RobotGeometry
from src.domain.servo_mapping import ServoMapper
from src.utils.exceptions import ValidationError


class RobotModel:
    def __init__(self, profile: RobotProfile) -> None:
        self._profile = profile
        self._geometry = RobotGeometry.from_config(profile.geometry)
        self._constraints = JointConstraints.from_profile(profile)
        self._servo_mapper = ServoMapper.from_profile(profile)

    @property
    def profile(self) -> RobotProfile:
        return self._profile

    @property
    def profile_name(self) -> str:
        return self._profile.profile_name

    @property
    def calibration_status(self) -> str:
        return self._profile.calibration_status

    @property
    def is_calibrated(self) -> bool:
        return self._profile.calibration_status == "calibrated"

    @property
    def is_provisional(self) -> bool:
        return self._profile.calibration_status == "provisional"

    @property
    def cartesian_hardware_allowed(self) -> bool:
        return self.is_calibrated

    @property
    def geometry(self) -> RobotGeometry:
        return self._geometry

    @property
    def constraints(self) -> JointConstraints:
        return self._constraints

    @property
    def servo_mapper(self) -> ServoMapper:
        return self._servo_mapper

    @property
    def canonical_joints(self) -> tuple[str, ...]:
        return CANONICAL_JOINTS

    @property
    def kinematic_joints(self) -> tuple[str, ...]:
        return KINEMATIC_JOINTS

    @property
    def home_angles(self) -> dict[str, float]:
        return {name: self._profile.joints[name].home_angle_deg for name in CANONICAL_JOINTS}

    @property
    def enabled_joints(self) -> dict[str, bool]:
        return {name: self._profile.joints[name].enabled for name in CANONICAL_JOINTS}

    def get_joint_config(self, joint_name: str) -> JointConfig:
        if joint_name not in self._profile.joints:
            raise ValidationError(f"Unknown joint '{joint_name}'")
        return self._profile.joints[joint_name]

    def get_servo_config(self, joint_name: str) -> ServoConfig:
        if joint_name not in self._profile.servos:
            raise ValidationError(f"Unknown servo '{joint_name}'")
        return self._profile.servos[joint_name]

    def validate_joint_targets(
        self,
        angles: Mapping[str, float],
        require_all: bool = True,
    ) -> dict[str, float]:
        return self._constraints.validate_joints(angles, require_all=require_all)

    def clamp_joint_targets(self, angles: Mapping[str, float]) -> dict[str, float]:
        return self._constraints.clamp_joints(angles)
