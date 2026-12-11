from dataclasses import dataclass
import math
from typing import Mapping

from src.configuration.models import CANONICAL_JOINTS, JointConfig, RobotProfile
from src.utils.exceptions import JointLimitError, ValidationError


def _as_finite_float(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValidationError(f"Expected finite numeric angle for '{label}', got {value!r}")
    return float(value)


@dataclass(frozen=True)
class JointLimit:
    name: str
    min_angle_deg: float
    max_angle_deg: float
    enabled: bool = True


class JointConstraints:
    def __init__(
        self,
        joint_limits: Mapping[str, JointLimit | JointConfig],
        elbow_minus_shoulder_min_deg: float,
        elbow_minus_shoulder_max_deg: float,
    ) -> None:
        normalized: dict[str, JointLimit] = {}
        for key, item in joint_limits.items():
            if isinstance(item, JointConfig):
                limit = JointLimit(
                    name=item.name,
                    min_angle_deg=float(item.min_angle_deg),
                    max_angle_deg=float(item.max_angle_deg),
                    enabled=bool(item.enabled),
                )
            elif isinstance(item, JointLimit):
                limit = item
            else:
                raise ValidationError(f"Unsupported joint limit type for '{key}'")
            if not math.isfinite(limit.min_angle_deg) or not math.isfinite(limit.max_angle_deg):
                raise ValidationError(f"Non-finite limits for joint '{key}'")
            if limit.min_angle_deg >= limit.max_angle_deg:
                raise ValidationError(f"Joint '{key}': min_angle_deg must be < max_angle_deg")
            normalized[key] = limit

        rel_min = _as_finite_float(elbow_minus_shoulder_min_deg, "elbow_minus_shoulder_min_deg")
        rel_max = _as_finite_float(elbow_minus_shoulder_max_deg, "elbow_minus_shoulder_max_deg")
        if rel_min >= rel_max:
            raise ValidationError("elbow_minus_shoulder_min_deg must be < elbow_minus_shoulder_max_deg")

        self._limits = normalized
        self._elbow_minus_shoulder_min_deg = rel_min
        self._elbow_minus_shoulder_max_deg = rel_max

    @classmethod
    def from_profile(cls, profile: RobotProfile) -> "JointConstraints":
        return cls(
            joint_limits=profile.joints,
            elbow_minus_shoulder_min_deg=profile.relative_constraints.elbow_minus_shoulder_min_deg,
            elbow_minus_shoulder_max_deg=profile.relative_constraints.elbow_minus_shoulder_max_deg,
        )

    @property
    def joint_limits(self) -> dict[str, JointLimit]:
        return dict(self._limits)

    @property
    def elbow_minus_shoulder_min_deg(self) -> float:
        return self._elbow_minus_shoulder_min_deg

    @property
    def elbow_minus_shoulder_max_deg(self) -> float:
        return self._elbow_minus_shoulder_max_deg

    def get_limit(self, joint_name: str) -> JointLimit:
        if joint_name not in self._limits:
            raise ValidationError(f"Unknown joint '{joint_name}'")
        return self._limits[joint_name]

    def check_single_joint(self, joint_name: str, angle_deg: float) -> float:
        limit = self.get_limit(joint_name)
        angle = _as_finite_float(angle_deg, joint_name)
        if not limit.enabled:
            raise JointLimitError(f"Joint '{joint_name}' is disabled in active configuration")
        if angle < limit.min_angle_deg or angle > limit.max_angle_deg:
            raise JointLimitError(
                f"Joint '{joint_name}' angle {angle:.2f} deg outside limits "
                f"[{limit.min_angle_deg:.2f}, {limit.max_angle_deg:.2f}] deg"
            )
        return angle

    def check_relative_constraints(self, shoulder_deg: float, elbow_deg: float) -> None:
        shoulder = _as_finite_float(shoulder_deg, "shoulder")
        elbow = _as_finite_float(elbow_deg, "elbow")
        diff = elbow - shoulder
        if diff < self._elbow_minus_shoulder_min_deg or diff > self._elbow_minus_shoulder_max_deg:
            raise JointLimitError(
                f"Relative parallel-linkage constraint violated: elbow - shoulder = {diff:.2f} deg "
                f"outside [{self._elbow_minus_shoulder_min_deg:.2f}, {self._elbow_minus_shoulder_max_deg:.2f}] deg"
            )

    def validate_joints(
        self,
        angles: Mapping[str, float],
        require_all: bool = False,
    ) -> dict[str, float]:
        if not isinstance(angles, Mapping):
            raise ValidationError("Joint angles must be a mapping")
        if not angles:
            raise ValidationError("Joint angles mapping cannot be empty")

        unknown = [name for name in angles if name not in self._limits]
        if unknown:
            raise ValidationError(f"Unknown joint(s): {', '.join(sorted(unknown))}")

        if require_all:
            required_names = [name for name in CANONICAL_JOINTS if name in self._limits]
            if not required_names:
                required_names = list(self._limits.keys())
            missing = [name for name in required_names if name not in angles]
            if missing:
                raise ValidationError(f"Missing required joint(s): {', '.join(missing)}")

        validated: dict[str, float] = {}
        for name, raw_angle in angles.items():
            validated[name] = self.check_single_joint(name, raw_angle)

        if "shoulder" in validated and "elbow" in validated:
            self.check_relative_constraints(validated["shoulder"], validated["elbow"])

        return validated

    def clamp_joints(self, angles: Mapping[str, float]) -> dict[str, float]:
        if not isinstance(angles, Mapping) or not angles:
            raise ValidationError("Joint angles must be a non-empty mapping")

        clamped: dict[str, float] = {}
        for name, raw_angle in angles.items():
            limit = self.get_limit(name)
            angle = _as_finite_float(raw_angle, name)
            clamped[name] = max(limit.min_angle_deg, min(limit.max_angle_deg, angle))

        if "shoulder" in clamped and "elbow" in clamped:
            shoulder = clamped["shoulder"]
            elbow = clamped["elbow"]
            elbow_limit = self.get_limit("elbow")
            allowed_elbow_min = max(elbow_limit.min_angle_deg, shoulder + self._elbow_minus_shoulder_min_deg)
            allowed_elbow_max = min(elbow_limit.max_angle_deg, shoulder + self._elbow_minus_shoulder_max_deg)
            if allowed_elbow_min <= allowed_elbow_max:
                clamped["elbow"] = max(allowed_elbow_min, min(allowed_elbow_max, elbow))
            else:
                shoulder_limit = self.get_limit("shoulder")
                target_shoulder = max(
                    shoulder_limit.min_angle_deg,
                    min(
                        shoulder_limit.max_angle_deg,
                        elbow - 0.5 * (self._elbow_minus_shoulder_min_deg + self._elbow_minus_shoulder_max_deg),
                    ),
                )
                clamped["shoulder"] = target_shoulder
                allowed_elbow_min = max(
                    elbow_limit.min_angle_deg, target_shoulder + self._elbow_minus_shoulder_min_deg
                )
                allowed_elbow_max = min(
                    elbow_limit.max_angle_deg, target_shoulder + self._elbow_minus_shoulder_max_deg
                )
                clamped["elbow"] = max(allowed_elbow_min, min(allowed_elbow_max, elbow))

        return clamped

    def is_within_limits(self, angles: Mapping[str, float], require_all: bool = False) -> bool:
        try:
            self.validate_joints(angles, require_all=require_all)
            return True
        except (JointLimitError, ValidationError):
            return False
