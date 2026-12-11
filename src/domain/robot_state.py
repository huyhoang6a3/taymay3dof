from dataclasses import dataclass, field
from datetime import datetime, timezone
from enum import Enum
from typing import Mapping


class ControlMode(str, Enum):
    JOINT = "JOINT"
    CARTESIAN = "CARTESIAN"
    CALIBRATION = "CALIBRATION"


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _copy_float_dict(values: Mapping[str, float] | None) -> dict[str, float] | None:
    if values is None:
        return None
    return {str(k): float(v) for k, v in values.items()}


def _normalize_xyz(point: tuple[float, float, float] | list[float] | None) -> tuple[float, float, float] | None:
    if point is None:
        return None
    if len(point) != 3:
        raise ValueError("Cartesian point must have exactly 3 coordinates (X, Y, Z)")
    return (float(point[0]), float(point[1]), float(point[2]))


@dataclass
class RobotState:
    requested_cartesian: tuple[float, float, float] | None = None
    calculated_target_joints: dict[str, float] = field(default_factory=dict)
    commanded_joints: dict[str, float] = field(default_factory=dict)
    estimated_joints: dict[str, float] = field(default_factory=dict)
    estimated_cartesian: tuple[float, float, float] | None = None
    measured_joints: dict[str, float] | None = None
    measured_cartesian: tuple[float, float, float] | None = None
    has_position_feedback: bool = False
    mode: ControlMode = ControlMode.JOINT
    is_moving: bool = False
    is_armed: bool = False
    is_estopped: bool = False
    active_profile_name: str = ""
    is_calibrated: bool = False
    last_updated_at: str = ""

    def record_command(
        self,
        target_joints: Mapping[str, float],
        requested_cartesian: tuple[float, float, float] | list[float] | None = None,
        calculated_target_joints: Mapping[str, float] | None = None,
        mode: ControlMode | None = None,
    ) -> None:
        if mode is not None:
            self.mode = mode
        self.requested_cartesian = _normalize_xyz(requested_cartesian)
        if calculated_target_joints is not None:
            self.calculated_target_joints = {str(k): float(v) for k, v in calculated_target_joints.items()}
        else:
            self.calculated_target_joints = {str(k): float(v) for k, v in target_joints.items()}
        self.commanded_joints = {str(k): float(v) for k, v in target_joints.items()}
        self.last_updated_at = _utc_now_iso()

    def update_estimated_state(
        self,
        estimated_joints: Mapping[str, float],
        estimated_cartesian: tuple[float, float, float] | list[float] | None = None,
        is_moving: bool | None = None,
    ) -> None:
        self.estimated_joints = {str(k): float(v) for k, v in estimated_joints.items()}
        if estimated_cartesian is not None:
            self.estimated_cartesian = _normalize_xyz(estimated_cartesian)
        if is_moving is not None:
            self.is_moving = bool(is_moving)
        self.last_updated_at = _utc_now_iso()

    def set_measured_feedback(
        self,
        measured_joints: Mapping[str, float] | None,
        measured_cartesian: tuple[float, float, float] | list[float] | None = None,
    ) -> None:
        self.measured_joints = _copy_float_dict(measured_joints)
        self.measured_cartesian = _normalize_xyz(measured_cartesian)
        self.has_position_feedback = self.measured_joints is not None or self.measured_cartesian is not None
        self.last_updated_at = _utc_now_iso()

    @property
    def position_source_label(self) -> str:
        if self.has_position_feedback and (self.measured_joints is not None or self.measured_cartesian is not None):
            return "measured"
        return "estimated_from_command"

    def snapshot(self) -> "RobotState":
        return RobotState(
            requested_cartesian=self.requested_cartesian,
            calculated_target_joints=dict(self.calculated_target_joints),
            commanded_joints=dict(self.commanded_joints),
            estimated_joints=dict(self.estimated_joints),
            estimated_cartesian=self.estimated_cartesian,
            measured_joints=dict(self.measured_joints) if self.measured_joints is not None else None,
            measured_cartesian=self.measured_cartesian,
            has_position_feedback=self.has_position_feedback,
            mode=self.mode,
            is_moving=self.is_moving,
            is_armed=self.is_armed,
            is_estopped=self.is_estopped,
            active_profile_name=self.active_profile_name,
            is_calibrated=self.is_calibrated,
            last_updated_at=self.last_updated_at,
        )
