from dataclasses import dataclass
import logging
import math
from typing import Any, Mapping

from src.configuration.models import CANONICAL_JOINTS, JointPreset, RobotProfile
from src.domain.robot_model import RobotModel
from src.domain.robot_state import ControlMode, RobotState
from src.hardware.hardware_interface import CommandStatus, HardwareInterface, HardwareResponse
from src.utils.exceptions import (
    EmergencyStopActiveError,
    HardwareError,
    SafetyViolationError,
    ValidationError,
)


@dataclass(frozen=True)
class JointMoveResult:
    target_angles: dict[str, float]
    moved_joints: dict[str, float]
    speed_deg_s: float
    source: str
    sent_to_hardware: bool
    hardware_response: HardwareResponse | None = None


class JointController:
    def __init__(
        self,
        robot_model: RobotModel,
        robot_state: RobotState,
        hardware: HardwareInterface,
        logger: logging.Logger | None = None,
        fk: Any = None,
    ) -> None:
        self._robot_model = robot_model
        self._robot_state = robot_state
        self._hardware = hardware
        self._logger = logger or logging.getLogger(__name__)
        self._fk = fk

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    def update_model(self, robot_model: RobotModel, fk: Any = None) -> None:
        self._robot_model = robot_model
        if fk is not None:
            self._fk = fk

    def set_fk(self, fk: Any) -> None:
        self._fk = fk

    def set_hardware(self, hardware: HardwareInterface) -> None:
        self._hardware = hardware

    def get_current_angles(self) -> dict[str, float]:
        home = self._robot_model.home_angles
        current: dict[str, float] = {}
        for joint_name in CANONICAL_JOINTS:
            if joint_name in self._robot_state.estimated_joints:
                current[joint_name] = float(self._robot_state.estimated_joints[joint_name])
            else:
                current[joint_name] = float(home[joint_name])
        return current

    def _ensure_not_estopped(self) -> None:
        hw_status = self._hardware.get_status()
        if self._robot_state.is_estopped or hw_status.is_estopped:
            self._robot_state.is_estopped = True
            self._robot_state.is_armed = False
            raise EmergencyStopActiveError("Cannot execute joint motion while emergency stop is active")

    def _resolve_speed(self, joint_names: list[str], speed_deg_s: float | None) -> float:
        requested = (
            float(self._robot_model.profile.motion.default_speed_deg_s)
            if speed_deg_s is None
            else float(speed_deg_s)
        )
        if not math.isfinite(requested) or requested <= 0.0:
            raise ValidationError(f"Speed must be a positive finite number, got {speed_deg_s!r}")
        max_allowed = min(
            self._robot_model.get_joint_config(name).max_speed_deg_s for name in joint_names
        )
        effective = min(requested, max_allowed)
        return float(effective)

    def _compute_estimated_cartesian(
        self,
        angles: Mapping[str, float],
    ) -> tuple[float, float, float] | None:
        if self._fk is None:
            return None
        try:
            fk_result = self._fk.compute(dict(angles), validate=False)
            return tuple(float(v) for v in fk_result.tcp_position_mm)
        except Exception:
            return None

    def _should_send_to_hardware(self, send_to_hardware: bool | None) -> bool:
        if send_to_hardware is False:
            return False
        if send_to_hardware is True:
            if not self._hardware.is_connected():
                raise SafetyViolationError("Cannot send joint command while hardware is disconnected")
            return True
        return self._hardware.is_connected()

    def move_joint(
        self,
        joint_name: str,
        angle_deg: float,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> JointMoveResult:
        return self.move_joints(
            {joint_name: angle_deg},
            speed_deg_s=speed_deg_s,
            source="JOINT",
            send_to_hardware=send_to_hardware,
        )

    def move_joints(
        self,
        targets_deg: Mapping[str, float],
        speed_deg_s: float | None = None,
        source: str = "JOINT",
        send_to_hardware: bool | None = None,
    ) -> JointMoveResult:
        self._ensure_not_estopped()

        validated_subset = self._robot_model.constraints.validate_joints(
            targets_deg, require_all=False
        )
        current = self.get_current_angles()
        merged = dict(current)
        merged.update(validated_subset)

        validated_full = self._robot_model.constraints.validate_joints(
            merged, require_all=True
        )
        effective_speed = self._resolve_speed(list(validated_subset.keys()), speed_deg_s)

        servo_targets: dict[str, float] = {}
        for joint_name, joint_angle in validated_subset.items():
            servo_targets[joint_name] = self._robot_model.servo_mapper.joint_angle_to_servo_angle(
                joint_name, joint_angle, clamp=False
            )

        do_send = self._should_send_to_hardware(send_to_hardware)

        self._robot_state.record_command(
            target_joints=validated_full,
            requested_cartesian=None,
            calculated_target_joints=validated_full,
            mode=ControlMode.JOINT,
        )

        hardware_response: HardwareResponse | None = None
        if do_send:
            self._robot_state.is_moving = True
            try:
                hardware_response = self._hardware.send_joint_targets(
                    servo_targets,
                    speed=effective_speed,
                    source=source,
                )
            except Exception:
                hw_status = self._hardware.get_status()
                self._robot_state.is_moving = False
                self._robot_state.is_armed = hw_status.is_armed and self._hardware.is_connected()
                self._robot_state.is_estopped = hw_status.is_estopped
                raise

            hw_status = self._hardware.get_status()
            self._robot_state.is_armed = hw_status.is_armed and self._hardware.is_connected()
            self._robot_state.is_estopped = hw_status.is_estopped

            if hardware_response.status == CommandStatus.STOPPED:
                self._robot_state.is_moving = False
                self._logger.warning("Joint move stopped by hardware/E-STOP: %s", hardware_response.message)
                return JointMoveResult(
                    target_angles=dict(validated_full),
                    moved_joints=dict(validated_subset),
                    speed_deg_s=effective_speed,
                    source=source,
                    sent_to_hardware=True,
                    hardware_response=hardware_response,
                )

            if hardware_response.status in (CommandStatus.REJECTED, CommandStatus.ERROR):
                self._robot_state.is_moving = False
                raise HardwareError(
                    f"Hardware rejected joint command: {hardware_response.message}"
                )

        est_xyz = self._compute_estimated_cartesian(validated_full)
        self._robot_state.update_estimated_state(
            estimated_joints=validated_full,
            estimated_cartesian=est_xyz,
            is_moving=False,
        )
        self._logger.info(
            "Joint move (%s, hardware=%s) -> %s",
            source,
            do_send,
            validated_subset,
        )
        return JointMoveResult(
            target_angles=dict(validated_full),
            moved_joints=dict(validated_subset),
            speed_deg_s=effective_speed,
            source=source,
            sent_to_hardware=do_send,
            hardware_response=hardware_response,
        )

    def jog_joint(
        self,
        joint_name: str,
        delta_deg: float,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> JointMoveResult:
        if isinstance(delta_deg, bool) or not isinstance(delta_deg, (int, float)) or not math.isfinite(float(delta_deg)):
            raise ValidationError(f"Expected finite jog delta for '{joint_name}', got {delta_deg!r}")
        current = self.get_current_angles()
        if joint_name not in current:
            raise ValidationError(f"Unknown joint '{joint_name}'")
        target = current[joint_name] + float(delta_deg)
        return self.move_joint(
            joint_name,
            target,
            speed_deg_s=speed_deg_s,
            send_to_hardware=send_to_hardware,
        )

    def move_to_home(
        self,
        confirmed: bool = False,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> JointMoveResult:
        if not confirmed:
            raise SafetyViolationError(
                "Home movement requires explicit operator confirmation (confirmed=True)"
            )
        home_angles = self._robot_model.home_angles
        return self.move_joints(
            home_angles,
            speed_deg_s=speed_deg_s,
            source="JOINT",
            send_to_hardware=send_to_hardware,
        )

    def execute_preset(
        self,
        preset: JointPreset | Mapping[str, float],
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> JointMoveResult:
        if isinstance(preset, JointPreset):
            if preset.profile_name and preset.profile_name != self._robot_model.profile_name:
                raise ValidationError(
                    f"Preset '{preset.name}' belongs to profile '{preset.profile_name}', "
                    f"cannot execute on active profile '{self._robot_model.profile_name}'"
                )
            angles = preset.angles
        elif isinstance(preset, Mapping):
            angles = preset
        else:
            raise ValidationError("Preset must be a JointPreset or joint-angle mapping")

        validated = self._robot_model.validate_joint_targets(angles, require_all=True)
        return self.move_joints(
            validated,
            speed_deg_s=speed_deg_s,
            source="PRESET",
            send_to_hardware=send_to_hardware,
        )
