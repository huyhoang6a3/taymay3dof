from dataclasses import dataclass
from datetime import datetime, timezone
import logging
import math

from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState
from src.hardware.hardware_interface import CommandStatus, HardwareInterface, HardwareResponse
from src.utils.exceptions import (
    EmergencyStopActiveError,
    HardwareError,
    JointLimitError,
    SafetyViolationError,
    ValidationError,
)


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class GripperMoveResult:
    angle_deg: float
    speed_deg_s: float
    sent_to_hardware: bool
    hardware_response: HardwareResponse | None = None


class GripperController:
    def __init__(
        self,
        robot_model: RobotModel,
        robot_state: RobotState,
        hardware: HardwareInterface,
        logger: logging.Logger | None = None,
    ) -> None:
        self._robot_model = robot_model
        self._robot_state = robot_state
        self._hardware = hardware
        self._logger = logger or logging.getLogger(__name__)

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    def update_model(self, robot_model: RobotModel) -> None:
        self._robot_model = robot_model

    def set_hardware(self, hardware: HardwareInterface) -> None:
        self._hardware = hardware

    def get_current_angle(self) -> float:
        if "gripper" in self._robot_state.estimated_joints:
            return float(self._robot_state.estimated_joints["gripper"])
        return float(self._robot_model.home_angles["gripper"])

    def _ensure_not_estopped(self) -> None:
        hw_status = self._hardware.get_status()
        if self._robot_state.is_estopped or hw_status.is_estopped:
            self._robot_state.is_estopped = True
            self._robot_state.is_armed = False
            raise EmergencyStopActiveError("Cannot move gripper while emergency stop is active")

    def _validate_gripper_angle(self, angle_deg: float) -> float:
        if isinstance(angle_deg, bool) or not isinstance(angle_deg, (int, float)) or not math.isfinite(float(angle_deg)):
            raise ValidationError(f"Expected finite gripper angle, got {angle_deg!r}")
        angle = float(angle_deg)
        gripper_cfg = self._robot_model.profile.gripper
        if angle < gripper_cfg.min_angle_deg or angle > gripper_cfg.max_angle_deg:
            raise JointLimitError(
                f"Gripper angle {angle:.2f} deg outside gripper limits "
                f"[{gripper_cfg.min_angle_deg:.2f}, {gripper_cfg.max_angle_deg:.2f}] deg"
            )
        return self._robot_model.constraints.check_single_joint("gripper", angle)

    def _resolve_speed(self, speed_deg_s: float | None) -> float:
        requested = (
            float(self._robot_model.profile.gripper.speed_deg_s)
            if speed_deg_s is None
            else float(speed_deg_s)
        )
        if not math.isfinite(requested) or requested <= 0.0:
            raise ValidationError(f"Gripper speed must be positive finite, got {speed_deg_s!r}")
        max_joint_speed = self._robot_model.get_joint_config("gripper").max_speed_deg_s
        return float(min(requested, max_joint_speed))

    def _should_send_to_hardware(self, send_to_hardware: bool | None) -> bool:
        if send_to_hardware is False:
            return False
        if send_to_hardware is True:
            if not self._hardware.is_connected():
                raise SafetyViolationError("Cannot command gripper while hardware is disconnected")
            return True
        return self._hardware.is_connected()

    def set_angle(
        self,
        angle_deg: float,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> GripperMoveResult:
        self._ensure_not_estopped()
        validated_angle = self._validate_gripper_angle(angle_deg)
        effective_speed = self._resolve_speed(speed_deg_s)
        servo_angle = self._robot_model.servo_mapper.joint_angle_to_servo_angle(
            "gripper", validated_angle, clamp=False
        )
        do_send = self._should_send_to_hardware(send_to_hardware)

        self._robot_state.commanded_joints["gripper"] = validated_angle
        self._robot_state.calculated_target_joints["gripper"] = validated_angle
        self._robot_state.last_updated_at = _utc_now_iso()

        hardware_response: HardwareResponse | None = None
        if do_send:
            self._robot_state.is_moving = True
            try:
                hardware_response = self._hardware.send_joint_targets(
                    {"gripper": servo_angle},
                    speed=effective_speed,
                    source="JOINT",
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
                return GripperMoveResult(
                    angle_deg=validated_angle,
                    speed_deg_s=effective_speed,
                    sent_to_hardware=True,
                    hardware_response=hardware_response,
                )
            if hardware_response.status in (CommandStatus.REJECTED, CommandStatus.ERROR):
                self._robot_state.is_moving = False
                raise HardwareError(
                    f"Hardware rejected gripper command: {hardware_response.message}"
                )

        self._robot_state.estimated_joints["gripper"] = validated_angle
        self._robot_state.is_moving = False
        self._robot_state.last_updated_at = _utc_now_iso()
        self._logger.info("Gripper angle -> %.2f deg (hardware=%s)", validated_angle, do_send)
        return GripperMoveResult(
            angle_deg=validated_angle,
            speed_deg_s=effective_speed,
            sent_to_hardware=do_send,
            hardware_response=hardware_response,
        )

    def open_gripper(
        self,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> GripperMoveResult:
        return self.set_angle(
            self._robot_model.profile.gripper.open_angle_deg,
            speed_deg_s=speed_deg_s,
            send_to_hardware=send_to_hardware,
        )

    def close_gripper(
        self,
        speed_deg_s: float | None = None,
        send_to_hardware: bool | None = None,
    ) -> GripperMoveResult:
        return self.set_angle(
            self._robot_model.profile.gripper.close_angle_deg,
            speed_deg_s=speed_deg_s,
            send_to_hardware=send_to_hardware,
        )
