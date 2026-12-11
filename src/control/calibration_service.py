from copy import deepcopy
import logging
from pathlib import Path
from typing import Mapping, Sequence

from src.configuration.config_manager import ConfigManager
from src.configuration.models import CANONICAL_JOINTS, RobotProfile
from src.hardware.hardware_interface import CommandStatus, HardwareInterface, HardwareResponse
from src.hardware.protocol import (
    MAX_SERVO_CHANNEL,
    MAX_SERVO_PULSE_US,
    MIN_SERVO_CHANNEL,
    MIN_SERVO_PULSE_US,
)
from src.utils.exceptions import (
    EmergencyStopActiveError,
    HardwareError,
    SafetyViolationError,
    ValidationError,
)


REQUIRED_CALIBRATION_CHECKS = (
    "geometry_verified",
    "joint_limits_verified",
    "servo_pulses_verified",
    "home_pose_verified",
)


class CalibrationService:
    def __init__(
        self,
        config_manager: ConfigManager,
        hardware: HardwareInterface,
        logger: logging.Logger | None = None,
    ) -> None:
        self._config_manager = config_manager
        self._hardware = hardware
        self._logger = logger or logging.getLogger(__name__)

    def set_hardware(self, hardware: HardwareInterface) -> None:
        self._hardware = hardware

    def test_servo_pulse(self, channel: int, pulse_us: int) -> HardwareResponse:
        status = self._hardware.get_status()
        if status.is_estopped:
            raise EmergencyStopActiveError("Cannot test servo pulse while emergency stop is active")
        if not self._hardware.is_connected():
            raise SafetyViolationError("Cannot test servo pulse while hardware is disconnected")
        if not self._hardware.is_armed():
            raise SafetyViolationError("Cannot test servo pulse while hardware is disarmed")

        if isinstance(channel, bool) or not isinstance(channel, int):
            raise ValidationError(f"Servo channel must be an integer, got {channel!r}")
        if channel < MIN_SERVO_CHANNEL or channel > MAX_SERVO_CHANNEL:
            raise ValidationError(
                f"Servo channel {channel} out of range [{MIN_SERVO_CHANNEL}, {MAX_SERVO_CHANNEL}]"
            )

        if isinstance(pulse_us, bool) or not isinstance(pulse_us, int):
            raise ValidationError(f"Pulse width must be an integer, got {pulse_us!r}")
        if pulse_us < MIN_SERVO_PULSE_US or pulse_us > MAX_SERVO_PULSE_US:
            raise ValidationError(
                f"Pulse width {pulse_us} us out of hard safety bounds "
                f"[{MIN_SERVO_PULSE_US}, {MAX_SERVO_PULSE_US}] us"
            )

        response = self._hardware.send_servo_pulse(channel, pulse_us)
        if response.status in (CommandStatus.REJECTED, CommandStatus.ERROR):
            raise HardwareError(f"Hardware rejected servo pulse: {response.message}")
        self._logger.info("Calibration servo test pulse CH%d -> %d us", channel, pulse_us)
        return response

    def disable_pwm(self, channel: int | None = None) -> HardwareResponse:
        if not self._hardware.is_connected():
            raise SafetyViolationError("Cannot disable PWM while hardware is disconnected")
        disable_fn = getattr(self._hardware, "disable_pwm", None)
        if disable_fn is None:
            raise HardwareError("Active hardware driver does not support disable_pwm")
        return disable_fn(channel)

    def sync_servo_to_hardware(self, profile: RobotProfile, joint_name: str) -> HardwareResponse | None:
        if joint_name not in profile.servos:
            raise ValidationError(f"Unknown servo '{joint_name}'")
        if not self._hardware.is_connected():
            return None
        config_fn = getattr(self._hardware, "configure_servo", None)
        if config_fn is None:
            return None
        servo = profile.servos[joint_name]
        return config_fn(
            channel=servo.channel,
            min_pulse_us=servo.min_pulse_us,
            max_pulse_us=servo.max_pulse_us,
            neutral_pulse_us=servo.neutral_pulse_us,
            min_angle_deg=servo.min_angle_deg,
            max_angle_deg=servo.max_angle_deg,
            direction=servo.direction,
            pwm_freq_hz=servo.pwm_frequency_hz,
            joint=joint_name,
        )

    def update_servo_calibration(
        self,
        profile: RobotProfile,
        joint_name: str,
        *,
        channel: int | None = None,
        pca9685_address: str | None = None,
        pwm_frequency_hz: int | None = None,
        min_pulse_us: int | None = None,
        max_pulse_us: int | None = None,
        neutral_pulse_us: int | None = None,
        min_angle_deg: float | None = None,
        max_angle_deg: float | None = None,
        direction: int | None = None,
        zero_offset_deg: float | None = None,
        servo_model: str | None = None,
        sync_hardware: bool = False,
    ) -> RobotProfile:
        if joint_name not in CANONICAL_JOINTS or joint_name not in profile.servos:
            raise ValidationError(f"Unknown servo joint '{joint_name}'")

        updated = deepcopy(profile)
        servo = updated.servos[joint_name]
        if channel is not None:
            servo.channel = channel
        if pca9685_address is not None:
            servo.pca9685_address = pca9685_address
        if pwm_frequency_hz is not None:
            servo.pwm_frequency_hz = pwm_frequency_hz
        if min_pulse_us is not None:
            servo.min_pulse_us = min_pulse_us
        if max_pulse_us is not None:
            servo.max_pulse_us = max_pulse_us
        if neutral_pulse_us is not None:
            servo.neutral_pulse_us = neutral_pulse_us
        if min_angle_deg is not None:
            servo.min_angle_deg = float(min_angle_deg)
        if max_angle_deg is not None:
            servo.max_angle_deg = float(max_angle_deg)
        if direction is not None:
            servo.direction = direction
        if zero_offset_deg is not None:
            servo.zero_offset_deg = float(zero_offset_deg)
        if servo_model is not None:
            servo.servo_model = servo_model

        updated.calibration_status = "in_progress"
        validated = self._config_manager.validator.validate_profile(updated)
        if sync_hardware:
            self.sync_servo_to_hardware(validated, joint_name)
        self._logger.info("Updated servo calibration for '%s'", joint_name)
        return validated

    def update_joint_calibration(
        self,
        profile: RobotProfile,
        joint_name: str,
        *,
        min_angle_deg: float | None = None,
        max_angle_deg: float | None = None,
        zero_offset_deg: float | None = None,
        direction: int | None = None,
        home_angle_deg: float | None = None,
        max_speed_deg_s: float | None = None,
        max_accel_deg_s2: float | None = None,
        enabled: bool | None = None,
        elbow_minus_shoulder_min_deg: float | None = None,
        elbow_minus_shoulder_max_deg: float | None = None,
    ) -> RobotProfile:
        if joint_name not in CANONICAL_JOINTS or joint_name not in profile.joints:
            raise ValidationError(f"Unknown joint '{joint_name}'")

        updated = deepcopy(profile)
        joint = updated.joints[joint_name]
        if min_angle_deg is not None:
            joint.min_angle_deg = float(min_angle_deg)
        if max_angle_deg is not None:
            joint.max_angle_deg = float(max_angle_deg)
        if zero_offset_deg is not None:
            joint.zero_offset_deg = float(zero_offset_deg)
        if direction is not None:
            joint.direction = direction
        if home_angle_deg is not None:
            joint.home_angle_deg = float(home_angle_deg)
        if max_speed_deg_s is not None:
            joint.max_speed_deg_s = float(max_speed_deg_s)
        if max_accel_deg_s2 is not None:
            joint.max_accel_deg_s2 = float(max_accel_deg_s2)
        if enabled is not None:
            joint.enabled = bool(enabled)

        if elbow_minus_shoulder_min_deg is not None:
            updated.relative_constraints.elbow_minus_shoulder_min_deg = float(
                elbow_minus_shoulder_min_deg
            )
        if elbow_minus_shoulder_max_deg is not None:
            updated.relative_constraints.elbow_minus_shoulder_max_deg = float(
                elbow_minus_shoulder_max_deg
            )

        updated.calibration_status = "in_progress"
        validated = self._config_manager.validator.validate_profile(updated)
        self._logger.info("Updated joint calibration for '%s'", joint_name)
        return validated

    def update_geometry(
        self,
        profile: RobotProfile,
        *,
        base_height_mm: float | None = None,
        base_radial_offset_mm: float | None = None,
        link1_length_mm: float | None = None,
        link2_length_mm: float | None = None,
        rear_lever_length_mm: float | None = None,
        parallel_link_length_mm: float | None = None,
        wrist_horizontal_offset_mm: float | None = None,
        wrist_vertical_offset_mm: float | None = None,
        tcp_offset_mm: Sequence[float] | None = None,
    ) -> RobotProfile:
        updated = deepcopy(profile)
        geom = updated.geometry
        if base_height_mm is not None:
            geom.base_height_mm = float(base_height_mm)
        if base_radial_offset_mm is not None:
            geom.base_radial_offset_mm = float(base_radial_offset_mm)
        if link1_length_mm is not None:
            geom.link1_length_mm = float(link1_length_mm)
        if link2_length_mm is not None:
            geom.link2_length_mm = float(link2_length_mm)
        if rear_lever_length_mm is not None:
            geom.rear_lever_length_mm = float(rear_lever_length_mm)
        if parallel_link_length_mm is not None:
            geom.parallel_link_length_mm = float(parallel_link_length_mm)
        if wrist_horizontal_offset_mm is not None:
            geom.wrist_horizontal_offset_mm = float(wrist_horizontal_offset_mm)
        if wrist_vertical_offset_mm is not None:
            geom.wrist_vertical_offset_mm = float(wrist_vertical_offset_mm)
        if tcp_offset_mm is not None:
            if len(tcp_offset_mm) != 3:
                raise ValidationError("tcp_offset_mm must have exactly 3 elements")
            geom.tcp_offset_mm = [float(v) for v in tcp_offset_mm]

        updated.calibration_status = "in_progress"
        validated = self._config_manager.validator.validate_profile(updated)
        self._logger.info("Updated geometry calibration for profile '%s'", validated.profile_name)
        return validated

    def mark_calibrated(
        self,
        profile: RobotProfile,
        confirmed_checks: Mapping[str, bool] | Sequence[str],
    ) -> RobotProfile:
        if isinstance(confirmed_checks, Mapping):
            missing = [key for key in REQUIRED_CALIBRATION_CHECKS if key not in confirmed_checks]
            if missing:
                raise ValidationError(
                    f"Missing required calibration checks: {', '.join(missing)}"
                )
            failed = [key for key, passed in confirmed_checks.items() if not bool(passed)]
            if failed:
                raise SafetyViolationError(
                    f"Calibration checks not confirmed: {', '.join(sorted(failed))}"
                )
        elif isinstance(confirmed_checks, (list, tuple, set, frozenset)):
            checked_set = set(confirmed_checks)
            missing = [key for key in REQUIRED_CALIBRATION_CHECKS if key not in checked_set]
            if missing:
                raise SafetyViolationError(
                    f"Calibration checks not confirmed: {', '.join(missing)}"
                )
        else:
            raise ValidationError("confirmed_checks must be a mapping or sequence of check names")

        updated = deepcopy(profile)
        updated.calibration_status = "calibrated"
        validated = self._config_manager.validator.validate_profile(updated)
        self._logger.info("Profile '%s' marked as calibrated", validated.profile_name)
        return validated

    def save_to_profile(
        self,
        profile: RobotProfile,
        robot_is_moving: bool = False,
        apply_active: bool = False,
    ) -> Path:
        validated = self._config_manager.validator.validate_profile(profile)
        if apply_active:
            self._config_manager.apply_profile(validated, robot_is_moving=robot_is_moving)
            return self._config_manager.profiles_dir / f"{validated.profile_name}.json"
        return self._config_manager.save_profile(validated, robot_is_moving=robot_is_moving)
