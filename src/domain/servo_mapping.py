import math
from typing import Mapping

from src.configuration.models import JointConfig, RobotProfile, ServoConfig
from src.utils.exceptions import JointLimitError, ValidationError

PCA9685_RESOLUTION = 4096
PCA9685_MAX_TICK = PCA9685_RESOLUTION - 1


def _as_finite_float(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValidationError(f"Expected finite numeric value for '{label}', got {value!r}")
    return float(value)


def _as_int(value: int, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValidationError(f"Expected integer value for '{label}', got {value!r}")
    return int(value)


class ServoMapper:
    def __init__(
        self,
        servos: Mapping[str, ServoConfig],
        joints: Mapping[str, JointConfig] | None = None,
    ) -> None:
        if not servos:
            raise ValidationError("ServoMapper requires at least one ServoConfig")
        self._servos = dict(servos)
        self._joints = dict(joints) if joints is not None else {}

        for name, servo in self._servos.items():
            if servo.min_angle_deg >= servo.max_angle_deg:
                raise ValidationError(f"servos.{name}: min_angle_deg must be < max_angle_deg")
            if servo.min_pulse_us >= servo.max_pulse_us:
                raise ValidationError(f"servos.{name}: min_pulse_us must be < max_pulse_us")
            if servo.direction not in (-1, 1):
                raise ValidationError(f"servos.{name}: direction must be -1 or 1")
            if servo.pwm_frequency_hz <= 0:
                raise ValidationError(f"servos.{name}: pwm_frequency_hz must be positive")

    @classmethod
    def from_profile(cls, profile: RobotProfile) -> "ServoMapper":
        return cls(servos=profile.servos, joints=profile.joints)

    def get_servo_config(self, joint_name: str) -> ServoConfig:
        if joint_name not in self._servos:
            raise ValidationError(f"Unknown servo joint '{joint_name}'")
        return self._servos[joint_name]

    def get_channel(self, joint_name: str) -> int:
        return self.get_servo_config(joint_name).channel

    def _effective_direction_and_zero(self, joint_name: str) -> tuple[int, float]:
        servo = self.get_servo_config(joint_name)
        joint = self._joints.get(joint_name)
        if joint is None:
            return servo.direction, 0.0
        return joint.direction * servo.direction, joint.zero_offset_deg

    def joint_angle_to_servo_angle(
        self,
        joint_name: str,
        joint_angle_deg: float,
        clamp: bool = False,
    ) -> float:
        servo = self.get_servo_config(joint_name)
        angle = _as_finite_float(joint_angle_deg, f"{joint_name}.joint_angle_deg")
        joint = self._joints.get(joint_name)
        if joint is not None:
            if angle < joint.min_angle_deg or angle > joint.max_angle_deg:
                if clamp:
                    angle = max(joint.min_angle_deg, min(joint.max_angle_deg, angle))
                else:
                    raise JointLimitError(
                        f"Joint '{joint_name}' angle {angle:.2f} deg outside joint limits "
                        f"[{joint.min_angle_deg:.2f}, {joint.max_angle_deg:.2f}] deg"
                    )

        effective_dir, joint_zero = self._effective_direction_and_zero(joint_name)
        servo_angle = servo.zero_offset_deg + effective_dir * (angle - joint_zero)
        if servo_angle < servo.min_angle_deg or servo_angle > servo.max_angle_deg:
            if clamp:
                servo_angle = max(servo.min_angle_deg, min(servo.max_angle_deg, servo_angle))
            else:
                raise JointLimitError(
                    f"Servo '{joint_name}' angle {servo_angle:.2f} deg outside servo limits "
                    f"[{servo.min_angle_deg:.2f}, {servo.max_angle_deg:.2f}] deg"
                )
        return float(servo_angle)

    def servo_angle_to_joint_angle(
        self,
        joint_name: str,
        servo_angle_deg: float,
        clamp: bool = False,
    ) -> float:
        servo = self.get_servo_config(joint_name)
        servo_angle = _as_finite_float(servo_angle_deg, f"{joint_name}.servo_angle_deg")
        if servo_angle < servo.min_angle_deg or servo_angle > servo.max_angle_deg:
            if clamp:
                servo_angle = max(servo.min_angle_deg, min(servo.max_angle_deg, servo_angle))
            else:
                raise JointLimitError(
                    f"Servo '{joint_name}' angle {servo_angle:.2f} deg outside servo limits "
                    f"[{servo.min_angle_deg:.2f}, {servo.max_angle_deg:.2f}] deg"
                )

        effective_dir, joint_zero = self._effective_direction_and_zero(joint_name)
        joint_angle = joint_zero + effective_dir * (servo_angle - servo.zero_offset_deg)
        joint = self._joints.get(joint_name)
        if joint is not None:
            if joint_angle < joint.min_angle_deg or joint_angle > joint.max_angle_deg:
                if clamp:
                    joint_angle = max(joint.min_angle_deg, min(joint.max_angle_deg, joint_angle))
                else:
                    raise JointLimitError(
                        f"Joint '{joint_name}' angle {joint_angle:.2f} deg outside joint limits "
                        f"[{joint.min_angle_deg:.2f}, {joint.max_angle_deg:.2f}] deg"
                    )
        return float(joint_angle)

    def joint_angle_to_pulse_us(
        self,
        joint_name: str,
        joint_angle_deg: float,
        clamp: bool = False,
    ) -> int:
        servo = self.get_servo_config(joint_name)
        servo_angle = self.joint_angle_to_servo_angle(joint_name, joint_angle_deg, clamp=clamp)
        span_angle = servo.max_angle_deg - servo.min_angle_deg
        ratio = (servo_angle - servo.min_angle_deg) / span_angle
        pulse_float = servo.min_pulse_us + ratio * (servo.max_pulse_us - servo.min_pulse_us)
        pulse_us = int(round(pulse_float))
        if pulse_us < servo.min_pulse_us or pulse_us > servo.max_pulse_us:
            if clamp:
                pulse_us = max(servo.min_pulse_us, min(servo.max_pulse_us, pulse_us))
            else:
                raise ValidationError(
                    f"Pulse {pulse_us} us outside [{servo.min_pulse_us}, {servo.max_pulse_us}] us"
                )
        return pulse_us

    def pulse_us_to_joint_angle(
        self,
        joint_name: str,
        pulse_us: float,
        clamp: bool = False,
    ) -> float:
        servo = self.get_servo_config(joint_name)
        pulse = _as_finite_float(pulse_us, f"{joint_name}.pulse_us")
        if pulse < servo.min_pulse_us or pulse > servo.max_pulse_us:
            if clamp:
                pulse = max(float(servo.min_pulse_us), min(float(servo.max_pulse_us), pulse))
            else:
                raise ValidationError(
                    f"Pulse {pulse} us for '{joint_name}' outside [{servo.min_pulse_us}, {servo.max_pulse_us}] us"
                )

        span_pulse = float(servo.max_pulse_us - servo.min_pulse_us)
        ratio = (pulse - servo.min_pulse_us) / span_pulse
        servo_angle = servo.min_angle_deg + ratio * (servo.max_angle_deg - servo.min_angle_deg)
        return self.servo_angle_to_joint_angle(joint_name, servo_angle, clamp=clamp)

    def pulse_us_to_pca9685_tick(
        self,
        pulse_us: float,
        pwm_frequency_hz: int = 50,
        clamp: bool = False,
    ) -> int:
        pulse = _as_finite_float(pulse_us, "pulse_us")
        freq = _as_int(pwm_frequency_hz, "pwm_frequency_hz")
        if freq <= 0:
            raise ValidationError(f"pwm_frequency_hz must be positive, got {freq}")
        period_us = 1_000_000.0 / freq
        if not clamp and (pulse < 0.0 or pulse >= period_us):
            raise ValidationError(f"Pulse {pulse} us outside valid PWM period [0, {period_us:.2f}) us")
        tick = int(round((pulse / period_us) * PCA9685_RESOLUTION))
        if clamp:
            return max(0, min(PCA9685_MAX_TICK, tick))
        if tick < 0 or tick > PCA9685_MAX_TICK:
            raise ValidationError(f"PCA9685 tick {tick} outside valid 12-bit range 0..{PCA9685_MAX_TICK}")
        return tick

    def pca9685_tick_to_pulse_us(
        self,
        tick: int,
        pwm_frequency_hz: int = 50,
    ) -> float:
        tick_int = _as_int(tick, "tick")
        freq = _as_int(pwm_frequency_hz, "pwm_frequency_hz")
        if freq <= 0:
            raise ValidationError(f"pwm_frequency_hz must be positive, got {freq}")
        if tick_int < 0 or tick_int > PCA9685_MAX_TICK:
            raise ValidationError(f"PCA9685 tick {tick_int} outside valid 12-bit range 0..{PCA9685_MAX_TICK}")
        period_us = 1_000_000.0 / freq
        return (tick_int / float(PCA9685_RESOLUTION)) * period_us

    def joint_angle_to_pca9685_tick(
        self,
        joint_name: str,
        joint_angle_deg: float,
        clamp: bool = False,
    ) -> int:
        servo = self.get_servo_config(joint_name)
        pulse_us = self.joint_angle_to_pulse_us(joint_name, joint_angle_deg, clamp=clamp)
        return self.pulse_us_to_pca9685_tick(
            pulse_us,
            pwm_frequency_hz=servo.pwm_frequency_hz,
            clamp=clamp,
        )

    def pca9685_tick_to_joint_angle(
        self,
        joint_name: str,
        tick: int,
        clamp: bool = False,
    ) -> float:
        servo = self.get_servo_config(joint_name)
        pulse_us = self.pca9685_tick_to_pulse_us(tick, pwm_frequency_hz=servo.pwm_frequency_hz)
        return self.pulse_us_to_joint_angle(joint_name, pulse_us, clamp=clamp)

    def map_joints_to_pulses(
        self,
        angles_deg: Mapping[str, float],
        clamp: bool = False,
    ) -> dict[int, int]:
        pulses_by_channel: dict[int, int] = {}
        for joint_name, angle_deg in angles_deg.items():
            servo = self.get_servo_config(joint_name)
            pulses_by_channel[servo.channel] = self.joint_angle_to_pulse_us(
                joint_name, angle_deg, clamp=clamp
            )
        return pulses_by_channel
