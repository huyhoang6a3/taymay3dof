from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator

from src.configuration.models import (
    CALIBRATION_STATUSES,
    CANONICAL_JOINTS,
    RobotProfile,
)
from src.utils.exceptions import ConfigurationError, ValidationError

MIN_I2C_ADDRESS = 0x03
MAX_I2C_ADDRESS = 0x77
MIN_SERVO_CHANNEL = 0
MAX_SERVO_CHANNEL = 15


@dataclass(frozen=True)
class WorkspaceChangeReport:
    has_significant_change: bool
    changed_fields: list[str]
    max_relative_delta: float
    max_reach_delta_mm: float
    warnings: list[str]


def _default_schema_path() -> Path:
    return Path(__file__).resolve().parents[2] / "configs" / "config_schema.json"


def _assert_finite(value: float, label: str) -> None:
    if not math.isfinite(value):
        raise ValidationError(f"Non-finite number in {label}: {value}")


def _parse_i2c_address(address_str: str) -> int:
    if not isinstance(address_str, str) or not address_str.lower().startswith("0x"):
        raise ValidationError(f"Invalid I2C address format: {address_str!r}")
    try:
        address = int(address_str, 16)
    except ValueError as exc:
        raise ValidationError(f"Invalid hex I2C address: {address_str!r}") from exc
    if address < MIN_I2C_ADDRESS or address > MAX_I2C_ADDRESS:
        raise ValidationError(
            f"I2C address {address_str} out of valid range 0x{MIN_I2C_ADDRESS:02X}..0x{MAX_I2C_ADDRESS:02X}"
        )
    return address


class ConfigValidator:
    def __init__(self, schema_path: Path | None = None) -> None:
        self._schema_path = Path(schema_path) if schema_path is not None else _default_schema_path()
        self._schema = self._load_schema()
        self._validator = Draft202012Validator(self._schema)

    def _load_schema(self) -> dict[str, Any]:
        if not self._schema_path.is_file():
            raise ConfigurationError(f"Config schema file not found: {self._schema_path}")
        try:
            raw = json.loads(self._schema_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to load config schema: {exc}") from exc
        if not isinstance(raw, dict):
            raise ConfigurationError("Config schema root must be a JSON object")
        return raw

    def validate_schema(self, data: dict[str, Any]) -> None:
        if not isinstance(data, dict):
            raise ValidationError("Profile payload must be a JSON object")
        errors = sorted(self._validator.iter_errors(data), key=lambda err: list(err.path))
        if errors:
            first = errors[0]
            location = ".".join(str(part) for part in first.path) or "<root>"
            raise ValidationError(f"Schema validation failed at '{location}': {first.message}")

    def validate_profile(self, profile_or_dict: RobotProfile | dict[str, Any]) -> RobotProfile:
        if isinstance(profile_or_dict, RobotProfile):
            raw_data = profile_or_dict.to_dict()
            profile = profile_or_dict
        elif isinstance(profile_or_dict, dict):
            raw_data = profile_or_dict
            self.validate_schema(raw_data)
            profile = RobotProfile.from_dict(raw_data)
        else:
            raise ValidationError("Expected RobotProfile or dict for profile validation")

        self.validate_schema(raw_data)
        self._validate_business_rules(profile)
        return profile

    def _validate_business_rules(self, profile: RobotProfile) -> None:
        if profile.calibration_status not in CALIBRATION_STATUSES:
            raise ValidationError(
                f"Invalid calibration_status {profile.calibration_status!r}; expected one of {CALIBRATION_STATUSES}"
            )

        self._validate_geometry(profile)
        self._validate_joints_and_relative(profile)
        self._validate_servos(profile)
        self._validate_gripper(profile)
        self._validate_motion_and_comm(profile)

    def _validate_geometry(self, profile: RobotProfile) -> None:
        geom = profile.geometry
        numeric_fields = {
            "base_height_mm": geom.base_height_mm,
            "base_radial_offset_mm": geom.base_radial_offset_mm,
            "link1_length_mm": geom.link1_length_mm,
            "link2_length_mm": geom.link2_length_mm,
            "rear_lever_length_mm": geom.rear_lever_length_mm,
            "parallel_link_length_mm": geom.parallel_link_length_mm,
            "wrist_horizontal_offset_mm": geom.wrist_horizontal_offset_mm,
            "wrist_vertical_offset_mm": geom.wrist_vertical_offset_mm,
        }
        for name, value in numeric_fields.items():
            _assert_finite(value, f"geometry.{name}")

        positive_fields = (
            "base_height_mm",
            "link1_length_mm",
            "link2_length_mm",
            "rear_lever_length_mm",
            "parallel_link_length_mm",
        )
        for name in positive_fields:
            if numeric_fields[name] <= 0.0:
                raise ValidationError(f"geometry.{name} must be strictly positive")

        if geom.wrist_horizontal_offset_mm < 0.0:
            raise ValidationError("geometry.wrist_horizontal_offset_mm cannot be negative")

        if len(geom.tcp_offset_mm) != 3:
            raise ValidationError("geometry.tcp_offset_mm must have 3 elements")
        for idx, value in enumerate(geom.tcp_offset_mm):
            _assert_finite(value, f"geometry.tcp_offset_mm[{idx}]")

    def _validate_joints_and_relative(self, profile: RobotProfile) -> None:
        if set(profile.joints.keys()) != set(CANONICAL_JOINTS):
            raise ValidationError(f"joints must contain exactly canonical joints {CANONICAL_JOINTS}")

        for joint_key, joint in profile.joints.items():
            if joint.name != joint_key:
                raise ValidationError(f"Joint key '{joint_key}' does not match joint.name '{joint.name}'")
            for val, label in (
                (joint.min_angle_deg, "min_angle_deg"),
                (joint.max_angle_deg, "max_angle_deg"),
                (joint.zero_offset_deg, "zero_offset_deg"),
                (joint.home_angle_deg, "home_angle_deg"),
                (joint.max_speed_deg_s, "max_speed_deg_s"),
                (joint.max_accel_deg_s2, "max_accel_deg_s2"),
            ):
                _assert_finite(val, f"joints.{joint_key}.{label}")
            if joint.min_angle_deg >= joint.max_angle_deg:
                raise ValidationError(f"joints.{joint_key}: min_angle_deg must be < max_angle_deg")
            if not (joint.min_angle_deg <= joint.home_angle_deg <= joint.max_angle_deg):
                raise ValidationError(f"joints.{joint_key}: home_angle_deg must be within [min_angle_deg, max_angle_deg]")
            if joint.direction not in (-1, 1):
                raise ValidationError(f"joints.{joint_key}: direction must be -1 or 1")
            if joint.max_speed_deg_s <= 0.0 or joint.max_accel_deg_s2 <= 0.0:
                raise ValidationError(f"joints.{joint_key}: speed and accel limits must be positive")

        rel = profile.relative_constraints
        _assert_finite(rel.elbow_minus_shoulder_min_deg, "relative_constraints.elbow_minus_shoulder_min_deg")
        _assert_finite(rel.elbow_minus_shoulder_max_deg, "relative_constraints.elbow_minus_shoulder_max_deg")
        if rel.elbow_minus_shoulder_min_deg >= rel.elbow_minus_shoulder_max_deg:
            raise ValidationError(
                "relative_constraints: elbow_minus_shoulder_min_deg must be < elbow_minus_shoulder_max_deg"
            )

        shoulder = profile.joints["shoulder"]
        elbow = profile.joints["elbow"]
        min_possible_diff = elbow.min_angle_deg - shoulder.max_angle_deg
        max_possible_diff = elbow.max_angle_deg - shoulder.min_angle_deg
        if max_possible_diff < rel.elbow_minus_shoulder_min_deg or min_possible_diff > rel.elbow_minus_shoulder_max_deg:
            raise ValidationError(
                "relative_constraints leaves no feasible (shoulder, elbow) region inside joint limits"
            )
        home_diff = elbow.home_angle_deg - shoulder.home_angle_deg
        if not (rel.elbow_minus_shoulder_min_deg <= home_diff <= rel.elbow_minus_shoulder_max_deg):
            raise ValidationError(
                f"Home pose elbow - shoulder ({home_diff:.2f} deg) violates relative_constraints"
            )

    def _validate_servos(self, profile: RobotProfile) -> None:
        if set(profile.servos.keys()) != set(CANONICAL_JOINTS):
            raise ValidationError(f"servos must contain exactly canonical joints {CANONICAL_JOINTS}")

        seen_channels: dict[tuple[int, int], str] = {}
        seen_raw_channels: dict[int, str] = {}
        for joint_key, servo in profile.servos.items():
            if not (MIN_SERVO_CHANNEL <= servo.channel <= MAX_SERVO_CHANNEL):
                raise ValidationError(f"servos.{joint_key}: channel {servo.channel} out of 0..15")
            addr_int = _parse_i2c_address(servo.pca9685_address)
            key_pair = (addr_int, servo.channel)
            if key_pair in seen_channels:
                raise ValidationError(
                    f"Duplicate PCA9685 channel {servo.channel} on {servo.pca9685_address} "
                    f"between '{seen_channels[key_pair]}' and '{joint_key}'"
                )
            if servo.channel in seen_raw_channels:
                raise ValidationError(
                    f"Duplicate PCA9685 channel {servo.channel} between "
                    f"'{seen_raw_channels[servo.channel]}' and '{joint_key}'"
                )
            seen_channels[key_pair] = joint_key
            seen_raw_channels[servo.channel] = joint_key

            if servo.pwm_frequency_hz <= 0:
                raise ValidationError(f"servos.{joint_key}: pwm_frequency_hz must be positive")
            period_us = 1_000_000.0 / servo.pwm_frequency_hz

            if servo.min_pulse_us <= 0 or servo.max_pulse_us <= 0:
                raise ValidationError(f"servos.{joint_key}: pulse bounds must be positive")
            if servo.min_pulse_us >= servo.max_pulse_us:
                raise ValidationError(f"servos.{joint_key}: min_pulse_us must be < max_pulse_us")
            if servo.max_pulse_us >= period_us:
                raise ValidationError(
                    f"servos.{joint_key}: max_pulse_us ({servo.max_pulse_us}) exceeds PWM period ({period_us:.1f} us)"
                )
            if not (servo.min_pulse_us <= servo.neutral_pulse_us <= servo.max_pulse_us):
                raise ValidationError(
                    f"servos.{joint_key}: neutral_pulse_us must be within [min_pulse_us, max_pulse_us]"
                )

            _assert_finite(servo.min_angle_deg, f"servos.{joint_key}.min_angle_deg")
            _assert_finite(servo.max_angle_deg, f"servos.{joint_key}.max_angle_deg")
            _assert_finite(servo.zero_offset_deg, f"servos.{joint_key}.zero_offset_deg")
            if servo.min_angle_deg >= servo.max_angle_deg:
                raise ValidationError(f"servos.{joint_key}: min_angle_deg must be < max_angle_deg")
            if servo.direction not in (-1, 1):
                raise ValidationError(f"servos.{joint_key}: direction must be -1 or 1")
            if not servo.servo_model.strip():
                raise ValidationError(f"servos.{joint_key}: servo_model cannot be empty")

            joint = profile.joints[joint_key]
            effective_dir = joint.direction * servo.direction
            for endpoint_name, joint_angle in (
                ("min_angle_deg", joint.min_angle_deg),
                ("max_angle_deg", joint.max_angle_deg),
            ):
                servo_angle = servo.zero_offset_deg + effective_dir * (joint_angle - joint.zero_offset_deg)
                if not (servo.min_angle_deg - 1e-9 <= servo_angle <= servo.max_angle_deg + 1e-9):
                    raise ValidationError(
                        f"joints.{joint_key}.{endpoint_name} ({joint_angle} deg) maps to servo angle "
                        f"{servo_angle:.2f} deg outside servo range [{servo.min_angle_deg}, {servo.max_angle_deg}]"
                    )

    def _validate_gripper(self, profile: RobotProfile) -> None:
        grip = profile.gripper
        for val, label in (
            (grip.open_angle_deg, "open_angle_deg"),
            (grip.close_angle_deg, "close_angle_deg"),
            (grip.min_angle_deg, "min_angle_deg"),
            (grip.max_angle_deg, "max_angle_deg"),
            (grip.speed_deg_s, "speed_deg_s"),
        ):
            _assert_finite(val, f"gripper.{label}")
        if grip.min_angle_deg >= grip.max_angle_deg:
            raise ValidationError("gripper: min_angle_deg must be < max_angle_deg")
        if not (grip.min_angle_deg <= grip.close_angle_deg <= grip.max_angle_deg):
            raise ValidationError("gripper: close_angle_deg must be within [min_angle_deg, max_angle_deg]")
        if not (grip.min_angle_deg <= grip.open_angle_deg <= grip.max_angle_deg):
            raise ValidationError("gripper: open_angle_deg must be within [min_angle_deg, max_angle_deg]")
        if math.isclose(grip.open_angle_deg, grip.close_angle_deg, abs_tol=1e-6):
            raise ValidationError("gripper: open_angle_deg and close_angle_deg must differ")
        if grip.speed_deg_s <= 0.0:
            raise ValidationError("gripper: speed_deg_s must be positive")
        grip_joint = profile.joints["gripper"]
        if grip.min_angle_deg < grip_joint.min_angle_deg or grip.max_angle_deg > grip_joint.max_angle_deg:
            raise ValidationError("gripper angle range must fit within joints.gripper limits")

    def _validate_motion_and_comm(self, profile: RobotProfile) -> None:
        motion = profile.motion
        _assert_finite(motion.default_speed_deg_s, "motion.default_speed_deg_s")
        _assert_finite(motion.update_rate_hz, "motion.update_rate_hz")
        if motion.default_speed_deg_s <= 0.0 or motion.update_rate_hz <= 0.0:
            raise ValidationError("motion.default_speed_deg_s and update_rate_hz must be positive")
        if not motion.cartesian_jog_steps_mm or any(v <= 0.0 or not math.isfinite(v) for v in motion.cartesian_jog_steps_mm):
            raise ValidationError("motion.cartesian_jog_steps_mm must contain positive finite numbers")
        if not motion.joint_jog_steps_deg or any(v <= 0.0 or not math.isfinite(v) for v in motion.joint_jog_steps_deg):
            raise ValidationError("motion.joint_jog_steps_deg must contain positive finite numbers")

        comm = profile.communication
        _assert_finite(comm.timeout_s, "communication.timeout_s")
        _assert_finite(comm.command_timeout_s, "communication.command_timeout_s")
        if comm.baudrate <= 0 or comm.timeout_s <= 0.0 or comm.command_timeout_s <= 0.0:
            raise ValidationError("communication baudrate and timeouts must be positive")

    def detect_workspace_changes(
        self,
        old_profile: RobotProfile,
        new_profile: RobotProfile,
        relative_threshold: float = 0.05,
        angle_threshold_deg: float = 5.0,
    ) -> WorkspaceChangeReport:
        changed_fields: list[str] = []
        warnings: list[str] = []
        max_rel_delta = 0.0

        geom_fields = (
            "base_height_mm",
            "base_radial_offset_mm",
            "link1_length_mm",
            "link2_length_mm",
            "rear_lever_length_mm",
            "parallel_link_length_mm",
            "wrist_horizontal_offset_mm",
            "wrist_vertical_offset_mm",
        )
        for field_name in geom_fields:
            old_val = getattr(old_profile.geometry, field_name)
            new_val = getattr(new_profile.geometry, field_name)
            if not math.isclose(old_val, new_val, abs_tol=1e-6):
                changed_fields.append(f"geometry.{field_name}")
                denom = max(abs(old_val), 1.0)
                rel_delta = abs(new_val - old_val) / denom
                max_rel_delta = max(max_rel_delta, rel_delta)
                if rel_delta >= relative_threshold:
                    warnings.append(
                        f"Geometry '{field_name}' changed by {rel_delta * 100:.1f}% ({old_val} -> {new_val} mm)"
                    )

        for idx, axis_name in enumerate(("x", "y", "z")):
            old_val = old_profile.geometry.tcp_offset_mm[idx]
            new_val = new_profile.geometry.tcp_offset_mm[idx]
            if not math.isclose(old_val, new_val, abs_tol=1e-6):
                changed_fields.append(f"geometry.tcp_offset_mm[{idx}]")
                denom = max(abs(old_val), 10.0)
                rel_delta = abs(new_val - old_val) / denom
                max_rel_delta = max(max_rel_delta, rel_delta)
                if abs(new_val - old_val) >= 2.0 or rel_delta >= relative_threshold:
                    warnings.append(
                        f"TCP offset {axis_name.upper()} changed ({old_val} -> {new_val} mm)"
                    )

        for joint_name in ("base", "shoulder", "elbow"):
            old_j = old_profile.joints[joint_name]
            new_j = new_profile.joints[joint_name]
            for bound in ("min_angle_deg", "max_angle_deg"):
                old_a = getattr(old_j, bound)
                new_a = getattr(new_j, bound)
                if not math.isclose(old_a, new_a, abs_tol=1e-6):
                    changed_fields.append(f"joints.{joint_name}.{bound}")
                    if abs(new_a - old_a) >= angle_threshold_deg:
                        warnings.append(
                            f"Joint '{joint_name}' {bound} changed ({old_a} -> {new_a} deg)"
                        )

        old_rel = old_profile.relative_constraints
        new_rel = new_profile.relative_constraints
        for bound in ("elbow_minus_shoulder_min_deg", "elbow_minus_shoulder_max_deg"):
            old_a = getattr(old_rel, bound)
            new_a = getattr(new_rel, bound)
            if not math.isclose(old_a, new_a, abs_tol=1e-6):
                changed_fields.append(f"relative_constraints.{bound}")
                if abs(new_a - old_a) >= angle_threshold_deg:
                    warnings.append(
                        f"Relative constraint '{bound}' changed ({old_a} -> {new_a} deg)"
                    )

        old_reach = (
            old_profile.geometry.base_radial_offset_mm
            + old_profile.geometry.link1_length_mm
            + old_profile.geometry.link2_length_mm
            + old_profile.geometry.wrist_horizontal_offset_mm
            + old_profile.geometry.tcp_offset_mm[0]
        )
        new_reach = (
            new_profile.geometry.base_radial_offset_mm
            + new_profile.geometry.link1_length_mm
            + new_profile.geometry.link2_length_mm
            + new_profile.geometry.wrist_horizontal_offset_mm
            + new_profile.geometry.tcp_offset_mm[0]
        )
        max_reach_delta_mm = abs(new_reach - old_reach)
        if max_reach_delta_mm >= 5.0:
            warnings.append(f"Nominal horizontal reach changed by {max_reach_delta_mm:.2f} mm")

        has_significant = bool(warnings)
        return WorkspaceChangeReport(
            has_significant_change=has_significant,
            changed_fields=changed_fields,
            max_relative_delta=max_rel_delta,
            max_reach_delta_mm=max_reach_delta_mm,
            warnings=warnings,
        )
