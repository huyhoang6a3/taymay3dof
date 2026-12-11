import json
from pathlib import Path

import pytest

from src.configuration.config_validator import ConfigValidator
from src.configuration.models import JointConfig, ServoConfig
from src.domain.servo_mapping import ServoMapper
from src.utils.exceptions import JointLimitError, ValidationError


def _load_default_mapper(project_root: Path) -> ServoMapper:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    raw = json.loads(
        (project_root / "configs" / "profiles" / "EEZYbotARM_Mk2_Default.json").read_text(encoding="utf-8")
    )
    profile = validator.validate_profile(raw)
    return ServoMapper.from_profile(profile)


def test_bidirectional_joint_servo_and_pulse_mapping(project_root: Path) -> None:
    mapper = _load_default_mapper(project_root)

    assert mapper.joint_angle_to_servo_angle("base", 0.0) == pytest.approx(90.0)
    assert mapper.joint_angle_to_servo_angle("base", -90.0) == pytest.approx(0.0)
    assert mapper.joint_angle_to_servo_angle("base", 90.0) == pytest.approx(180.0)
    assert mapper.servo_angle_to_joint_angle("base", 90.0) == pytest.approx(0.0)
    assert mapper.servo_angle_to_joint_angle("base", 45.0) == pytest.approx(-45.0)

    assert mapper.joint_angle_to_pulse_us("base", 0.0) == 1500
    assert mapper.joint_angle_to_pulse_us("base", -90.0) == 600
    assert mapper.joint_angle_to_pulse_us("base", 90.0) == 2400
    assert mapper.pulse_us_to_joint_angle("base", 1500) == pytest.approx(0.0)

    for joint_name, test_angle in (("base", 27.5), ("shoulder", 90.0), ("elbow", 110.0), ("gripper", 45.0)):
        pulse = mapper.joint_angle_to_pulse_us(joint_name, test_angle)
        recovered = mapper.pulse_us_to_joint_angle(joint_name, pulse)
        assert recovered == pytest.approx(test_angle, abs=0.15)


def test_reversed_direction_and_nonzero_joint_offset() -> None:
    joint = JointConfig(
        name="shoulder",
        joint_type="revolute",
        min_angle_deg=20.0,
        max_angle_deg=120.0,
        zero_offset_deg=10.0,
        direction=-1,
        home_angle_deg=70.0,
        max_speed_deg_s=30.0,
        max_accel_deg_s2=60.0,
        enabled=True,
    )
    servo = ServoConfig(
        channel=1,
        pca9685_address="0x40",
        pwm_frequency_hz=50,
        min_pulse_us=600,
        max_pulse_us=2400,
        neutral_pulse_us=1500,
        min_angle_deg=0.0,
        max_angle_deg=180.0,
        direction=1,
        zero_offset_deg=120.0,
        servo_model="MG995",
    )
    mapper = ServoMapper(servos={"shoulder": servo}, joints={"shoulder": joint})

    servo_angle = mapper.joint_angle_to_servo_angle("shoulder", 70.0)
    assert servo_angle == pytest.approx(60.0)
    assert mapper.servo_angle_to_joint_angle("shoulder", servo_angle) == pytest.approx(70.0)

    pulse = mapper.joint_angle_to_pulse_us("shoulder", 70.0)
    assert mapper.pulse_us_to_joint_angle("shoulder", pulse) == pytest.approx(70.0, abs=0.15)


def test_pca9685_12bit_tick_conversions_and_safety_limits(project_root: Path) -> None:
    mapper = _load_default_mapper(project_root)

    tick_1500 = mapper.pulse_us_to_pca9685_tick(1500, pwm_frequency_hz=50)
    assert tick_1500 == 307
    recovered_us = mapper.pca9685_tick_to_pulse_us(tick_1500, pwm_frequency_hz=50)
    assert recovered_us == pytest.approx(1499.0234, abs=0.01)
    assert mapper.pulse_us_to_pca9685_tick(recovered_us, pwm_frequency_hz=50) == tick_1500

    tick_via_angle = mapper.joint_angle_to_pca9685_tick("base", 0.0)
    assert tick_via_angle == 307
    assert mapper.pca9685_tick_to_joint_angle("base", tick_via_angle) == pytest.approx(0.0, abs=0.2)

    with pytest.raises(JointLimitError):
        mapper.joint_angle_to_pulse_us("base", 120.0, clamp=False)
    assert mapper.joint_angle_to_pulse_us("base", 120.0, clamp=True) == 2400

    with pytest.raises(ValidationError):
        mapper.pulse_us_to_joint_angle("base", 2600, clamp=False)
    assert mapper.pulse_us_to_joint_angle("base", 2600, clamp=True) == pytest.approx(90.0)

    with pytest.raises(ValidationError):
        mapper.pulse_us_to_pca9685_tick(25000, pwm_frequency_hz=50, clamp=False)
    assert mapper.pulse_us_to_pca9685_tick(25000, pwm_frequency_hz=50, clamp=True) == 4095

    with pytest.raises(ValidationError):
        mapper.pca9685_tick_to_pulse_us(4096, pwm_frequency_hz=50)

    pulses = mapper.map_joints_to_pulses({"base": 0.0, "gripper": 10.0})
    assert pulses == {0: 1500, 3: 800}
