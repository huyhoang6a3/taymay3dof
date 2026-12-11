from copy import deepcopy
import json
from pathlib import Path
import shutil

import pytest

from src.configuration.config_manager import ConfigManager, DEFAULT_PROFILE_NAME
from src.configuration.config_validator import ConfigValidator
from src.configuration.models import AppConfig, CANONICAL_JOINTS, RobotProfile
from src.configuration.preset_manager import PresetManager
from src.utils.exceptions import ConfigurationError, JointLimitError, SafetyViolationError, ValidationError


def _setup_temp_workspace(project_root: Path, tmp_path: Path) -> tuple[Path, ConfigManager]:
    temp_root = tmp_path / "workspace"
    (temp_root / "configs" / "profiles").mkdir(parents=True, exist_ok=True)
    (temp_root / "data" / "presets").mkdir(parents=True, exist_ok=True)
    (temp_root / "data" / "logs").mkdir(parents=True, exist_ok=True)

    shutil.copyfile(project_root / "configs" / "app_config.json", temp_root / "configs" / "app_config.json")
    shutil.copyfile(project_root / "configs" / "config_schema.json", temp_root / "configs" / "config_schema.json")
    shutil.copyfile(
        project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
        temp_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
    )

    manager = ConfigManager(project_root=temp_root)
    return temp_root, manager


def test_default_config_and_schema_valid(project_root: Path) -> None:
    app_cfg_raw = json.loads((project_root / "configs" / "app_config.json").read_text(encoding="utf-8"))
    app_cfg = AppConfig.from_dict(app_cfg_raw)
    assert app_cfg.active_profile == DEFAULT_PROFILE_NAME
    assert not Path(app_cfg.profiles_dir).is_absolute()
    assert not Path(app_cfg.presets_dir).is_absolute()
    assert not Path(app_cfg.logs_dir).is_absolute()

    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    default_raw = json.loads(
        (project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json").read_text(encoding="utf-8")
    )
    profile = validator.validate_profile(default_raw)
    assert profile.profile_name == DEFAULT_PROFILE_NAME
    assert profile.calibration_status == "provisional"
    assert tuple(profile.joints.keys()) == CANONICAL_JOINTS
    assert tuple(profile.servos.keys()) == CANONICAL_JOINTS
    assert profile.geometry.base_height_mm == 95.0
    assert profile.geometry.link1_length_mm == 135.0
    assert profile.geometry.link2_length_mm == 147.0
    assert profile.geometry.rear_lever_length_mm == 50.0
    assert profile.geometry.parallel_link_length_mm == 135.0
    assert profile.geometry.wrist_horizontal_offset_mm == 35.0
    assert profile.geometry.tcp_offset_mm == [45.0, 0.0, -15.0]


def test_validator_rejects_invalid_schema_and_business_rules(project_root: Path) -> None:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    base_raw = json.loads(
        (project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json").read_text(encoding="utf-8")
    )

    missing_key = deepcopy(base_raw)
    del missing_key["geometry"]["link1_length_mm"]
    with pytest.raises(ValidationError):
        validator.validate_profile(missing_key)

    dup_channel = deepcopy(base_raw)
    dup_channel["servos"]["elbow"]["channel"] = 1
    with pytest.raises(ValidationError):
        validator.validate_profile(dup_channel)

    bad_i2c_low = deepcopy(base_raw)
    bad_i2c_low["servos"]["base"]["pca9685_address"] = "0x02"
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_i2c_low)

    bad_i2c_high = deepcopy(base_raw)
    bad_i2c_high["servos"]["base"]["pca9685_address"] = "0x78"
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_i2c_high)

    bad_pwm = deepcopy(base_raw)
    bad_pwm["servos"]["shoulder"]["min_pulse_us"] = 2000
    bad_pwm["servos"]["shoulder"]["max_pulse_us"] = 1000
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_pwm)

    bad_neutral = deepcopy(base_raw)
    bad_neutral["servos"]["shoulder"]["neutral_pulse_us"] = 2400
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_neutral)

    bad_angle = deepcopy(base_raw)
    bad_angle["joints"]["base"]["min_angle_deg"] = 50.0
    bad_angle["joints"]["base"]["max_angle_deg"] = 10.0
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_angle)

    bad_link = deepcopy(base_raw)
    bad_link["geometry"]["link2_length_mm"] = -10.0
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_link)

    bad_rel = deepcopy(base_raw)
    bad_rel["relative_constraints"]["elbow_minus_shoulder_min_deg"] = 20.0
    with pytest.raises(ValidationError):
        validator.validate_profile(bad_rel)


def test_workspace_change_detection(project_root: Path) -> None:
    validator = ConfigValidator(project_root / "configs" / "config_schema.json")
    default_raw = json.loads(
        (project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json").read_text(encoding="utf-8")
    )
    old_profile = validator.validate_profile(default_raw)
    same_profile = RobotProfile.from_dict(deepcopy(default_raw))
    no_change = validator.detect_workspace_changes(old_profile, same_profile)
    assert no_change.has_significant_change is False
    assert no_change.changed_fields == []

    modified = RobotProfile.from_dict(deepcopy(default_raw))
    modified.geometry.link1_length_mm = 160.0
    modified.joints["shoulder"].max_angle_deg = 120.0
    modified.servos["shoulder"].max_angle_deg = 120.0
    report = validator.detect_workspace_changes(old_profile, modified)
    assert report.has_significant_change is True
    assert "geometry.link1_length_mm" in report.changed_fields
    assert report.max_reach_delta_mm == pytest.approx(25.0)
    assert len(report.warnings) >= 2


def test_config_manager_lifecycle_backup_and_safety(project_root: Path, tmp_path: Path) -> None:
    temp_root, manager = _setup_temp_workspace(project_root, tmp_path)

    assert manager.list_profiles() == [DEFAULT_PROFILE_NAME]
    active = manager.get_active_profile()
    assert active.profile_name == DEFAULT_PROFILE_NAME

    created = manager.create_profile("EEZYbotARM_Mk2_Lab")
    assert created.profile_name == "EEZYbotARM_Mk2_Lab"
    assert created.calibration_status == "provisional"
    assert "EEZYbotARM_Mk2_Lab" in manager.list_profiles()

    duplicated = manager.duplicate_profile("EEZYbotARM_Mk2_Lab", "EEZYbotARM_Mk2_Calibrated")
    duplicated.calibration_status = "calibrated"
    duplicated.geometry.link1_length_mm = 136.5
    manager.save_profile(duplicated)

    with pytest.raises(SafetyViolationError):
        manager.switch_profile("EEZYbotARM_Mk2_Calibrated", robot_is_moving=True)

    with pytest.raises(SafetyViolationError):
        manager.apply_profile(duplicated, robot_is_moving=True)

    with pytest.raises(SafetyViolationError):
        manager.restore_default(robot_is_moving=True)

    switched = manager.switch_profile("EEZYbotARM_Mk2_Calibrated", robot_is_moving=False)
    assert switched.calibration_status == "calibrated"
    assert manager.get_active_profile_name() == "EEZYbotARM_Mk2_Calibrated"
    assert manager.has_backup(DEFAULT_PROFILE_NAME)

    with pytest.raises(SafetyViolationError):
        manager.save_profile(switched, robot_is_moving=True)

    switched.geometry.link1_length_mm = 145.0
    manager.save_profile(switched, robot_is_moving=False)
    assert manager.load_profile("EEZYbotARM_Mk2_Calibrated").geometry.link1_length_mm == pytest.approx(145.0)

    restored_backup = manager.restore_backup("EEZYbotARM_Mk2_Calibrated", robot_is_moving=False)
    assert restored_backup.geometry.link1_length_mm == pytest.approx(136.5)

    export_file = temp_root / "exports" / "exported_profile.json"
    manager.export_profile("EEZYbotARM_Mk2_Calibrated", export_file)
    assert export_file.is_file()

    imported = manager.import_profile(export_file, target_name="EEZYbotARM_Mk2_Imported")
    assert imported.profile_name == "EEZYbotARM_Mk2_Imported"

    with pytest.raises(ConfigurationError):
        manager.delete_profile("EEZYbotARM_Mk2_Calibrated")
    with pytest.raises(ConfigurationError):
        manager.delete_profile(DEFAULT_PROFILE_NAME)

    manager.delete_profile("EEZYbotARM_Mk2_Imported")
    assert "EEZYbotARM_Mk2_Imported" not in manager.list_profiles()

    restored_default = manager.restore_default(robot_is_moving=False)
    assert restored_default.profile_name == DEFAULT_PROFILE_NAME
    assert manager.get_active_profile_name() == DEFAULT_PROFILE_NAME


def test_preset_manager_crud_and_constraint_validation(project_root: Path, tmp_path: Path) -> None:
    _temp_root, manager = _setup_temp_workspace(project_root, tmp_path)
    profile = manager.get_active_profile()
    presets = PresetManager(presets_dir=manager.presets_dir)

    home = presets.create_preset(
        profile,
        "Home",
        {"base": 0.0, "shoulder": 90.0, "elbow": 90.0, "gripper": 30.0},
        description="Safe home pose",
    )
    assert home.name == "Home"
    assert presets.list_presets(profile) == ["Home"]

    with pytest.raises(JointLimitError):
        presets.create_preset(
            profile,
            "InvalidPose",
            {"base": 0.0, "shoulder": 130.0, "elbow": 40.0, "gripper": 30.0},
        )

    fetched = presets.get_preset(profile, "Home")
    assert fetched.angles["shoulder"] == pytest.approx(90.0)

    updated = presets.update_preset(
        profile,
        "Home",
        angles={"base": 15.0, "shoulder": 85.0, "elbow": 95.0, "gripper": 40.0},
        description="Updated pose",
    )
    assert updated.angles["base"] == pytest.approx(15.0)

    strict_profile = deepcopy(profile)
    strict_profile.joints["base"].max_angle_deg = 10.0
    with pytest.raises(JointLimitError):
        presets.get_preset(strict_profile, "Home", validate=True)

    presets.delete_preset(profile, "Home")
    assert presets.list_presets(profile) == []
