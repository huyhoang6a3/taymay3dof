from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import shutil

from src.configuration.config_validator import ConfigValidator, WorkspaceChangeReport
from src.configuration.models import AppConfig, RobotProfile
from src.utils.exceptions import ConfigurationError, SafetyViolationError

DEFAULT_PROFILE_NAME = "EEZYbotARM_Mk2_Default"
_SAFE_NAME_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")


def _default_project_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _validate_profile_name(profile_name: str) -> str:
    if not isinstance(profile_name, str) or not _SAFE_NAME_PATTERN.match(profile_name):
        raise ConfigurationError(f"Invalid profile name: {profile_name!r}")
    if ".." in profile_name:
        raise ConfigurationError(f"Invalid profile name: {profile_name!r}")
    return profile_name


class ConfigManager:
    def __init__(
        self,
        app_config_path: Path | None = None,
        validator: ConfigValidator | None = None,
        project_root: Path | None = None,
        default_template_path: Path | None = None,
    ) -> None:
        self._project_root = Path(project_root) if project_root is not None else _default_project_root()
        self._app_config_path = (
            Path(app_config_path)
            if app_config_path is not None
            else self._project_root / "configs" / "app_config.json"
        )
        self._validator = validator if validator is not None else ConfigValidator(
            schema_path=self._project_root / "configs" / "config_schema.json"
        )
        self._default_template_path = (
            Path(default_template_path)
            if default_template_path is not None
            else self._project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json"
        )
        self._app_config = self.load_app_config()

    def _resolve_dir(self, path_value: str) -> Path:
        candidate = Path(path_value)
        if candidate.is_absolute():
            return candidate
        return self._project_root / candidate

    @property
    def app_config(self) -> AppConfig:
        return self._app_config

    @property
    def profiles_dir(self) -> Path:
        path = self._resolve_dir(self._app_config.profiles_dir)
        path.mkdir(parents=True, exist_ok=True)
        return path

    @property
    def presets_dir(self) -> Path:
        path = self._resolve_dir(self._app_config.presets_dir)
        path.mkdir(parents=True, exist_ok=True)
        return path

    @property
    def logs_dir(self) -> Path:
        path = self._resolve_dir(self._app_config.logs_dir)
        path.mkdir(parents=True, exist_ok=True)
        return path

    @property
    def backups_dir(self) -> Path:
        path = self.profiles_dir / ".backups"
        path.mkdir(parents=True, exist_ok=True)
        return path

    @property
    def validator(self) -> ConfigValidator:
        return self._validator

    def _profile_path(self, profile_name: str) -> Path:
        safe_name = _validate_profile_name(profile_name)
        return self.profiles_dir / f"{safe_name}.json"

    def _backup_path(self, profile_name: str) -> Path:
        safe_name = _validate_profile_name(profile_name)
        return self.backups_dir / f"{safe_name}.backup.json"

    def _previous_active_marker(self) -> Path:
        return self.backups_dir / "_previous_active.txt"

    def load_app_config(self) -> AppConfig:
        if not self._app_config_path.is_file():
            raise ConfigurationError(f"App config file not found: {self._app_config_path}")
        try:
            raw = json.loads(self._app_config_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to read app config: {exc}") from exc
        config = AppConfig.from_dict(raw)
        _validate_profile_name(config.active_profile)
        self._app_config = config
        return config

    def save_app_config(self, app_config: AppConfig | None = None) -> None:
        target = app_config if app_config is not None else self._app_config
        _validate_profile_name(target.active_profile)
        self._app_config_path.parent.mkdir(parents=True, exist_ok=True)
        self._app_config_path.write_text(
            json.dumps(target.to_dict(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        self._app_config = target

    def list_profiles(self) -> list[str]:
        return sorted(path.stem for path in self.profiles_dir.glob("*.json") if path.is_file())

    def get_active_profile_name(self) -> str:
        return self._app_config.active_profile

    def get_active_profile(self) -> RobotProfile:
        return self.load_profile(self._app_config.active_profile)

    def load_profile(self, profile_name: str) -> RobotProfile:
        path = self._profile_path(profile_name)
        if not path.is_file():
            raise ConfigurationError(f"Profile '{profile_name}' not found at {path}")
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to read profile '{profile_name}': {exc}") from exc
        profile = self._validator.validate_profile(raw)
        if profile.profile_name != profile_name:
            raise ConfigurationError(
                f"Profile file '{path.name}' declares mismatched profile_name '{profile.profile_name}'"
            )
        return profile

    def _create_backup_if_exists(self, profile_name: str) -> Path | None:
        source = self._profile_path(profile_name)
        if not source.is_file():
            return None
        backup = self._backup_path(profile_name)
        shutil.copyfile(source, backup)
        return backup

    def has_backup(self, profile_name: str | None = None) -> bool:
        target_name = profile_name if profile_name is not None else self._app_config.active_profile
        return self._backup_path(target_name).is_file() or (
            profile_name is None and self._previous_active_marker().is_file()
        )

    def save_profile(
        self,
        profile: RobotProfile,
        robot_is_moving: bool = False,
        update_timestamp: bool = True,
    ) -> Path:
        _validate_profile_name(profile.profile_name)
        if robot_is_moving and profile.profile_name == self._app_config.active_profile:
            raise SafetyViolationError("Cannot modify or apply active profile while robot is moving")

        to_save = deepcopy(profile)
        if update_timestamp:
            to_save.updated_at = _utc_now_iso()
        validated = self._validator.validate_profile(to_save)

        target_path = self._profile_path(validated.profile_name)
        self._create_backup_if_exists(validated.profile_name)
        target_path.write_text(
            json.dumps(validated.to_dict(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return target_path

    def create_profile(
        self,
        profile_name: str,
        base_profile: RobotProfile | str | None = None,
        calibration_status: str = "provisional",
    ) -> RobotProfile:
        safe_name = _validate_profile_name(profile_name)
        if self._profile_path(safe_name).exists():
            raise ConfigurationError(f"Profile '{safe_name}' already exists")

        if isinstance(base_profile, RobotProfile):
            source = deepcopy(base_profile)
        elif isinstance(base_profile, str):
            source = self.load_profile(base_profile)
        else:
            source = self.get_active_profile()

        source.profile_name = safe_name
        source.calibration_status = calibration_status
        source.updated_at = _utc_now_iso()
        self.save_profile(source, robot_is_moving=False, update_timestamp=False)
        return source

    def duplicate_profile(self, source_name: str, target_name: str) -> RobotProfile:
        safe_target = _validate_profile_name(target_name)
        if self._profile_path(safe_target).exists():
            raise ConfigurationError(f"Target profile '{safe_target}' already exists")
        source = self.load_profile(source_name)
        duplicated = deepcopy(source)
        duplicated.profile_name = safe_target
        duplicated.updated_at = _utc_now_iso()
        self.save_profile(duplicated, robot_is_moving=False, update_timestamp=False)
        return duplicated

    def delete_profile(self, profile_name: str) -> None:
        safe_name = _validate_profile_name(profile_name)
        if safe_name == self._app_config.active_profile:
            raise ConfigurationError(f"Cannot delete active profile '{safe_name}'")
        if safe_name == DEFAULT_PROFILE_NAME:
            raise ConfigurationError(f"Cannot delete default profile '{DEFAULT_PROFILE_NAME}'")
        path = self._profile_path(safe_name)
        if not path.is_file():
            raise ConfigurationError(f"Profile '{safe_name}' does not exist")
        self._create_backup_if_exists(safe_name)
        path.unlink()

    def switch_profile(
        self,
        profile_name: str,
        robot_is_moving: bool = False,
    ) -> RobotProfile:
        if robot_is_moving:
            raise SafetyViolationError("Cannot switch active profile while robot is moving")
        safe_name = _validate_profile_name(profile_name)
        target_profile = self.load_profile(safe_name)
        previous_active = self._app_config.active_profile
        self._create_backup_if_exists(previous_active)
        self._previous_active_marker().write_text(previous_active, encoding="utf-8")
        updated_app = AppConfig(
            active_profile=safe_name,
            profiles_dir=self._app_config.profiles_dir,
            presets_dir=self._app_config.presets_dir,
            logs_dir=self._app_config.logs_dir,
            ui_language=self._app_config.ui_language,
        )
        self.save_app_config(updated_app)
        return target_profile

    def apply_profile(
        self,
        profile: RobotProfile,
        robot_is_moving: bool = False,
    ) -> RobotProfile:
        if robot_is_moving:
            raise SafetyViolationError("Cannot apply profile while robot is moving")
        _validate_profile_name(profile.profile_name)
        validated = self._validator.validate_profile(profile)
        previous_active = self._app_config.active_profile
        self._create_backup_if_exists(previous_active)
        if previous_active != validated.profile_name:
            self._previous_active_marker().write_text(previous_active, encoding="utf-8")
        self.save_profile(validated, robot_is_moving=False)
        if self._app_config.active_profile != validated.profile_name:
            updated_app = AppConfig(
                active_profile=validated.profile_name,
                profiles_dir=self._app_config.profiles_dir,
                presets_dir=self._app_config.presets_dir,
                logs_dir=self._app_config.logs_dir,
                ui_language=self._app_config.ui_language,
            )
            self.save_app_config(updated_app)
        return self.load_profile(validated.profile_name)

    def import_profile(
        self,
        source_path: Path,
        target_name: str | None = None,
        overwrite: bool = False,
        robot_is_moving: bool = False,
    ) -> RobotProfile:
        src = Path(source_path)
        if not src.is_file():
            raise ConfigurationError(f"Import source file not found: {src}")
        try:
            raw = json.loads(src.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to parse import profile JSON: {exc}") from exc
        if target_name is not None and isinstance(raw, dict):
            raw["profile_name"] = target_name
        profile = self._validator.validate_profile(raw)
        safe_name = _validate_profile_name(profile.profile_name)
        dest = self._profile_path(safe_name)
        if dest.exists() and not overwrite:
            raise ConfigurationError(f"Profile '{safe_name}' already exists; set overwrite=True to replace")
        self.save_profile(profile, robot_is_moving=robot_is_moving)
        return self.load_profile(safe_name)

    def export_profile(self, profile_name: str, destination_path: Path) -> Path:
        profile = self.load_profile(profile_name)
        dest = Path(destination_path)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(
            json.dumps(profile.to_dict(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return dest

    def restore_default(self, robot_is_moving: bool = False) -> RobotProfile:
        if robot_is_moving:
            raise SafetyViolationError("Cannot restore default profile while robot is moving")
        if not self._default_template_path.is_file():
            raise ConfigurationError(f"Default template profile not found: {self._default_template_path}")
        try:
            raw = json.loads(self._default_template_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to read default template: {exc}") from exc
        default_profile = self._validator.validate_profile(raw)
        previous_active = self._app_config.active_profile
        self._create_backup_if_exists(previous_active)
        if previous_active != default_profile.profile_name:
            self._create_backup_if_exists(default_profile.profile_name)
            self._previous_active_marker().write_text(previous_active, encoding="utf-8")
        self.save_profile(default_profile, robot_is_moving=False, update_timestamp=False)
        if self._app_config.active_profile != default_profile.profile_name:
            updated_app = AppConfig(
                active_profile=default_profile.profile_name,
                profiles_dir=self._app_config.profiles_dir,
                presets_dir=self._app_config.presets_dir,
                logs_dir=self._app_config.logs_dir,
                ui_language=self._app_config.ui_language,
            )
            self.save_app_config(updated_app)
        return default_profile

    def restore_backup(
        self,
        profile_name: str | None = None,
        robot_is_moving: bool = False,
    ) -> RobotProfile:
        if robot_is_moving:
            raise SafetyViolationError("Cannot restore backup profile while robot is moving")

        target_name = profile_name if profile_name is not None else self._app_config.active_profile
        backup_file = self._backup_path(target_name)
        if not backup_file.is_file():
            marker = self._previous_active_marker()
            if profile_name is None and marker.is_file():
                previous_name = marker.read_text(encoding="utf-8").strip()
                if previous_name and self._profile_path(previous_name).is_file():
                    return self.switch_profile(previous_name, robot_is_moving=False)
            raise ConfigurationError(f"No backup found for profile '{target_name}'")

        try:
            raw = json.loads(backup_file.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to read backup for '{target_name}': {exc}") from exc
        restored = self._validator.validate_profile(raw)
        target_path = self._profile_path(target_name)
        target_path.write_text(
            json.dumps(restored.to_dict(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return restored

    def preview_workspace_impact(self, candidate: RobotProfile) -> WorkspaceChangeReport:
        current = self.get_active_profile()
        return self._validator.detect_workspace_changes(current, candidate)
