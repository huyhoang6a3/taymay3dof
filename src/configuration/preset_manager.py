from datetime import datetime, timezone
import json
from pathlib import Path
import re
from typing import Mapping

from src.configuration.models import JointPreset, RobotProfile
from src.domain.constraints import JointConstraints
from src.utils.exceptions import ConfigurationError

_SAFE_PROFILE_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")


def _default_presets_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "data" / "presets"


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _profile_name_from(profile: RobotProfile | str) -> str:
    name = profile.profile_name if isinstance(profile, RobotProfile) else str(profile)
    if not _SAFE_PROFILE_PATTERN.match(name) or ".." in name:
        raise ConfigurationError(f"Invalid profile name for presets: {name!r}")
    return name


class PresetManager:
    def __init__(self, presets_dir: Path | None = None) -> None:
        self._presets_dir = Path(presets_dir) if presets_dir is not None else _default_presets_dir()
        self._presets_dir.mkdir(parents=True, exist_ok=True)

    @property
    def presets_dir(self) -> Path:
        self._presets_dir.mkdir(parents=True, exist_ok=True)
        return self._presets_dir

    def _preset_file(self, profile: RobotProfile | str) -> Path:
        profile_name = _profile_name_from(profile)
        return self.presets_dir / f"{profile_name}.json"

    def _read_store(self, profile: RobotProfile | str) -> dict[str, dict]:
        file_path = self._preset_file(profile)
        if not file_path.is_file():
            return {}
        try:
            raw = json.loads(file_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigurationError(f"Failed to read presets file '{file_path}': {exc}") from exc
        if not isinstance(raw, dict) or not isinstance(raw.get("presets", {}), dict):
            raise ConfigurationError(f"Invalid presets store structure in '{file_path}'")
        return dict(raw.get("presets", {}))

    def _write_store(self, profile: RobotProfile | str, store: dict[str, dict]) -> None:
        profile_name = _profile_name_from(profile)
        file_path = self._preset_file(profile_name)
        file_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "profile_name": profile_name,
            "presets": store,
        }
        file_path.write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

    def _validate_name(self, name: str) -> str:
        if not isinstance(name, str) or not name.strip():
            raise ConfigurationError("Preset name cannot be empty")
        return name.strip()

    def list_presets(self, profile: RobotProfile | str) -> list[str]:
        return sorted(self._read_store(profile).keys())

    def create_preset(
        self,
        profile: RobotProfile,
        name: str,
        angles: Mapping[str, float],
        description: str = "",
    ) -> JointPreset:
        preset_name = self._validate_name(name)
        store = self._read_store(profile)
        if preset_name in store:
            raise ConfigurationError(
                f"Preset '{preset_name}' already exists for profile '{profile.profile_name}'"
            )

        constraints = JointConstraints.from_profile(profile)
        validated_angles = constraints.validate_joints(angles, require_all=True)

        preset = JointPreset(
            name=preset_name,
            profile_name=profile.profile_name,
            angles=validated_angles,
            description=str(description),
            updated_at=_utc_now_iso(),
        )
        store[preset_name] = preset.to_dict()
        self._write_store(profile, store)
        return preset

    def get_preset(
        self,
        profile: RobotProfile,
        name: str,
        validate: bool = True,
    ) -> JointPreset:
        preset_name = self._validate_name(name)
        store = self._read_store(profile)
        if preset_name not in store:
            raise ConfigurationError(
                f"Preset '{preset_name}' not found for profile '{profile.profile_name}'"
            )
        preset = JointPreset.from_dict(store[preset_name])
        if validate:
            constraints = JointConstraints.from_profile(profile)
            preset.angles = constraints.validate_joints(preset.angles, require_all=True)
        return preset

    def get_all_presets(
        self,
        profile: RobotProfile,
        validate: bool = True,
    ) -> dict[str, JointPreset]:
        store = self._read_store(profile)
        constraints = JointConstraints.from_profile(profile) if validate else None
        result: dict[str, JointPreset] = {}
        for preset_name in sorted(store.keys()):
            preset = JointPreset.from_dict(store[preset_name])
            if constraints is not None:
                preset.angles = constraints.validate_joints(preset.angles, require_all=True)
            result[preset_name] = preset
        return result

    def update_preset(
        self,
        profile: RobotProfile,
        name: str,
        angles: Mapping[str, float] | None = None,
        description: str | None = None,
    ) -> JointPreset:
        preset_name = self._validate_name(name)
        store = self._read_store(profile)
        if preset_name not in store:
            raise ConfigurationError(
                f"Preset '{preset_name}' not found for profile '{profile.profile_name}'"
            )
        existing = JointPreset.from_dict(store[preset_name])
        constraints = JointConstraints.from_profile(profile)

        next_angles = (
            constraints.validate_joints(angles, require_all=True)
            if angles is not None
            else constraints.validate_joints(existing.angles, require_all=True)
        )
        next_desc = str(description) if description is not None else existing.description
        updated = JointPreset(
            name=preset_name,
            profile_name=profile.profile_name,
            angles=next_angles,
            description=next_desc,
            updated_at=_utc_now_iso(),
        )
        store[preset_name] = updated.to_dict()
        self._write_store(profile, store)
        return updated

    def delete_preset(self, profile: RobotProfile | str, name: str) -> None:
        preset_name = self._validate_name(name)
        store = self._read_store(profile)
        if preset_name not in store:
            profile_name = _profile_name_from(profile)
            raise ConfigurationError(
                f"Preset '{preset_name}' not found for profile '{profile_name}'"
            )
        del store[preset_name]
        self._write_store(profile, store)

    def validate_preset(self, profile: RobotProfile, name: str) -> dict[str, float]:
        preset = self.get_preset(profile, name, validate=True)
        return dict(preset.angles)
