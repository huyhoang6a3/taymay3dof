from dataclasses import asdict, dataclass, field
from typing import Any

from src.utils.exceptions import ConfigurationError

CANONICAL_JOINTS = ("base", "shoulder", "elbow", "gripper")
KINEMATIC_JOINTS = ("base", "shoulder", "elbow")
CALIBRATION_STATUSES = ("provisional", "in_progress", "calibrated")


def _require_dict(data: Any, context: str) -> dict[str, Any]:
    if not isinstance(data, dict):
        raise ConfigurationError(f"Expected dictionary for {context}")
    return data


def _require_key(data: dict[str, Any], key: str, context: str) -> Any:
    if key not in data:
        raise ConfigurationError(f"Missing required field '{key}' in {context}")
    return data[key]


def _to_float(value: Any, context: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"Expected numeric value for {context}")
    return float(value)


def _to_int(value: Any, context: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigurationError(f"Expected integer value for {context}")
    return int(value)


def _to_bool(value: Any, context: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigurationError(f"Expected boolean value for {context}")
    return value


def _to_str(value: Any, context: str) -> str:
    if not isinstance(value, str):
        raise ConfigurationError(f"Expected string value for {context}")
    return value


@dataclass
class GeometryConfig:
    base_height_mm: float = 95.0
    base_radial_offset_mm: float = 0.0
    link1_length_mm: float = 135.0
    link2_length_mm: float = 147.0
    rear_lever_length_mm: float = 50.0
    parallel_link_length_mm: float = 135.0
    wrist_horizontal_offset_mm: float = 35.0
    wrist_vertical_offset_mm: float = 0.0
    tcp_offset_mm: list[float] = field(default_factory=lambda: [45.0, 0.0, -15.0])

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "GeometryConfig":
        obj = _require_dict(data, "geometry")
        tcp_raw = _require_key(obj, "tcp_offset_mm", "geometry")
        if not isinstance(tcp_raw, list) or len(tcp_raw) != 3:
            raise ConfigurationError("geometry.tcp_offset_mm must be a 3-element list")
        return cls(
            base_height_mm=_to_float(_require_key(obj, "base_height_mm", "geometry"), "geometry.base_height_mm"),
            base_radial_offset_mm=_to_float(
                _require_key(obj, "base_radial_offset_mm", "geometry"), "geometry.base_radial_offset_mm"
            ),
            link1_length_mm=_to_float(_require_key(obj, "link1_length_mm", "geometry"), "geometry.link1_length_mm"),
            link2_length_mm=_to_float(_require_key(obj, "link2_length_mm", "geometry"), "geometry.link2_length_mm"),
            rear_lever_length_mm=_to_float(
                _require_key(obj, "rear_lever_length_mm", "geometry"), "geometry.rear_lever_length_mm"
            ),
            parallel_link_length_mm=_to_float(
                _require_key(obj, "parallel_link_length_mm", "geometry"), "geometry.parallel_link_length_mm"
            ),
            wrist_horizontal_offset_mm=_to_float(
                _require_key(obj, "wrist_horizontal_offset_mm", "geometry"), "geometry.wrist_horizontal_offset_mm"
            ),
            wrist_vertical_offset_mm=_to_float(
                _require_key(obj, "wrist_vertical_offset_mm", "geometry"), "geometry.wrist_vertical_offset_mm"
            ),
            tcp_offset_mm=[_to_float(v, "geometry.tcp_offset_mm[]") for v in tcp_raw],
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CoordinateFrameConfig:
    origin_description: str
    x_axis: str
    y_axis: str
    z_axis: str
    length_unit: str = "mm"
    angle_unit: str = "deg"
    base_zero_direction: str = "+X"
    right_handed: bool = True

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "CoordinateFrameConfig":
        obj = _require_dict(data, "coordinate_frame")
        return cls(
            origin_description=_to_str(
                _require_key(obj, "origin_description", "coordinate_frame"), "coordinate_frame.origin_description"
            ),
            x_axis=_to_str(_require_key(obj, "x_axis", "coordinate_frame"), "coordinate_frame.x_axis"),
            y_axis=_to_str(_require_key(obj, "y_axis", "coordinate_frame"), "coordinate_frame.y_axis"),
            z_axis=_to_str(_require_key(obj, "z_axis", "coordinate_frame"), "coordinate_frame.z_axis"),
            length_unit=_to_str(_require_key(obj, "length_unit", "coordinate_frame"), "coordinate_frame.length_unit"),
            angle_unit=_to_str(_require_key(obj, "angle_unit", "coordinate_frame"), "coordinate_frame.angle_unit"),
            base_zero_direction=_to_str(
                _require_key(obj, "base_zero_direction", "coordinate_frame"), "coordinate_frame.base_zero_direction"
            ),
            right_handed=_to_bool(_require_key(obj, "right_handed", "coordinate_frame"), "coordinate_frame.right_handed"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class JointConfig:
    name: str
    joint_type: str
    min_angle_deg: float
    max_angle_deg: float
    zero_offset_deg: float
    direction: int
    home_angle_deg: float
    max_speed_deg_s: float
    max_accel_deg_s2: float
    enabled: bool = True

    @classmethod
    def from_dict(cls, data: dict[str, Any], context: str = "joint") -> "JointConfig":
        obj = _require_dict(data, context)
        return cls(
            name=_to_str(_require_key(obj, "name", context), f"{context}.name"),
            joint_type=_to_str(_require_key(obj, "joint_type", context), f"{context}.joint_type"),
            min_angle_deg=_to_float(_require_key(obj, "min_angle_deg", context), f"{context}.min_angle_deg"),
            max_angle_deg=_to_float(_require_key(obj, "max_angle_deg", context), f"{context}.max_angle_deg"),
            zero_offset_deg=_to_float(_require_key(obj, "zero_offset_deg", context), f"{context}.zero_offset_deg"),
            direction=_to_int(_require_key(obj, "direction", context), f"{context}.direction"),
            home_angle_deg=_to_float(_require_key(obj, "home_angle_deg", context), f"{context}.home_angle_deg"),
            max_speed_deg_s=_to_float(_require_key(obj, "max_speed_deg_s", context), f"{context}.max_speed_deg_s"),
            max_accel_deg_s2=_to_float(_require_key(obj, "max_accel_deg_s2", context), f"{context}.max_accel_deg_s2"),
            enabled=_to_bool(_require_key(obj, "enabled", context), f"{context}.enabled"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class RelativeConstraintsConfig:
    elbow_minus_shoulder_min_deg: float
    elbow_minus_shoulder_max_deg: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "RelativeConstraintsConfig":
        obj = _require_dict(data, "relative_constraints")
        return cls(
            elbow_minus_shoulder_min_deg=_to_float(
                _require_key(obj, "elbow_minus_shoulder_min_deg", "relative_constraints"),
                "relative_constraints.elbow_minus_shoulder_min_deg",
            ),
            elbow_minus_shoulder_max_deg=_to_float(
                _require_key(obj, "elbow_minus_shoulder_max_deg", "relative_constraints"),
                "relative_constraints.elbow_minus_shoulder_max_deg",
            ),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ServoConfig:
    channel: int
    pca9685_address: str
    pwm_frequency_hz: int
    min_pulse_us: int
    max_pulse_us: int
    neutral_pulse_us: int
    min_angle_deg: float
    max_angle_deg: float
    direction: int
    zero_offset_deg: float
    servo_model: str

    @classmethod
    def from_dict(cls, data: dict[str, Any], context: str = "servo") -> "ServoConfig":
        obj = _require_dict(data, context)
        return cls(
            channel=_to_int(_require_key(obj, "channel", context), f"{context}.channel"),
            pca9685_address=_to_str(_require_key(obj, "pca9685_address", context), f"{context}.pca9685_address"),
            pwm_frequency_hz=_to_int(_require_key(obj, "pwm_frequency_hz", context), f"{context}.pwm_frequency_hz"),
            min_pulse_us=_to_int(_require_key(obj, "min_pulse_us", context), f"{context}.min_pulse_us"),
            max_pulse_us=_to_int(_require_key(obj, "max_pulse_us", context), f"{context}.max_pulse_us"),
            neutral_pulse_us=_to_int(_require_key(obj, "neutral_pulse_us", context), f"{context}.neutral_pulse_us"),
            min_angle_deg=_to_float(_require_key(obj, "min_angle_deg", context), f"{context}.min_angle_deg"),
            max_angle_deg=_to_float(_require_key(obj, "max_angle_deg", context), f"{context}.max_angle_deg"),
            direction=_to_int(_require_key(obj, "direction", context), f"{context}.direction"),
            zero_offset_deg=_to_float(_require_key(obj, "zero_offset_deg", context), f"{context}.zero_offset_deg"),
            servo_model=_to_str(_require_key(obj, "servo_model", context), f"{context}.servo_model"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class GripperConfig:
    open_angle_deg: float
    close_angle_deg: float
    min_angle_deg: float
    max_angle_deg: float
    speed_deg_s: float
    tool_type: str

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "GripperConfig":
        obj = _require_dict(data, "gripper")
        return cls(
            open_angle_deg=_to_float(_require_key(obj, "open_angle_deg", "gripper"), "gripper.open_angle_deg"),
            close_angle_deg=_to_float(_require_key(obj, "close_angle_deg", "gripper"), "gripper.close_angle_deg"),
            min_angle_deg=_to_float(_require_key(obj, "min_angle_deg", "gripper"), "gripper.min_angle_deg"),
            max_angle_deg=_to_float(_require_key(obj, "max_angle_deg", "gripper"), "gripper.max_angle_deg"),
            speed_deg_s=_to_float(_require_key(obj, "speed_deg_s", "gripper"), "gripper.speed_deg_s"),
            tool_type=_to_str(_require_key(obj, "tool_type", "gripper"), "gripper.tool_type"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class MotionConfig:
    default_speed_deg_s: float
    interpolation_mode: str
    update_rate_hz: float
    cartesian_jog_steps_mm: list[float]
    joint_jog_steps_deg: list[float]

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "MotionConfig":
        obj = _require_dict(data, "motion")
        cart_steps = _require_key(obj, "cartesian_jog_steps_mm", "motion")
        joint_steps = _require_key(obj, "joint_jog_steps_deg", "motion")
        if not isinstance(cart_steps, list):
            raise ConfigurationError("motion.cartesian_jog_steps_mm must be a list")
        if not isinstance(joint_steps, list):
            raise ConfigurationError("motion.joint_jog_steps_deg must be a list")
        return cls(
            default_speed_deg_s=_to_float(
                _require_key(obj, "default_speed_deg_s", "motion"), "motion.default_speed_deg_s"
            ),
            interpolation_mode=_to_str(
                _require_key(obj, "interpolation_mode", "motion"), "motion.interpolation_mode"
            ),
            update_rate_hz=_to_float(_require_key(obj, "update_rate_hz", "motion"), "motion.update_rate_hz"),
            cartesian_jog_steps_mm=[_to_float(v, "motion.cartesian_jog_steps_mm[]") for v in cart_steps],
            joint_jog_steps_deg=[_to_float(v, "motion.joint_jog_steps_deg[]") for v in joint_steps],
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CommunicationConfig:
    port: str
    baudrate: int
    timeout_s: float
    command_timeout_s: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "CommunicationConfig":
        obj = _require_dict(data, "communication")
        return cls(
            port=_to_str(_require_key(obj, "port", "communication"), "communication.port"),
            baudrate=_to_int(_require_key(obj, "baudrate", "communication"), "communication.baudrate"),
            timeout_s=_to_float(_require_key(obj, "timeout_s", "communication"), "communication.timeout_s"),
            command_timeout_s=_to_float(
                _require_key(obj, "command_timeout_s", "communication"), "communication.command_timeout_s"
            ),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class VisualizationConfig:
    mesh_offsets: dict[str, list[float]]
    colors: dict[str, str]
    show_workspace: bool = True

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "VisualizationConfig":
        obj = _require_dict(data, "visualization")
        offsets_raw = _require_dict(_require_key(obj, "mesh_offsets", "visualization"), "visualization.mesh_offsets")
        colors_raw = _require_dict(_require_key(obj, "colors", "visualization"), "visualization.colors")
        mesh_offsets: dict[str, list[float]] = {}
        for key, vec in offsets_raw.items():
            if not isinstance(vec, list) or len(vec) != 3:
                raise ConfigurationError(f"visualization.mesh_offsets.{key} must be a 3-element list")
            mesh_offsets[str(key)] = [_to_float(v, f"visualization.mesh_offsets.{key}[]") for v in vec]
        colors = {str(k): _to_str(v, f"visualization.colors.{k}") for k, v in colors_raw.items()}
        return cls(
            mesh_offsets=mesh_offsets,
            colors=colors,
            show_workspace=_to_bool(_require_key(obj, "show_workspace", "visualization"), "visualization.show_workspace"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class RobotProfile:
    profile_name: str
    schema_version: str
    calibration_status: str
    updated_at: str
    notes: str
    geometry: GeometryConfig
    coordinate_frame: CoordinateFrameConfig
    joints: dict[str, JointConfig]
    relative_constraints: RelativeConstraintsConfig
    servos: dict[str, ServoConfig]
    gripper: GripperConfig
    motion: MotionConfig
    communication: CommunicationConfig
    visualization: VisualizationConfig

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "RobotProfile":
        obj = _require_dict(data, "profile")
        joints_raw = _require_dict(_require_key(obj, "joints", "profile"), "joints")
        servos_raw = _require_dict(_require_key(obj, "servos", "profile"), "servos")
        joints = {str(k): JointConfig.from_dict(v, f"joints.{k}") for k, v in joints_raw.items()}
        servos = {str(k): ServoConfig.from_dict(v, f"servos.{k}") for k, v in servos_raw.items()}
        return cls(
            profile_name=_to_str(_require_key(obj, "profile_name", "profile"), "profile_name"),
            schema_version=_to_str(_require_key(obj, "schema_version", "profile"), "schema_version"),
            calibration_status=_to_str(_require_key(obj, "calibration_status", "profile"), "calibration_status"),
            updated_at=_to_str(_require_key(obj, "updated_at", "profile"), "updated_at"),
            notes=_to_str(_require_key(obj, "notes", "profile"), "notes"),
            geometry=GeometryConfig.from_dict(_require_key(obj, "geometry", "profile")),
            coordinate_frame=CoordinateFrameConfig.from_dict(_require_key(obj, "coordinate_frame", "profile")),
            joints=joints,
            relative_constraints=RelativeConstraintsConfig.from_dict(
                _require_key(obj, "relative_constraints", "profile")
            ),
            servos=servos,
            gripper=GripperConfig.from_dict(_require_key(obj, "gripper", "profile")),
            motion=MotionConfig.from_dict(_require_key(obj, "motion", "profile")),
            communication=CommunicationConfig.from_dict(_require_key(obj, "communication", "profile")),
            visualization=VisualizationConfig.from_dict(_require_key(obj, "visualization", "profile")),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "profile_name": self.profile_name,
            "schema_version": self.schema_version,
            "calibration_status": self.calibration_status,
            "updated_at": self.updated_at,
            "notes": self.notes,
            "geometry": self.geometry.to_dict(),
            "coordinate_frame": self.coordinate_frame.to_dict(),
            "joints": {k: v.to_dict() for k, v in self.joints.items()},
            "relative_constraints": self.relative_constraints.to_dict(),
            "servos": {k: v.to_dict() for k, v in self.servos.items()},
            "gripper": self.gripper.to_dict(),
            "motion": self.motion.to_dict(),
            "communication": self.communication.to_dict(),
            "visualization": self.visualization.to_dict(),
        }


@dataclass
class AppConfig:
    active_profile: str
    profiles_dir: str
    presets_dir: str
    logs_dir: str
    ui_language: str

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "AppConfig":
        obj = _require_dict(data, "app_config")
        return cls(
            active_profile=_to_str(_require_key(obj, "active_profile", "app_config"), "app_config.active_profile"),
            profiles_dir=_to_str(_require_key(obj, "profiles_dir", "app_config"), "app_config.profiles_dir"),
            presets_dir=_to_str(_require_key(obj, "presets_dir", "app_config"), "app_config.presets_dir"),
            logs_dir=_to_str(_require_key(obj, "logs_dir", "app_config"), "app_config.logs_dir"),
            ui_language=_to_str(_require_key(obj, "ui_language", "app_config"), "app_config.ui_language"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class JointPreset:
    name: str
    profile_name: str
    angles: dict[str, float]
    description: str = ""
    updated_at: str = ""

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "JointPreset":
        obj = _require_dict(data, "preset")
        angles_raw = _require_dict(_require_key(obj, "angles", "preset"), "preset.angles")
        angles = {str(k): _to_float(v, f"preset.angles.{k}") for k, v in angles_raw.items()}
        return cls(
            name=_to_str(_require_key(obj, "name", "preset"), "preset.name"),
            profile_name=_to_str(_require_key(obj, "profile_name", "preset"), "preset.profile_name"),
            angles=angles,
            description=_to_str(obj.get("description", ""), "preset.description"),
            updated_at=_to_str(obj.get("updated_at", ""), "preset.updated_at"),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
