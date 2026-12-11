from enum import Enum
import json
import math
from typing import Any

from src.hardware.hardware_interface import CommandStatus, HardwareResponse
from src.utils.exceptions import CommunicationError, ValidationError


MAX_PACKET_BYTES = 256
MIN_SERVO_PULSE_US = 500
MAX_SERVO_PULSE_US = 2500
MIN_SERVO_CHANNEL = 0
MAX_SERVO_CHANNEL = 15
MIN_ANGLE_DEG = -360.0
MAX_ANGLE_DEG = 360.0
MIN_SPEED = 0.0
MAX_SPEED = 1000.0
MIN_PWM_FREQ_HZ = 40
MAX_PWM_FREQ_HZ = 400
VALID_MOVE_SOURCES = frozenset({"JOINT", "CARTESIAN", "PRESET", "CALIBRATION"})


class ProtocolCommand(str, Enum):
    PING = "PING"
    GET_STATUS = "GET_STATUS"
    MOVE_JOINT = "MOVE_JOINT"
    SET_SERVO_PULSE = "SET_SERVO_PULSE"
    STOP = "STOP"
    DISABLE_PWM = "DISABLE_PWM"
    CONFIG_SERVO = "CONFIG_SERVO"


class ProtocolError(CommunicationError, ValidationError):
    pass


def _reject_json_constant(value: str) -> Any:
    raise ProtocolError(f"Invalid non-finite JSON constant: {value}")


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_finite_number(value: Any) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


def _ensure_finite_json_value(value: Any) -> None:
    if value is None or isinstance(value, (str, bool)):
        return
    if isinstance(value, (int, float)):
        if not math.isfinite(float(value)):
            raise ProtocolError("JSON payload contains non-finite number")
        return
    if isinstance(value, list):
        for item in value:
            _ensure_finite_json_value(item)
        return
    if isinstance(value, dict):
        for key, item in value.items():
            if not isinstance(key, str):
                raise ProtocolError("JSON object keys must be strings")
            _ensure_finite_json_value(item)
        return
    raise ProtocolError(f"Unsupported value type in protocol payload: {type(value).__name__}")


def _validate_command_id(command_id: Any, allow_zero: bool = False) -> int:
    if not _is_strict_int(command_id):
        raise ProtocolError("Command id must be an integer")
    min_id = 0 if allow_zero else 1
    if command_id < min_id or command_id > 2_147_483_647:
        raise ProtocolError(f"Command id out of range: {command_id}")
    return int(command_id)


def _validate_channel(channel: Any) -> int:
    if not _is_strict_int(channel):
        raise ProtocolError("Servo channel must be an integer")
    if channel < MIN_SERVO_CHANNEL or channel > MAX_SERVO_CHANNEL:
        raise ProtocolError(
            f"Servo channel {channel} out of range [{MIN_SERVO_CHANNEL}, {MAX_SERVO_CHANNEL}]"
        )
    return int(channel)


def _validate_pulse_us(pulse_us: Any, field_name: str = "pulse_us") -> int:
    if not _is_strict_int(pulse_us):
        raise ProtocolError(f"{field_name} must be an integer")
    if pulse_us < MIN_SERVO_PULSE_US or pulse_us > MAX_SERVO_PULSE_US:
        raise ProtocolError(
            f"{field_name} {pulse_us} out of range [{MIN_SERVO_PULSE_US}, {MAX_SERVO_PULSE_US}]"
        )
    return int(pulse_us)


def _validate_angle_deg(angle: Any, joint_name: str) -> float:
    if not _is_finite_number(angle):
        raise ProtocolError(f"Angle for '{joint_name}' must be a finite number")
    angle_float = float(angle)
    if angle_float < MIN_ANGLE_DEG or angle_float > MAX_ANGLE_DEG:
        raise ProtocolError(
            f"Angle {angle_float} for '{joint_name}' out of range [{MIN_ANGLE_DEG}, {MAX_ANGLE_DEG}]"
        )
    return angle_float


def _validate_speed(speed: Any) -> float:
    if not _is_finite_number(speed):
        raise ProtocolError("Speed must be a finite number")
    speed_float = float(speed)
    if speed_float <= MIN_SPEED or speed_float > MAX_SPEED:
        raise ProtocolError(
            f"Speed {speed_float} out of range ({MIN_SPEED}, {MAX_SPEED}]"
        )
    return speed_float


def _validate_move_joint_fields(data: dict[str, Any]) -> dict[str, Any]:
    angles = data.get("angles")
    if not isinstance(angles, dict) or not angles:
        raise ProtocolError("MOVE_JOINT requires a non-empty 'angles' dictionary")
    validated_angles: dict[str, float] = {}
    for joint_name, angle_val in angles.items():
        if not isinstance(joint_name, str) or not joint_name.strip():
            raise ProtocolError("Joint name must be a non-empty string")
        validated_angles[joint_name] = _validate_angle_deg(angle_val, joint_name)

    if "speed" not in data:
        raise ProtocolError("MOVE_JOINT requires 'speed'")
    validated_speed = _validate_speed(data["speed"])

    source = data.get("source", "JOINT")
    if not isinstance(source, str) or source not in VALID_MOVE_SOURCES:
        raise ProtocolError(f"Invalid MOVE_JOINT source: {source!r}")

    return {
        "id": data["id"],
        "command": ProtocolCommand.MOVE_JOINT.value,
        "source": source,
        "angles": validated_angles,
        "speed": validated_speed,
    }


def _validate_set_servo_pulse_fields(data: dict[str, Any]) -> dict[str, Any]:
    if "channel" not in data or "pulse_us" not in data:
        raise ProtocolError("SET_SERVO_PULSE requires 'channel' and 'pulse_us'")
    return {
        "id": data["id"],
        "command": ProtocolCommand.SET_SERVO_PULSE.value,
        "channel": _validate_channel(data["channel"]),
        "pulse_us": _validate_pulse_us(data["pulse_us"]),
    }


def _validate_disable_pwm_fields(data: dict[str, Any]) -> dict[str, Any]:
    result: dict[str, Any] = {
        "id": data["id"],
        "command": ProtocolCommand.DISABLE_PWM.value,
    }
    if "channel" in data and data["channel"] is not None:
        result["channel"] = _validate_channel(data["channel"])
    return result


def _validate_config_servo_fields(data: dict[str, Any]) -> dict[str, Any]:
    if "channel" not in data:
        raise ProtocolError("CONFIG_SERVO requires 'channel'")
    result: dict[str, Any] = {
        "id": data["id"],
        "command": ProtocolCommand.CONFIG_SERVO.value,
        "channel": _validate_channel(data["channel"]),
    }

    min_pulse: int | None = None
    max_pulse: int | None = None
    if "min_pulse_us" in data and data["min_pulse_us"] is not None:
        min_pulse = _validate_pulse_us(data["min_pulse_us"], "min_pulse_us")
        result["min_pulse_us"] = min_pulse
    if "max_pulse_us" in data and data["max_pulse_us"] is not None:
        max_pulse = _validate_pulse_us(data["max_pulse_us"], "max_pulse_us")
        result["max_pulse_us"] = max_pulse
    if min_pulse is not None and max_pulse is not None and min_pulse >= max_pulse:
        raise ProtocolError("min_pulse_us must be strictly less than max_pulse_us")

    if "neutral_pulse_us" in data and data["neutral_pulse_us"] is not None:
        neutral = _validate_pulse_us(data["neutral_pulse_us"], "neutral_pulse_us")
        if min_pulse is not None and neutral < min_pulse:
            raise ProtocolError("neutral_pulse_us cannot be less than min_pulse_us")
        if max_pulse is not None and neutral > max_pulse:
            raise ProtocolError("neutral_pulse_us cannot be greater than max_pulse_us")
        result["neutral_pulse_us"] = neutral

    min_angle: float | None = None
    max_angle: float | None = None
    if "min_angle_deg" in data and data["min_angle_deg"] is not None:
        min_angle = _validate_angle_deg(data["min_angle_deg"], "min_angle_deg")
        result["min_angle_deg"] = min_angle
    if "max_angle_deg" in data and data["max_angle_deg"] is not None:
        max_angle = _validate_angle_deg(data["max_angle_deg"], "max_angle_deg")
        result["max_angle_deg"] = max_angle
    if min_angle is not None and max_angle is not None and min_angle >= max_angle:
        raise ProtocolError("min_angle_deg must be strictly less than max_angle_deg")

    if "direction" in data and data["direction"] is not None:
        direction = data["direction"]
        if not _is_strict_int(direction) or direction not in (-1, 1):
            raise ProtocolError("direction must be 1 or -1")
        result["direction"] = int(direction)

    if "pwm_freq_hz" in data and data["pwm_freq_hz"] is not None:
        freq = data["pwm_freq_hz"]
        if not _is_strict_int(freq) or freq < MIN_PWM_FREQ_HZ or freq > MAX_PWM_FREQ_HZ:
            raise ProtocolError(
                f"pwm_freq_hz {freq} out of range [{MIN_PWM_FREQ_HZ}, {MAX_PWM_FREQ_HZ}]"
            )
        result["pwm_freq_hz"] = int(freq)

    if "joint" in data and data["joint"] is not None:
        joint = data["joint"]
        if not isinstance(joint, str) or not joint.strip():
            raise ProtocolError("joint must be a non-empty string")
        result["joint"] = joint.strip()

    if len(result) <= 3:
        raise ProtocolError("CONFIG_SERVO requires at least one configuration parameter")

    return result


def validate_command_dict(data: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(data, dict):
        raise ProtocolError("Command packet must be a JSON object")
    _ensure_finite_json_value(data)

    if "id" not in data:
        raise ProtocolError("Command packet missing required field 'id'")
    if "command" not in data:
        raise ProtocolError("Command packet missing required field 'command'")

    cmd_id = _validate_command_id(data["id"], allow_zero=False)
    raw_command = data["command"]
    if not isinstance(raw_command, str):
        raise ProtocolError("Command field must be a string")

    try:
        cmd_enum = ProtocolCommand(raw_command)
    except ValueError as exc:
        raise ProtocolError(f"Unsupported command: {raw_command!r}") from exc

    normalized_input = dict(data)
    normalized_input["id"] = cmd_id

    if cmd_enum == ProtocolCommand.MOVE_JOINT:
        return _validate_move_joint_fields(normalized_input)
    if cmd_enum == ProtocolCommand.SET_SERVO_PULSE:
        return _validate_set_servo_pulse_fields(normalized_input)
    if cmd_enum == ProtocolCommand.DISABLE_PWM:
        return _validate_disable_pwm_fields(normalized_input)
    if cmd_enum == ProtocolCommand.CONFIG_SERVO:
        return _validate_config_servo_fields(normalized_input)

    return {
        "id": cmd_id,
        "command": cmd_enum.value,
    }


def _decode_raw_line(raw: bytes | str) -> dict[str, Any]:
    if isinstance(raw, bytes):
        if len(raw) > MAX_PACKET_BYTES:
            raise ProtocolError(
                f"Packet size {len(raw)} bytes exceeds MAX_PACKET_BYTES={MAX_PACKET_BYTES}"
            )
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ProtocolError("Packet is not valid UTF-8") from exc
    elif isinstance(raw, str):
        encoded_len = len(raw.encode("utf-8"))
        if encoded_len > MAX_PACKET_BYTES:
            raise ProtocolError(
                f"Packet size {encoded_len} bytes exceeds MAX_PACKET_BYTES={MAX_PACKET_BYTES}"
            )
        text = raw
    else:
        raise ProtocolError(f"Unsupported packet type: {type(raw).__name__}")

    if text.endswith("\r\n"):
        line = text[:-2]
    elif text.endswith("\n"):
        line = text[:-1]
    else:
        line = text

    if "\n" in line or "\r" in line:
        raise ProtocolError("Packet contains embedded newline characters")
    if not line.strip():
        raise ProtocolError("Empty packet line")

    try:
        parsed = json.loads(line, parse_constant=_reject_json_constant)
    except ProtocolError:
        raise
    except (json.JSONDecodeError, ValueError) as exc:
        raise ProtocolError(f"Malformed JSON packet: {exc}") from exc

    if not isinstance(parsed, dict):
        raise ProtocolError("JSON packet root must be an object")

    return parsed


def encode_command(data: dict[str, Any]) -> bytes:
    validated = validate_command_dict(data)
    try:
        serialized = json.dumps(validated, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ProtocolError(f"Failed to serialize command: {exc}") from exc

    packet = (serialized + "\n").encode("utf-8")
    if len(packet) > MAX_PACKET_BYTES:
        raise ProtocolError(
            f"Encoded command size {len(packet)} bytes exceeds MAX_PACKET_BYTES={MAX_PACKET_BYTES}"
        )
    return packet


def decode_command(raw: bytes | str) -> dict[str, Any]:
    parsed = _decode_raw_line(raw)
    return validate_command_dict(parsed)


def validate_response_dict(data: dict[str, Any]) -> HardwareResponse:
    if not isinstance(data, dict):
        raise ProtocolError("Response packet must be a JSON object")
    _ensure_finite_json_value(data)

    if "id" not in data:
        raise ProtocolError("Response packet missing required field 'id'")
    if "status" not in data:
        raise ProtocolError("Response packet missing required field 'status'")

    cmd_id = _validate_command_id(data["id"], allow_zero=True)
    raw_status = data["status"]
    if not isinstance(raw_status, str):
        raise ProtocolError("Response 'status' must be a string")
    try:
        status = CommandStatus(raw_status)
    except ValueError as exc:
        raise ProtocolError(f"Unsupported response status: {raw_status!r}") from exc

    message = data.get("message", "")
    if not isinstance(message, str):
        raise ProtocolError("Response 'message' must be a string")

    payload: dict[str, Any] = {}
    if "payload" in data:
        if not isinstance(data["payload"], dict):
            raise ProtocolError("Response 'payload' must be a JSON object")
        payload.update(data["payload"])

    for key, value in data.items():
        if key not in {"id", "status", "message", "payload"}:
            payload[key] = value

    return HardwareResponse(
        command_id=cmd_id,
        status=status,
        message=message,
        payload=payload,
    )


def encode_response(response: HardwareResponse) -> bytes:
    body: dict[str, Any] = {
        "id": _validate_command_id(response.command_id, allow_zero=True),
        "status": response.status.value,
        "message": response.message,
    }
    if response.payload:
        _ensure_finite_json_value(response.payload)
        body["payload"] = response.payload

    try:
        serialized = json.dumps(body, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ProtocolError(f"Failed to serialize response: {exc}") from exc

    packet = (serialized + "\n").encode("utf-8")
    if len(packet) > MAX_PACKET_BYTES:
        raise ProtocolError(
            f"Encoded response size {len(packet)} bytes exceeds MAX_PACKET_BYTES={MAX_PACKET_BYTES}"
        )
    return packet


def decode_response(raw: bytes | str) -> HardwareResponse:
    parsed = _decode_raw_line(raw)
    return validate_response_dict(parsed)


def build_ping_command(command_id: int) -> dict[str, Any]:
    return validate_command_dict(
        {"id": command_id, "command": ProtocolCommand.PING.value}
    )


def build_get_status_command(command_id: int) -> dict[str, Any]:
    return validate_command_dict(
        {"id": command_id, "command": ProtocolCommand.GET_STATUS.value}
    )


def build_move_joint_command(
    command_id: int,
    angles: dict[str, float],
    speed: float,
    source: str = "JOINT",
) -> dict[str, Any]:
    return validate_command_dict(
        {
            "id": command_id,
            "command": ProtocolCommand.MOVE_JOINT.value,
            "source": source,
            "angles": angles,
            "speed": speed,
        }
    )


def build_set_servo_pulse_command(
    command_id: int,
    channel: int,
    pulse_us: int,
) -> dict[str, Any]:
    return validate_command_dict(
        {
            "id": command_id,
            "command": ProtocolCommand.SET_SERVO_PULSE.value,
            "channel": channel,
            "pulse_us": pulse_us,
        }
    )


def build_stop_command(command_id: int) -> dict[str, Any]:
    return validate_command_dict(
        {"id": command_id, "command": ProtocolCommand.STOP.value}
    )


def build_disable_pwm_command(
    command_id: int,
    channel: int | None = None,
) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "id": command_id,
        "command": ProtocolCommand.DISABLE_PWM.value,
    }
    if channel is not None:
        payload["channel"] = channel
    return validate_command_dict(payload)


def build_config_servo_command(
    command_id: int,
    channel: int,
    min_pulse_us: int | None = None,
    max_pulse_us: int | None = None,
    neutral_pulse_us: int | None = None,
    min_angle_deg: float | None = None,
    max_angle_deg: float | None = None,
    direction: int | None = None,
    pwm_freq_hz: int | None = None,
    joint: str | None = None,
) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "id": command_id,
        "command": ProtocolCommand.CONFIG_SERVO.value,
        "channel": channel,
    }
    optional_fields: dict[str, Any] = {
        "min_pulse_us": min_pulse_us,
        "max_pulse_us": max_pulse_us,
        "neutral_pulse_us": neutral_pulse_us,
        "min_angle_deg": min_angle_deg,
        "max_angle_deg": max_angle_deg,
        "direction": direction,
        "pwm_freq_hz": pwm_freq_hz,
        "joint": joint,
    }
    for key, value in optional_fields.items():
        if value is not None:
            payload[key] = value
    return validate_command_dict(payload)
