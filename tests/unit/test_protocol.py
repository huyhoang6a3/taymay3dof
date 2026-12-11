import ast
from pathlib import Path
import re

import pytest

from src.hardware.hardware_interface import CommandStatus, HardwareResponse
from src.hardware.protocol import (
    MAX_PACKET_BYTES,
    ProtocolCommand,
    ProtocolError,
    build_config_servo_command,
    build_disable_pwm_command,
    build_get_status_command,
    build_move_joint_command,
    build_ping_command,
    build_set_servo_pulse_command,
    build_stop_command,
    decode_command,
    decode_response,
    encode_command,
    encode_response,
)
from src.utils.exceptions import CommunicationError, ValidationError


def test_encode_decode_all_commands() -> None:
    commands = [
        build_ping_command(1),
        build_get_status_command(2),
        build_move_joint_command(
            3,
            {"base": 90.0, "shoulder": 75.5, "elbow": 120.0, "gripper": 30.0},
            speed=45.0,
            source="CARTESIAN",
        ),
        build_set_servo_pulse_command(4, channel=2, pulse_us=1500),
        build_stop_command(5),
        build_disable_pwm_command(6),
        build_disable_pwm_command(7, channel=3),
        build_config_servo_command(
            8,
            channel=0,
            min_pulse_us=550,
            max_pulse_us=2450,
            neutral_pulse_us=1500,
            min_angle_deg=0.0,
            max_angle_deg=180.0,
            direction=-1,
            pwm_freq_hz=50,
            joint="base",
        ),
    ]

    for cmd in commands:
        raw = encode_command(cmd)
        assert isinstance(raw, bytes)
        assert raw.endswith(b"\n")
        assert len(raw) <= MAX_PACKET_BYTES
        decoded = decode_command(raw)
        assert decoded == cmd
        assert ProtocolCommand(decoded["command"]).value == cmd["command"]


def test_encode_decode_all_response_statuses() -> None:
    for idx, status in enumerate(CommandStatus, start=1):
        resp = HardwareResponse(
            command_id=idx,
            status=status,
            message=f"Status {status.value}",
            payload={"moving": False} if status == CommandStatus.COMPLETED else {},
        )
        raw = encode_response(resp)
        assert raw.endswith(b"\n")
        assert len(raw) <= MAX_PACKET_BYTES
        decoded = decode_response(raw)
        assert decoded == resp

    flat_line = b'{"id":9,"status":"COMPLETED","message":"OK","moving":false,"freq":50}\n'
    decoded_flat = decode_response(flat_line)
    assert decoded_flat.command_id == 9
    assert decoded_flat.status == CommandStatus.COMPLETED
    assert decoded_flat.payload == {"moving": False, "freq": 50}


@pytest.mark.parametrize(
    "raw_line",
    [
        b"",
        b"   \n",
        b"not-json\n",
        b"[]\n",
        b'{"command":"PING"}\n',
        b'{"id":1}\n',
        b'{"id":true,"command":"PING"}\n',
        b'{"id":0,"command":"PING"}\n',
        b'{"id":1,"command":"UNKNOWN_CMD"}\n',
        b'{"id":1,"command":"PING"}\n{"id":2,"command":"PING"}\n',
        b'{"id":1,"command":"MOVE_JOINT","angles":{"base":NaN},"speed":30}\n',
        b'{"id":1,"command":"MOVE_JOINT","angles":{"base":Infinity},"speed":30}\n',
        b'{"id":1,"command":"MOVE_JOINT","angles":{"base":-Infinity},"speed":30}\n',
        b"\xff\xfe\xfd\n",
    ],
)
def test_decode_command_rejects_invalid_packets(raw_line: bytes) -> None:
    with pytest.raises(ProtocolError) as exc_info:
        decode_command(raw_line)
    assert isinstance(exc_info.value, CommunicationError)
    assert isinstance(exc_info.value, ValidationError)


def test_rejects_oversized_packet() -> None:
    long_msg = "x" * 260
    oversized_response = f'{{"id":1,"status":"ERROR","message":"{long_msg}"}}\n'.encode("utf-8")
    assert len(oversized_response) > MAX_PACKET_BYTES
    with pytest.raises(ProtocolError):
        decode_response(oversized_response)

    huge_angles = {f"joint_{i}": 10.0 for i in range(25)}
    with pytest.raises(ProtocolError):
        encode_command(
            {
                "id": 1,
                "command": "MOVE_JOINT",
                "angles": huge_angles,
                "speed": 30.0,
                "source": "JOINT",
            }
        )


@pytest.mark.parametrize(
    "bad_cmd",
    [
        {"id": 1, "command": "MOVE_JOINT", "angles": {}, "speed": 30.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": float("nan")}, "speed": 30.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": float("inf")}, "speed": 30.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": 400.0}, "speed": 30.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": 90.0}, "speed": 0.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": 90.0}, "speed": -10.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": 90.0}, "speed": 2000.0},
        {"id": 1, "command": "MOVE_JOINT", "angles": {"base": 90.0}, "speed": 30.0, "source": "BAD"},
        {"id": 1, "command": "SET_SERVO_PULSE", "channel": -1, "pulse_us": 1500},
        {"id": 1, "command": "SET_SERVO_PULSE", "channel": 16, "pulse_us": 1500},
        {"id": 1, "command": "SET_SERVO_PULSE", "channel": 0, "pulse_us": 499},
        {"id": 1, "command": "SET_SERVO_PULSE", "channel": 0, "pulse_us": 2501},
        {"id": 1, "command": "SET_SERVO_PULSE", "channel": True, "pulse_us": 1500},
        {"id": 1, "command": "CONFIG_SERVO", "channel": 0},
        {"id": 1, "command": "CONFIG_SERVO", "channel": 0, "min_pulse_us": 2000, "max_pulse_us": 1000},
        {"id": 1, "command": "CONFIG_SERVO", "channel": 0, "direction": 2},
        {"id": 1, "command": "CONFIG_SERVO", "channel": 0, "pwm_freq_hz": 10},
        {"id": 1, "command": "DISABLE_PWM", "channel": 99},
    ],
)
def test_encode_command_rejects_out_of_range_and_invalid_fields(bad_cmd: dict) -> None:
    with pytest.raises(ProtocolError):
        encode_command(bad_cmd)


@pytest.mark.parametrize(
    "bad_resp",
    [
        b'{"id":1}\n',
        b'{"status":"COMPLETED"}\n',
        b'{"id":-1,"status":"COMPLETED","message":"ok"}\n',
        b'{"id":1,"status":"BOGUS","message":"ok"}\n',
        b'{"id":1,"status":"COMPLETED","message":"ok","val":NaN}\n',
    ],
)
def test_decode_response_rejects_malformed_or_nan(bad_resp: bytes) -> None:
    with pytest.raises(ProtocolError):
        decode_response(bad_resp)


def test_hardware_layer_dependency_boundaries(project_root: Path) -> None:
    forbidden_roots = {"PySide6", "gui", "kinematics", "pyvista", "pyvistaqt"}
    hardware_dir = project_root / "src" / "hardware"
    for py_file in sorted(hardware_dir.glob("*.py")):
        tree = ast.parse(py_file.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top_pkg = alias.name.split(".")[0]
                    assert top_pkg not in forbidden_roots, f"{py_file} imports {top_pkg}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                top_pkg = node.module.split(".")[0]
                assert top_pkg not in forbidden_roots, f"{py_file} imports {top_pkg}"


def test_arduino_firmware_has_no_comments_or_string_class(project_root: Path) -> None:
    ino_path = project_root / "firmware" / "arduino_controller" / "arduino_controller.ino"
    assert ino_path.is_file()
    source = ino_path.read_text(encoding="utf-8")
    assert "//" not in source
    assert "/*" not in source
    assert "*/" not in source
    assert "rxBuffer[RX_BUFFER_SIZE]" in source
    assert not re.search(r"\bString\b", source)
