from collections import deque
import json
import logging
from typing import Any

import pytest
import serial

from src.hardware.hardware_interface import CommandStatus
from src.hardware.protocol import (
    build_move_joint_command,
    build_ping_command,
    decode_command,
)
from src.hardware.serial_manager import SerialManager, SerialPortInfo
from src.utils.exceptions import CommandTimeoutError, CommunicationError


class FakePortEntry:
    def __init__(self, device: str, description: str, hwid: str) -> None:
        self.device = device
        self.description = description
        self.hwid = hwid


class FakeSerialStream:
    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        timeout: float = 1.0,
        responses: list[bytes] | None = None,
        fail_write_after: int | None = None,
        fail_read_exc: Exception | None = None,
        auto_echo_ack: bool = False,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.is_open = True
        self.written_packets: list[bytes] = []
        self._rx_queue: deque[bytes] = deque(responses or [])
        self._fail_write_after = fail_write_after
        self._fail_read_exc = fail_read_exc
        self._auto_echo_ack = auto_echo_ack
        self.closed_count = 0

    def write(self, data: bytes) -> int:
        if not self.is_open:
            raise serial.SerialException("Port closed")
        if (
            self._fail_write_after is not None
            and len(self.written_packets) >= self._fail_write_after
        ):
            raise serial.SerialException("Simulated USB cable unplugged during write")
        self.written_packets.append(bytes(data))
        if self._auto_echo_ack:
            decoded = decode_command(data)
            status = "STOPPED" if decoded["command"] == "STOP" else "COMPLETED"
            reply = json.dumps(
                {
                    "id": decoded["id"],
                    "status": status,
                    "message": f"OK {decoded['command']}",
                },
                separators=(",", ":"),
            ).encode("utf-8") + b"\n"
            self._rx_queue.append(reply)
        return len(data)

    def flush(self) -> None:
        return None

    def readline(self) -> bytes:
        if not self.is_open:
            raise serial.SerialException("Port closed")
        if self._fail_read_exc is not None:
            raise self._fail_read_exc
        if self._rx_queue:
            return self._rx_queue.popleft()
        return b""

    def reset_input_buffer(self) -> None:
        return None

    def reset_output_buffer(self) -> None:
        return None

    def close(self) -> None:
        self.is_open = False
        self.closed_count += 1


def test_list_available_ports_uses_injected_port_lister() -> None:
    manager = SerialManager(
        port_lister=lambda: [
            FakePortEntry("COM3", "Arduino Uno", "USB\\VID_2341"),
            FakePortEntry("COM7", "USB Serial", "USB\\VID_1A86"),
        ]
    )
    ports = manager.list_available_ports()
    assert ports == [
        SerialPortInfo("COM3", "Arduino Uno", "USB\\VID_2341"),
        SerialPortInfo("COM7", "USB Serial", "USB\\VID_1A86"),
    ]


def test_connect_send_and_disconnect_lifecycle(caplog: pytest.LogCaptureFixture) -> None:
    created_streams: list[FakeSerialStream] = []

    def factory(port: str, baudrate: int, timeout: float) -> FakeSerialStream:
        stream = FakeSerialStream(port, baudrate, timeout, auto_echo_ack=True)
        created_streams.append(stream)
        return stream

    caplog.set_level(logging.INFO)
    manager = SerialManager(serial_factory=factory)
    assert manager.is_connected() is False
    assert manager.connect("COM4", baudrate=115200, timeout=0.5) is True
    assert manager.is_connected() is True
    assert manager.port == "COM4"

    resp = manager.send_command(build_ping_command(1))
    assert resp.command_id == 1
    assert resp.status == CommandStatus.COMPLETED
    assert manager.pending_command_count == 0

    manager.disconnect()
    assert manager.is_connected() is False
    assert created_streams[0].closed_count == 1
    assert "Connected to serial port COM4" in caplog.text
    assert "Disconnected from serial port COM4" in caplog.text


def test_connect_failure_raises_communication_error() -> None:
    def failing_factory(port: str, baudrate: int, timeout: float) -> Any:
        raise serial.SerialException(f"Cannot open {port}")

    manager = SerialManager(serial_factory=failing_factory)
    with pytest.raises(CommunicationError):
        manager.connect("COM99")
    assert manager.is_connected() is False
    assert manager.last_error is not None


def test_wait_for_completion_consumes_accepted_then_completed() -> None:
    stream = FakeSerialStream(
        "COM5",
        responses=[
            b'{"id":10,"status":"ACCEPTED","message":"Move accepted"}\n',
            b'{"id":99,"status":"COMPLETED","message":"Old command"}\n',
            b'{"id":10,"status":"COMPLETED","message":"Move completed"}\n',
        ],
    )
    manager = SerialManager(serial_factory=lambda **kw: stream)
    manager.connect("COM5", timeout=0.5)

    cmd = build_move_joint_command(
        10,
        {"base": 90.0, "shoulder": 80.0, "elbow": 100.0, "gripper": 30.0},
        speed=40.0,
    )
    resp = manager.send_command(cmd, timeout=0.5, wait_for_completion=True)
    assert resp.command_id == 10
    assert resp.status == CommandStatus.COMPLETED
    unsolicited = manager.pop_unsolicited_responses()
    assert len(unsolicited) == 1
    assert unsolicited[0].command_id == 99


def test_timeout_and_malformed_response_handling() -> None:
    silent_stream = FakeSerialStream("COM5", responses=[])
    manager = SerialManager(serial_factory=lambda **kw: silent_stream)
    manager.connect("COM5", timeout=0.05)

    with pytest.raises(CommandTimeoutError):
        manager.send_command(build_ping_command(1), timeout=0.05)
    assert manager.pending_command_count == 0

    bad_stream = FakeSerialStream("COM5", responses=[b"{bad json\n"])
    manager2 = SerialManager(serial_factory=lambda **kw: bad_stream)
    manager2.connect("COM5", timeout=0.2)
    with pytest.raises(CommunicationError):
        manager2.send_command(build_ping_command(1), timeout=0.2)
    assert manager2.pending_command_count == 0


def test_unexpected_disconnect_clears_queue_and_never_replays_on_reconnect() -> None:
    first_stream = FakeSerialStream("COM6", fail_write_after=1, auto_echo_ack=True)
    second_stream = FakeSerialStream("COM6", auto_echo_ack=True)
    streams = iter([first_stream, second_stream])

    disconnect_reasons: list[str] = []
    manager = SerialManager(serial_factory=lambda **kw: next(streams))
    manager.register_disconnect_callback(disconnect_reasons.append)
    manager.connect("COM6", timeout=0.2)

    manager.queue_command(
        build_move_joint_command(1, {"base": 90.0}, speed=30.0)
    )
    manager.queue_command(
        build_move_joint_command(2, {"base": 110.0}, speed=30.0)
    )
    assert manager.pending_command_count == 2

    with pytest.raises(CommunicationError):
        manager.flush_queued_commands(timeout=0.2)

    assert manager.is_connected() is False
    assert manager.pending_command_count == 0
    assert len(disconnect_reasons) == 1

    assert manager.connect("COM6", timeout=0.2) is True
    assert manager.pending_command_count == 0
    assert len(second_stream.written_packets) == 0


def test_unexpected_disconnect_during_read_clears_pending() -> None:
    failing_read_stream = FakeSerialStream(
        "COM6",
        fail_read_exc=serial.SerialException("USB device removed"),
    )
    manager = SerialManager(serial_factory=lambda **kw: failing_read_stream)
    manager.connect("COM6", timeout=0.2)

    with pytest.raises(CommunicationError):
        manager.send_command(build_ping_command(1), timeout=0.2)
    assert manager.is_connected() is False
    assert manager.pending_command_count == 0


def test_priority_stop_clears_outbound_queue_and_sends_stop() -> None:
    stream = FakeSerialStream("COM8", auto_echo_ack=True)
    manager = SerialManager(serial_factory=lambda **kw: stream)
    manager.connect("COM8", timeout=0.2)

    manager.queue_command(build_move_joint_command(1, {"base": 45.0}, speed=20.0))
    manager.queue_command(build_move_joint_command(2, {"base": 135.0}, speed=20.0))
    assert manager.pending_command_count == 2

    stop_resp = manager.send_priority_stop(timeout=0.2)
    assert stop_resp.status == CommandStatus.STOPPED
    assert manager.pending_command_count == 0
    assert len(stream.written_packets) == 1
    sent = decode_command(stream.written_packets[0])
    assert sent["command"] == "STOP"
