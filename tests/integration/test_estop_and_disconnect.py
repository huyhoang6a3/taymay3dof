import json
import threading
import time

import pytest
import serial

from src.hardware.hardware_interface import CommandStatus, ConnectionState
from src.hardware.mock_hardware import MockHardware
from src.hardware.protocol import decode_command
from src.hardware.serial_hardware import SerialHardware
from src.hardware.serial_manager import SerialManager
from src.utils.exceptions import (
    CommandTimeoutError,
    CommunicationError,
    EmergencyStopActiveError,
    SafetyViolationError,
)


class FakeArduinoStream:
    def __init__(self, fail_on_write_index: int | None = None) -> None:
        self.is_open = True
        self.written_commands: list[dict] = []
        self._fail_on_write_index = fail_on_write_index
        self._rx_queue: list[bytes] = []

    def write(self, data: bytes) -> int:
        if not self.is_open:
            raise serial.SerialException("Port closed")
        if (
            self._fail_on_write_index is not None
            and len(self.written_commands) >= self._fail_on_write_index
        ):
            raise serial.SerialException("USB disconnected unexpectedly")
        cmd = decode_command(data)
        self.written_commands.append(cmd)
        status = "STOPPED" if cmd["command"] == "STOP" else "COMPLETED"
        reply = (
            json.dumps(
                {
                    "id": cmd["id"],
                    "status": status,
                    "message": f"{cmd['command']} ok",
                },
                separators=(",", ":"),
            ).encode("utf-8")
            + b"\n"
        )
        self._rx_queue.append(reply)
        return len(data)

    def flush(self) -> None:
        return None

    def readline(self) -> bytes:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        return b""

    def close(self) -> None:
        self.is_open = False


def test_mock_hardware_safety_guards_and_arming() -> None:
    hw = MockHardware()
    status = hw.get_status()
    assert status.connection_state == ConnectionState.DISCONNECTED
    assert status.is_mock is True
    assert status.is_armed is False
    assert status.is_estopped is False

    with pytest.raises(SafetyViolationError):
        hw.arm()
    with pytest.raises(SafetyViolationError):
        hw.send_joint_targets({"base": 90.0}, speed=30.0)
    with pytest.raises(SafetyViolationError):
        hw.send_servo_pulse(0, 1500)

    assert hw.connect() is True
    assert hw.is_connected() is True
    assert hw.is_armed() is False

    with pytest.raises(SafetyViolationError):
        hw.send_joint_targets({"base": 90.0}, speed=30.0)
    with pytest.raises(SafetyViolationError):
        hw.send_servo_pulse(0, 1500)

    ping_resp = hw.ping()
    assert ping_resp.status == CommandStatus.COMPLETED

    hw.arm()
    assert hw.is_armed() is True

    move_resp = hw.send_joint_targets(
        {"base": 90.0, "shoulder": 75.0},
        speed=35.0,
        source="CARTESIAN",
    )
    assert move_resp.status == CommandStatus.COMPLETED
    assert hw.joint_angles_deg == {"base": 90.0, "shoulder": 75.0}

    pulse_resp = hw.send_servo_pulse(3, 1400)
    assert pulse_resp.status == CommandStatus.COMPLETED
    assert hw.servo_pulses_us[3] == 1400

    hw.disarm()
    assert hw.is_armed() is False
    with pytest.raises(SafetyViolationError):
        hw.send_joint_targets({"base": 95.0}, speed=20.0)


def test_mock_hardware_estop_interrupts_motion_and_blocks_until_cleared() -> None:
    hw = MockHardware(response_delay_s=0.5, servo_pulse_mode=True)
    hw.connect()

    estop_when_disarmed = hw.emergency_stop()
    assert estop_when_disarmed.status == CommandStatus.STOPPED
    assert hw.get_status().is_estopped is True
    with pytest.raises(EmergencyStopActiveError):
        hw.arm()
    with pytest.raises(EmergencyStopActiveError):
        hw.send_joint_targets({"base": 90.0}, speed=30.0)
    with pytest.raises(EmergencyStopActiveError):
        hw.send_servo_pulse(0, 1500)

    hw.clear_emergency_stop()
    assert hw.get_status().is_estopped is False
    assert hw.is_armed() is False

    hw.arm()
    results: list[CommandStatus] = []

    def run_slow_move() -> None:
        resp = hw.send_joint_targets({"base": 120.0}, speed=10.0)
        results.append(resp.status)

    worker = threading.Thread(target=run_slow_move)
    worker.start()
    time.sleep(0.05)

    stop_resp = hw.emergency_stop()
    worker.join(timeout=1.0)

    assert stop_resp.status == CommandStatus.STOPPED
    assert results == [CommandStatus.STOPPED]
    assert hw.joint_angles_deg == {}
    assert hw.get_status().is_estopped is True
    assert hw.is_armed() is False

    with pytest.raises(EmergencyStopActiveError):
        hw.send_joint_targets({"base": 100.0}, speed=20.0)


def test_mock_hardware_fault_injections_and_servo_pulse_mode() -> None:
    failing_hw = MockHardware(inject_connect_failure=True)
    assert failing_hw.connect() is False
    assert failing_hw.get_status().connection_state == ConnectionState.ERROR

    hw = MockHardware(servo_pulse_mode=True)
    hw.connect()
    hw.configure_servo(
        channel=0,
        min_pulse_us=600,
        max_pulse_us=2400,
        min_angle_deg=0.0,
        max_angle_deg=180.0,
        direction=1,
        joint="base",
    )
    hw.arm()
    hw.send_joint_targets({"base": 90.0}, speed=30.0)
    assert hw.servo_pulses_us[0] == 1500

    hw.inject_rejection = "Joint limit exceeded on firmware"
    rej = hw.send_joint_targets({"base": 45.0}, speed=30.0)
    assert rej.status == CommandStatus.REJECTED
    hw.inject_rejection = None

    hw.inject_timeout = True
    with pytest.raises(CommandTimeoutError):
        hw.send_joint_targets({"base": 45.0}, speed=30.0)
    hw.inject_timeout = False

    hw.inject_disconnect = True
    with pytest.raises(CommunicationError):
        hw.send_joint_targets({"base": 45.0}, speed=30.0)
    assert hw.is_connected() is False
    assert hw.is_armed() is False
    assert hw.pending_command_count == 0
    assert len(hw.command_history) >= 4


def test_serial_hardware_safety_estop_and_unexpected_disconnect_no_replay() -> None:
    stream1 = FakeArduinoStream(fail_on_write_index=1)
    stream2 = FakeArduinoStream()
    streams = iter([stream1, stream2])

    manager = SerialManager(serial_factory=lambda **kw: next(streams))
    hw = SerialHardware(serial_manager=manager)

    assert hw.connect(port=None) is False
    assert hw.get_status().connection_state == ConnectionState.ERROR

    with pytest.raises(SafetyViolationError):
        hw.arm()

    assert hw.connect(port="COM3", baudrate=115200, timeout=0.5) is True
    assert hw.get_status().is_mock is False
    assert hw.is_armed() is False

    with pytest.raises(SafetyViolationError):
        hw.send_joint_targets({"base": 90.0}, speed=30.0)
    with pytest.raises(SafetyViolationError):
        hw.send_servo_pulse(0, 1500)

    hw.arm()
    ok_resp = hw.send_joint_targets({"base": 90.0}, speed=30.0, source="JOINT")
    assert ok_resp.status == CommandStatus.COMPLETED

    with pytest.raises(CommunicationError):
        hw.send_joint_targets({"base": 110.0}, speed=30.0, source="JOINT")

    snap = hw.get_status()
    assert snap.connection_state == ConnectionState.DISCONNECTED
    assert snap.is_armed is False
    assert manager.pending_command_count == 0

    assert hw.connect(port="COM3", baudrate=115200, timeout=0.5) is True
    assert hw.is_armed() is False
    assert len(stream2.written_commands) == 0

    estop_resp = hw.emergency_stop()
    assert estop_resp.status == CommandStatus.STOPPED
    assert stream2.written_commands[-1]["command"] == "STOP"
    assert hw.get_status().is_estopped is True

    with pytest.raises(EmergencyStopActiveError):
        hw.send_joint_targets({"base": 80.0}, speed=20.0)
    with pytest.raises(EmergencyStopActiveError):
        hw.send_servo_pulse(0, 1500)

    hw.clear_emergency_stop()
    assert hw.is_armed() is False
    hw.arm()
    pulse_resp = hw.send_servo_pulse(0, 1500)
    assert pulse_resp.status == CommandStatus.COMPLETED

    disable_resp = hw.disable_pwm(0)
    assert disable_resp.status == CommandStatus.COMPLETED
    assert stream2.written_commands[-1]["command"] == "DISABLE_PWM"
