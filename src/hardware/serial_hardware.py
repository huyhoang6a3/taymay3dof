import logging
import threading
from typing import Any

from src.hardware.hardware_interface import (
    CommandStatus,
    ConnectionState,
    HardwareInterface,
    HardwareResponse,
    HardwareStatusSnapshot,
)
from src.hardware.protocol import (
    build_config_servo_command,
    build_disable_pwm_command,
    build_get_status_command,
    build_move_joint_command,
    build_ping_command,
    build_set_servo_pulse_command,
)
from src.hardware.serial_manager import SerialManager
from src.utils.exceptions import (
    CommunicationError,
    EmergencyStopActiveError,
    SafetyViolationError,
)


class SerialHardware(HardwareInterface):
    def __init__(
        self,
        serial_manager: SerialManager | None = None,
        logger: logging.Logger | None = None,
    ) -> None:
        self._logger = logger or logging.getLogger(__name__)
        self._serial_manager = serial_manager or SerialManager(logger=self._logger)
        self._lock = threading.RLock()
        self._connection_state = ConnectionState.DISCONNECTED
        self._is_armed = False
        self._is_estopped = False
        self._last_error: str | None = None
        self._serial_manager.register_disconnect_callback(self._on_unexpected_disconnect)

    def _on_unexpected_disconnect(self, reason: str) -> None:
        with self._lock:
            self._is_armed = False
            self._connection_state = ConnectionState.DISCONNECTED
            self._last_error = reason
        self._logger.error("SerialHardware disarmed after unexpected disconnect: %s", reason)

    def connect(
        self,
        port: str | None = None,
        baudrate: int = 115200,
        timeout: float = 1.0,
    ) -> bool:
        with self._lock:
            self._is_armed = False
            if not port or not isinstance(port, str) or not port.strip():
                self._connection_state = ConnectionState.ERROR
                self._last_error = "Serial port is required"
                return False
            self._connection_state = ConnectionState.CONNECTING
            self._last_error = None

        try:
            opened = self._serial_manager.connect(
                port=port,
                baudrate=baudrate,
                timeout=timeout,
            )
        except CommunicationError as exc:
            with self._lock:
                self._connection_state = ConnectionState.ERROR
                self._is_armed = False
                self._last_error = str(exc)
            return False

        with self._lock:
            if opened:
                self._connection_state = ConnectionState.CONNECTED
                self._last_error = None
            else:
                self._connection_state = ConnectionState.ERROR
                self._last_error = "Serial connection returned False"
            self._is_armed = False
            return opened

    def disconnect(self) -> None:
        with self._lock:
            self._is_armed = False
        self._serial_manager.disconnect()
        with self._lock:
            self._connection_state = ConnectionState.DISCONNECTED

    def is_connected(self) -> bool:
        connected = self._serial_manager.is_connected()
        with self._lock:
            if not connected and self._connection_state == ConnectionState.CONNECTED:
                self._connection_state = ConnectionState.DISCONNECTED
                self._is_armed = False
            return connected

    def get_status(self) -> HardwareStatusSnapshot:
        connected = self.is_connected()
        with self._lock:
            state = self._connection_state
            if connected:
                state = ConnectionState.CONNECTED
            return HardwareStatusSnapshot(
                connection_state=state,
                port=self._serial_manager.port,
                is_mock=False,
                is_armed=self._is_armed,
                is_estopped=self._is_estopped,
                last_error=self._last_error,
            )

    def arm(self) -> None:
        with self._lock:
            if self._is_estopped:
                raise EmergencyStopActiveError(
                    "Cannot arm hardware while emergency stop is active"
                )
            if not self.is_connected():
                raise SafetyViolationError("Cannot arm hardware while disconnected")
            self._is_armed = True
        self._logger.info("SerialHardware armed")

    def disarm(self) -> None:
        with self._lock:
            self._is_armed = False
        self._logger.info("SerialHardware disarmed")

    def is_armed(self) -> bool:
        with self._lock:
            return self._is_armed and self.is_connected()

    def send_joint_targets(
        self,
        targets_deg: dict[str, float],
        speed: float,
        source: str = "JOINT",
    ) -> HardwareResponse:
        with self._lock:
            if self._is_estopped:
                raise EmergencyStopActiveError(
                    "Cannot send joint targets while emergency stop is active"
                )
            if not self.is_connected():
                raise SafetyViolationError(
                    "Cannot send joint targets while hardware is disconnected"
                )
            if not self._is_armed:
                raise SafetyViolationError(
                    "Cannot send joint targets while hardware is disarmed"
                )

        cmd_id = self._serial_manager.next_command_id()
        cmd = build_move_joint_command(
            command_id=cmd_id,
            angles=targets_deg,
            speed=speed,
            source=source,
        )
        return self._dispatch_command(cmd)

    def send_servo_pulse(self, channel: int, pulse_us: int) -> HardwareResponse:
        with self._lock:
            if self._is_estopped:
                raise EmergencyStopActiveError(
                    "Cannot send servo pulse while emergency stop is active"
                )
            if not self.is_connected():
                raise SafetyViolationError(
                    "Cannot send servo pulse while hardware is disconnected"
                )
            if not self._is_armed:
                raise SafetyViolationError(
                    "Cannot send servo pulse while hardware is disarmed"
                )

        cmd_id = self._serial_manager.next_command_id()
        cmd = build_set_servo_pulse_command(
            command_id=cmd_id,
            channel=channel,
            pulse_us=pulse_us,
        )
        return self._dispatch_command(cmd)

    def emergency_stop(self) -> HardwareResponse:
        with self._lock:
            self._is_estopped = True
            self._is_armed = False
            connected = self.is_connected()

        if not connected:
            self._logger.warning("Emergency stop latched while SerialHardware disconnected")
            return HardwareResponse(
                command_id=0,
                status=CommandStatus.STOPPED,
                message="Emergency stop latched locally while disconnected",
            )

        try:
            response = self._serial_manager.send_priority_stop()
            self._logger.warning("SerialHardware emergency stop executed: %s", response.message)
            return response
        except CommunicationError as exc:
            with self._lock:
                self._last_error = str(exc)
                if not self._serial_manager.is_connected():
                    self._connection_state = ConnectionState.DISCONNECTED
            self._logger.error("Emergency stop latched with serial error: %s", exc)
            return HardwareResponse(
                command_id=0,
                status=CommandStatus.STOPPED,
                message=f"Emergency stop latched locally after serial error: {exc}",
            )

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._is_estopped = False
        self._logger.info("SerialHardware emergency stop cleared (remains disarmed)")

    def ping(self) -> HardwareResponse:
        if not self.is_connected():
            raise CommunicationError("Cannot ping while disconnected")
        cmd_id = self._serial_manager.next_command_id()
        cmd = build_ping_command(cmd_id)
        return self._dispatch_command(cmd)

    def refresh_status(self) -> HardwareResponse:
        if not self.is_connected():
            raise CommunicationError("Cannot query status while disconnected")
        cmd_id = self._serial_manager.next_command_id()
        cmd = build_get_status_command(cmd_id)
        return self._dispatch_command(cmd)

    def disable_pwm(self, channel: int | None = None) -> HardwareResponse:
        if not self.is_connected():
            raise SafetyViolationError("Cannot disable PWM while disconnected")
        cmd_id = self._serial_manager.next_command_id()
        cmd = build_disable_pwm_command(cmd_id, channel=channel)
        return self._dispatch_command(cmd)

    def configure_servo(
        self,
        channel: int,
        min_pulse_us: int | None = None,
        max_pulse_us: int | None = None,
        neutral_pulse_us: int | None = None,
        min_angle_deg: float | None = None,
        max_angle_deg: float | None = None,
        direction: int | None = None,
        pwm_freq_hz: int | None = None,
        joint: str | None = None,
    ) -> HardwareResponse:
        if not self.is_connected():
            raise SafetyViolationError("Cannot configure servo while disconnected")
        cmd_id = self._serial_manager.next_command_id()
        cmd = build_config_servo_command(
            command_id=cmd_id,
            channel=channel,
            min_pulse_us=min_pulse_us,
            max_pulse_us=max_pulse_us,
            neutral_pulse_us=neutral_pulse_us,
            min_angle_deg=min_angle_deg,
            max_angle_deg=max_angle_deg,
            direction=direction,
            pwm_freq_hz=pwm_freq_hz,
            joint=joint,
        )
        return self._dispatch_command(cmd)

    def _dispatch_command(self, cmd: dict[str, Any]) -> HardwareResponse:
        try:
            response = self._serial_manager.send_command(cmd)
        except CommunicationError as exc:
            with self._lock:
                self._last_error = str(exc)
                if not self._serial_manager.is_connected():
                    self._is_armed = False
                    self._connection_state = ConnectionState.DISCONNECTED
            raise

        with self._lock:
            if response.status in (CommandStatus.ERROR, CommandStatus.REJECTED):
                self._last_error = response.message
            else:
                self._last_error = None
        return response
