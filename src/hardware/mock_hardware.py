from collections import deque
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
    MAX_SERVO_PULSE_US,
    MIN_SERVO_PULSE_US,
    build_config_servo_command,
    build_disable_pwm_command,
    build_move_joint_command,
    build_ping_command,
    build_set_servo_pulse_command,
    build_stop_command,
)
from src.utils.exceptions import (
    CommandTimeoutError,
    CommunicationError,
    EmergencyStopActiveError,
    SafetyViolationError,
)


DEFAULT_JOINT_CHANNELS: dict[str, int] = {
    "base": 0,
    "shoulder": 1,
    "elbow": 2,
    "gripper": 3,
}


class MockHardware(HardwareInterface):
    def __init__(
        self,
        response_delay_s: float = 0.0,
        servo_pulse_mode: bool = False,
        inject_connect_failure: bool = False,
        inject_timeout: bool = False,
        inject_disconnect: bool = False,
        inject_rejection: str | None = None,
        logger: logging.Logger | None = None,
    ) -> None:
        self._logger = logger or logging.getLogger(__name__)
        self.response_delay_s = max(0.0, float(response_delay_s))
        self.servo_pulse_mode = bool(servo_pulse_mode)
        self.inject_connect_failure = bool(inject_connect_failure)
        self.inject_timeout = bool(inject_timeout)
        self.inject_disconnect = bool(inject_disconnect)
        self.inject_rejection = inject_rejection

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._disconnect_event = threading.Event()

        self._connection_state = ConnectionState.DISCONNECTED
        self._port: str | None = None
        self._is_armed = False
        self._is_estopped = False
        self._last_error: str | None = None
        self._next_id = 1
        self._active_motion = False

        self._joint_angles_deg: dict[str, float] = {}
        self._servo_pulses_us: dict[int, int] = {}
        self._servo_configs: dict[int, dict[str, Any]] = {}
        self._pending_queue: deque[dict[str, Any]] = deque()
        self._command_history: list[dict[str, Any]] = []

    @property
    def command_history(self) -> list[dict[str, Any]]:
        with self._lock:
            return [dict(item) for item in self._command_history]

    @property
    def joint_angles_deg(self) -> dict[str, float]:
        with self._lock:
            return dict(self._joint_angles_deg)

    @property
    def servo_pulses_us(self) -> dict[int, int]:
        with self._lock:
            return dict(self._servo_pulses_us)

    @property
    def pending_command_count(self) -> int:
        with self._lock:
            return len(self._pending_queue)

    def clear_history(self) -> None:
        with self._lock:
            self._command_history.clear()

    def connect(
        self,
        port: str | None = None,
        baudrate: int = 115200,
        timeout: float = 1.0,
    ) -> bool:
        with self._lock:
            self._is_armed = False
            self._pending_queue.clear()
            self._stop_event.clear()
            self._disconnect_event.clear()
            if baudrate <= 0 or timeout <= 0:
                self._connection_state = ConnectionState.ERROR
                self._last_error = "Invalid serial parameters"
                return False
            if self.inject_connect_failure:
                self._connection_state = ConnectionState.ERROR
                self._port = None
                self._last_error = "Simulated connection failure"
                return False

            self._port = port if port else "MOCK"
            self._connection_state = ConnectionState.CONNECTED
            self._last_error = None
            self._logger.info("MockHardware connected on %s", self._port)
            return True

    def disconnect(self) -> None:
        with self._lock:
            self._is_armed = False
            self._active_motion = False
            self._connection_state = ConnectionState.DISCONNECTED
            self._port = None
            self._pending_queue.clear()
            self._disconnect_event.set()
            self._stop_event.set()
        self._logger.info("MockHardware disconnected")

    def simulate_unexpected_disconnect(
        self,
        reason: str = "Simulated unexpected disconnect",
    ) -> None:
        with self._lock:
            self._is_armed = False
            self._active_motion = False
            self._connection_state = ConnectionState.DISCONNECTED
            self._port = None
            self._last_error = reason
            self._pending_queue.clear()
            self._disconnect_event.set()
            self._stop_event.set()
        self._logger.error("MockHardware unexpected disconnect: %s", reason)

    def is_connected(self) -> bool:
        with self._lock:
            return self._connection_state == ConnectionState.CONNECTED

    def get_status(self) -> HardwareStatusSnapshot:
        with self._lock:
            return HardwareStatusSnapshot(
                connection_state=self._connection_state,
                port=self._port,
                is_mock=True,
                is_armed=self._is_armed,
                is_estopped=self._is_estopped,
                last_error=self._last_error,
            )

    def arm(self) -> None:
        with self._lock:
            if self._is_estopped:
                raise EmergencyStopActiveError(
                    "Cannot arm MockHardware while emergency stop is active"
                )
            if self._connection_state != ConnectionState.CONNECTED:
                raise SafetyViolationError("Cannot arm MockHardware while disconnected")
            self._is_armed = True
        self._logger.info("MockHardware armed")

    def disarm(self) -> None:
        with self._lock:
            self._is_armed = False
        self._logger.info("MockHardware disarmed")

    def is_armed(self) -> bool:
        with self._lock:
            return (
                self._connection_state == ConnectionState.CONNECTED
                and self._is_armed
            )

    def _next_command_id(self) -> int:
        cmd_id = self._next_id
        self._next_id += 1
        return cmd_id

    def _check_fault_injection(self, cmd: dict[str, Any]) -> HardwareResponse | None:
        if self.inject_disconnect:
            self.simulate_unexpected_disconnect("Injected unexpected disconnect")
            raise CommunicationError("Simulated unexpected disconnect")
        if self.inject_timeout:
            self._last_error = "Simulated command timeout"
            raise CommandTimeoutError(
                f"Simulated timeout for command {cmd['id']}"
            )
        if self.inject_rejection is not None:
            self._last_error = self.inject_rejection
            return HardwareResponse(
                command_id=int(cmd["id"]),
                status=CommandStatus.REJECTED,
                message=self.inject_rejection,
            )
        return None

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
            if self._connection_state != ConnectionState.CONNECTED:
                raise SafetyViolationError(
                    "Cannot send joint targets while MockHardware is disconnected"
                )
            if not self._is_armed:
                raise SafetyViolationError(
                    "Cannot send joint targets while MockHardware is disarmed"
                )

            cmd_id = self._next_command_id()
            cmd = build_move_joint_command(
                command_id=cmd_id,
                angles=targets_deg,
                speed=speed,
                source=source,
            )
            self._command_history.append(dict(cmd))
            self._pending_queue.append(cmd)

            try:
                injected = self._check_fault_injection(cmd)
                if injected is not None:
                    return injected
                delay = self.response_delay_s
                self._active_motion = True
                self._stop_event.clear()
                self._disconnect_event.clear()
            except Exception:
                if cmd in self._pending_queue:
                    self._pending_queue.remove(cmd)
                raise

        if delay > 0.0:
            woke = self._stop_event.wait(timeout=delay)
            with self._lock:
                self._active_motion = False
                if cmd in self._pending_queue:
                    self._pending_queue.remove(cmd)
                if self._disconnect_event.is_set():
                    raise CommunicationError("MockHardware disconnected during motion")
                if woke or self._is_estopped:
                    return HardwareResponse(
                        command_id=cmd_id,
                        status=CommandStatus.STOPPED,
                        message="Motion stopped during execution",
                    )

        with self._lock:
            self._active_motion = False
            if cmd in self._pending_queue:
                self._pending_queue.remove(cmd)
            if self._is_estopped:
                return HardwareResponse(
                    command_id=cmd_id,
                    status=CommandStatus.STOPPED,
                    message="Motion stopped by emergency stop",
                )
            for joint_name, angle_val in cmd["angles"].items():
                self._joint_angles_deg[joint_name] = float(angle_val)
                if self.servo_pulse_mode:
                    ch = self._resolve_channel_for_joint(joint_name)
                    if ch is not None:
                        self._servo_pulses_us[ch] = self._angle_to_pulse_us(ch, float(angle_val))
            self._last_error = None
            return HardwareResponse(
                command_id=cmd_id,
                status=CommandStatus.COMPLETED,
                message="Mock joint targets applied",
                payload={"angles": dict(self._joint_angles_deg)},
            )

    def send_servo_pulse(self, channel: int, pulse_us: int) -> HardwareResponse:
        with self._lock:
            if self._is_estopped:
                raise EmergencyStopActiveError(
                    "Cannot send servo pulse while emergency stop is active"
                )
            if self._connection_state != ConnectionState.CONNECTED:
                raise SafetyViolationError(
                    "Cannot send servo pulse while MockHardware is disconnected"
                )
            if not self._is_armed:
                raise SafetyViolationError(
                    "Cannot send servo pulse while MockHardware is disarmed"
                )

            cmd_id = self._next_command_id()
            cmd = build_set_servo_pulse_command(
                command_id=cmd_id,
                channel=channel,
                pulse_us=pulse_us,
            )
            self._command_history.append(dict(cmd))
            self._pending_queue.append(cmd)

            try:
                injected = self._check_fault_injection(cmd)
                if injected is not None:
                    return injected
                delay = self.response_delay_s
                self._stop_event.clear()
                self._disconnect_event.clear()
            except Exception:
                if cmd in self._pending_queue:
                    self._pending_queue.remove(cmd)
                raise

        if delay > 0.0:
            woke = self._stop_event.wait(timeout=delay)
            with self._lock:
                if cmd in self._pending_queue:
                    self._pending_queue.remove(cmd)
                if self._disconnect_event.is_set():
                    raise CommunicationError("MockHardware disconnected during pulse command")
                if woke or self._is_estopped:
                    return HardwareResponse(
                        command_id=cmd_id,
                        status=CommandStatus.STOPPED,
                        message="Servo pulse command stopped by emergency stop",
                    )

        with self._lock:
            if cmd in self._pending_queue:
                self._pending_queue.remove(cmd)
            if self._is_estopped:
                return HardwareResponse(
                    command_id=cmd_id,
                    status=CommandStatus.STOPPED,
                    message="Servo pulse stopped by emergency stop",
                )
            self._servo_pulses_us[cmd["channel"]] = cmd["pulse_us"]
            self._last_error = None
            return HardwareResponse(
                command_id=cmd_id,
                status=CommandStatus.COMPLETED,
                message="Mock servo pulse applied",
                payload={"channel": cmd["channel"], "pulse_us": cmd["pulse_us"]},
            )

    def emergency_stop(self) -> HardwareResponse:
        with self._lock:
            self._is_estopped = True
            self._is_armed = False
            self._active_motion = False
            self._pending_queue.clear()
            self._stop_event.set()
            cmd_id = self._next_command_id()
            cmd = build_stop_command(cmd_id)
            self._command_history.append(dict(cmd))

        self._logger.warning("MockHardware emergency stop triggered")
        return HardwareResponse(
            command_id=cmd_id,
            status=CommandStatus.STOPPED,
            message="Mock emergency stop active, PWM held",
        )

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._is_estopped = False
            self._stop_event.clear()
        self._logger.info("MockHardware emergency stop cleared (remains disarmed)")

    def ping(self) -> HardwareResponse:
        with self._lock:
            if self._connection_state != ConnectionState.CONNECTED:
                raise CommunicationError("Cannot ping MockHardware while disconnected")
            cmd_id = self._next_command_id()
            cmd = build_ping_command(cmd_id)
            self._command_history.append(dict(cmd))
            injected = self._check_fault_injection(cmd)
            if injected is not None:
                return injected
            return HardwareResponse(
                command_id=cmd_id,
                status=CommandStatus.COMPLETED,
                message="PONG",
            )

    def disable_pwm(self, channel: int | None = None) -> HardwareResponse:
        with self._lock:
            if self._connection_state != ConnectionState.CONNECTED:
                raise SafetyViolationError("Cannot disable PWM while disconnected")
            cmd_id = self._next_command_id()
            cmd = build_disable_pwm_command(cmd_id, channel=channel)
            self._command_history.append(dict(cmd))
            if channel is None:
                self._servo_pulses_us.clear()
            else:
                self._servo_pulses_us.pop(channel, None)
            return HardwareResponse(
                command_id=cmd_id,
                status=CommandStatus.COMPLETED,
                message="Mock PWM disabled",
            )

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
        with self._lock:
            if self._connection_state != ConnectionState.CONNECTED:
                raise SafetyViolationError("Cannot configure servo while disconnected")
            cmd_id = self._next_command_id()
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
            self._command_history.append(dict(cmd))
            cfg = self._servo_configs.setdefault(channel, {})
            for key, value in cmd.items():
                if key not in {"id", "command", "channel"}:
                    cfg[key] = value
            return HardwareResponse(
                command_id=cmd_id,
                status=CommandStatus.COMPLETED,
                message="Mock servo configured",
            )

    def _resolve_channel_for_joint(self, joint_name: str) -> int | None:
        for ch, cfg in self._servo_configs.items():
            if cfg.get("joint") == joint_name:
                return ch
        return DEFAULT_JOINT_CHANNELS.get(joint_name)

    def _angle_to_pulse_us(self, channel: int, angle_deg: float) -> int:
        cfg = self._servo_configs.get(channel, {})
        min_angle = float(cfg.get("min_angle_deg", 0.0))
        max_angle = float(cfg.get("max_angle_deg", 180.0))
        min_pulse = int(cfg.get("min_pulse_us", MIN_SERVO_PULSE_US))
        max_pulse = int(cfg.get("max_pulse_us", MAX_SERVO_PULSE_US))
        direction = int(cfg.get("direction", 1))

        span = max_angle - min_angle
        if span <= 0.0:
            ratio = 0.5
        else:
            ratio = (angle_deg - min_angle) / span
        ratio = max(0.0, min(1.0, ratio))
        if direction < 0:
            ratio = 1.0 - ratio
        pulse = int(round(min_pulse + ratio * (max_pulse - min_pulse)))
        return max(MIN_SERVO_PULSE_US, min(MAX_SERVO_PULSE_US, pulse))
