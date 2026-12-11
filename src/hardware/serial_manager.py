from collections import deque
from dataclasses import dataclass
import logging
import threading
import time
from typing import Any, Callable

import serial
import serial.tools.list_ports

from src.hardware.hardware_interface import CommandStatus, HardwareResponse
from src.hardware.protocol import (
    ProtocolError,
    build_stop_command,
    decode_response,
    encode_command,
)
from src.utils.exceptions import CommandTimeoutError, CommunicationError


@dataclass(frozen=True)
class SerialPortInfo:
    device: str
    description: str = ""
    hwid: str = ""


class SerialManager:
    def __init__(
        self,
        serial_factory: Callable[..., Any] | None = None,
        port_lister: Callable[[], Any] | None = None,
        logger: logging.Logger | None = None,
        startup_delay_s: float = 0.0,
        default_timeout: float = 1.0,
    ) -> None:
        self._serial_factory = serial_factory or serial.Serial
        self._port_lister = port_lister or serial.tools.list_ports.comports
        self._logger = logger or logging.getLogger(__name__)
        self._startup_delay_s = max(0.0, float(startup_delay_s))
        self._default_timeout = max(0.01, float(default_timeout))

        self._state_lock = threading.RLock()
        self._io_lock = threading.RLock()
        self._stop_requested = threading.Event()

        self._serial: Any = None
        self._port: str | None = None
        self._baudrate: int = 115200
        self._connected: bool = False
        self._last_error: str | None = None
        self._next_id: int = 1

        self._pending_commands: dict[int, dict[str, Any]] = {}
        self._outbound_queue: deque[dict[str, Any]] = deque()
        self._unsolicited_responses: deque[HardwareResponse] = deque(maxlen=64)
        self._disconnect_callbacks: list[Callable[[str], None]] = []

    @property
    def port(self) -> str | None:
        with self._state_lock:
            return self._port

    @property
    def last_error(self) -> str | None:
        with self._state_lock:
            return self._last_error

    @property
    def pending_command_count(self) -> int:
        with self._state_lock:
            return len(self._pending_commands) + len(self._outbound_queue)

    def register_disconnect_callback(self, callback: Callable[[str], None]) -> None:
        with self._state_lock:
            if callback not in self._disconnect_callbacks:
                self._disconnect_callbacks.append(callback)

    def unregister_disconnect_callback(self, callback: Callable[[str], None]) -> None:
        with self._state_lock:
            if callback in self._disconnect_callbacks:
                self._disconnect_callbacks.remove(callback)

    def list_available_ports(self) -> list[SerialPortInfo]:
        try:
            raw_ports = self._port_lister()
        except Exception as exc:
            self._logger.error("Failed to enumerate serial ports: %s", exc)
            raise CommunicationError(f"Failed to list serial ports: {exc}") from exc

        ports: list[SerialPortInfo] = []
        for item in raw_ports:
            if isinstance(item, SerialPortInfo):
                ports.append(item)
            elif isinstance(item, str):
                ports.append(SerialPortInfo(device=item))
            elif isinstance(item, dict):
                ports.append(
                    SerialPortInfo(
                        device=str(item.get("device", "")),
                        description=str(item.get("description", "")),
                        hwid=str(item.get("hwid", "")),
                    )
                )
            else:
                ports.append(
                    SerialPortInfo(
                        device=str(getattr(item, "device", item)),
                        description=str(getattr(item, "description", "")),
                        hwid=str(getattr(item, "hwid", "")),
                    )
                )
        return ports

    def is_connected(self) -> bool:
        with self._state_lock:
            if not self._connected or self._serial is None:
                return False
            return bool(getattr(self._serial, "is_open", True))

    def next_command_id(self) -> int:
        with self._state_lock:
            cmd_id = self._next_id
            self._next_id += 1
            return cmd_id

    def connect(
        self,
        port: str,
        baudrate: int = 115200,
        timeout: float = 1.0,
    ) -> bool:
        if not isinstance(port, str) or not port.strip():
            raise CommunicationError("Serial port must be a non-empty string")
        if baudrate <= 0:
            raise CommunicationError(f"Invalid baudrate: {baudrate}")
        if timeout <= 0:
            raise CommunicationError(f"Invalid timeout: {timeout}")

        self.disconnect()

        try:
            serial_obj = self._serial_factory(
                port=port,
                baudrate=baudrate,
                timeout=timeout,
            )
        except Exception as exc:
            with self._state_lock:
                self._connected = False
                self._serial = None
                self._port = None
                self._last_error = str(exc)
                self._pending_commands.clear()
                self._outbound_queue.clear()
            self._logger.error("Failed to open serial port %s: %s", port, exc)
            raise CommunicationError(f"Failed to connect to {port}: {exc}") from exc

        if hasattr(serial_obj, "is_open") and not bool(serial_obj.is_open):
            with self._state_lock:
                self._connected = False
                self._serial = None
                self._port = None
                self._last_error = f"Serial port {port} did not open"
                self._pending_commands.clear()
                self._outbound_queue.clear()
            raise CommunicationError(f"Serial port {port} failed to open")

        if self._startup_delay_s > 0.0:
            time.sleep(self._startup_delay_s)

        for reset_method in ("reset_input_buffer", "reset_output_buffer"):
            fn = getattr(serial_obj, reset_method, None)
            if callable(fn):
                try:
                    fn()
                except Exception:
                    pass

        with self._state_lock:
            self._serial = serial_obj
            self._port = port
            self._baudrate = baudrate
            self._default_timeout = float(timeout)
            self._connected = True
            self._last_error = None
            self._pending_commands.clear()
            self._outbound_queue.clear()
            self._stop_requested.clear()

        self._logger.info("Connected to serial port %s at %d baud", port, baudrate)
        return True

    def disconnect(self) -> None:
        with self._state_lock:
            serial_obj = self._serial
            prev_port = self._port
            self._serial = None
            self._port = None
            self._connected = False
            self._pending_commands.clear()
            self._outbound_queue.clear()
            self._stop_requested.clear()

        if serial_obj is not None:
            close_fn = getattr(serial_obj, "close", None)
            if callable(close_fn):
                try:
                    close_fn()
                except Exception as exc:
                    self._logger.warning("Error closing serial port %s: %s", prev_port, exc)

        if prev_port is not None:
            self._logger.info("Disconnected from serial port %s", prev_port)

    def queue_command(self, command: dict[str, Any]) -> int:
        with self._state_lock:
            if not self.is_connected():
                raise CommunicationError("Cannot queue command while disconnected")
            cmd = dict(command)
            if "id" not in cmd:
                cmd["id"] = self.next_command_id()
            encode_command(cmd)
            self._outbound_queue.append(cmd)
            return int(cmd["id"])

    def flush_queued_commands(self, timeout: float | None = None) -> list[HardwareResponse]:
        responses: list[HardwareResponse] = []
        while True:
            with self._state_lock:
                if not self.is_connected():
                    self._outbound_queue.clear()
                    self._pending_commands.clear()
                    raise CommunicationError("Serial port disconnected while flushing queue")
                if not self._outbound_queue:
                    break
                cmd = self._outbound_queue.popleft()
            responses.append(self.send_command(cmd, timeout=timeout))
        return responses

    def send_command(
        self,
        command: dict[str, Any],
        timeout: float | None = None,
        wait_for_completion: bool = False,
    ) -> HardwareResponse:
        cmd = dict(command)
        if "id" not in cmd:
            cmd["id"] = self.next_command_id()

        encoded = encode_command(cmd)
        cmd_id = int(cmd["id"])
        effective_timeout = self._default_timeout if timeout is None else float(timeout)
        if effective_timeout <= 0:
            raise CommunicationError(f"Timeout must be positive, got {effective_timeout}")

        with self._state_lock:
            if not self.is_connected():
                raise CommunicationError("Serial port is not connected")
            self._pending_commands[cmd_id] = cmd

        try:
            with self._io_lock:
                serial_obj = self._require_open_serial()
                self._write_packet(serial_obj, encoded)
                self._logger.debug("TX [%d]: %s", cmd_id, encoded.decode("utf-8").strip())

                deadline = time.monotonic() + effective_timeout
                while True:
                    if self._stop_requested.is_set() and cmd.get("command") != "STOP":
                        raise CommunicationError("Command aborted due to priority STOP")

                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise CommandTimeoutError(
                            f"Timed out waiting for response to command {cmd_id}"
                        )

                    line = self._read_line(serial_obj)
                    if not line:
                        if not getattr(serial_obj, "is_open", True):
                            self._handle_unexpected_disconnect("Serial stream closed unexpectedly")
                            raise CommunicationError("Serial stream closed unexpectedly")
                        if time.monotonic() >= deadline:
                            raise CommandTimeoutError(
                                f"Timed out waiting for response to command {cmd_id}"
                            )
                        time.sleep(min(0.005, max(0.0, deadline - time.monotonic())))
                        continue

                    try:
                        response = decode_response(line)
                    except ProtocolError as exc:
                        self._logger.warning("Malformed serial response: %s", exc)
                        raise CommunicationError(f"Malformed response from controller: {exc}") from exc

                    self._logger.debug(
                        "RX [%d]: status=%s message=%s",
                        response.command_id,
                        response.status.value,
                        response.message,
                    )

                    if response.command_id != cmd_id:
                        with self._state_lock:
                            if response.status in (
                                CommandStatus.COMPLETED,
                                CommandStatus.REJECTED,
                                CommandStatus.ERROR,
                                CommandStatus.STOPPED,
                            ):
                                self._pending_commands.pop(response.command_id, None)
                            self._unsolicited_responses.append(response)
                        continue

                    if (
                        wait_for_completion
                        and response.status in (CommandStatus.ACCEPTED, CommandStatus.RUNNING)
                    ):
                        continue

                    return response
        finally:
            with self._state_lock:
                self._pending_commands.pop(cmd_id, None)

    def send_priority_stop(self, timeout: float | None = None) -> HardwareResponse:
        self._stop_requested.set()
        with self._state_lock:
            self._outbound_queue.clear()
            self._pending_commands.clear()
            if not self.is_connected():
                self._stop_requested.clear()
                raise CommunicationError("Serial port is not connected for priority STOP")
            stop_id = self.next_command_id()

        stop_cmd = build_stop_command(stop_id)
        try:
            with self._io_lock:
                self._stop_requested.clear()
                return self.send_command(stop_cmd, timeout=timeout, wait_for_completion=False)
        finally:
            self._stop_requested.clear()

    def pop_unsolicited_responses(self) -> list[HardwareResponse]:
        with self._state_lock:
            items = list(self._unsolicited_responses)
            self._unsolicited_responses.clear()
            return items

    def _require_open_serial(self) -> Any:
        with self._state_lock:
            if not self._connected or self._serial is None:
                raise CommunicationError("Serial port is not connected")
            if not getattr(self._serial, "is_open", True):
                self._handle_unexpected_disconnect("Serial port is closed")
                raise CommunicationError("Serial port is closed")
            return self._serial

    def _write_packet(self, serial_obj: Any, data: bytes) -> None:
        try:
            serial_obj.write(data)
            flush_fn = getattr(serial_obj, "flush", None)
            if callable(flush_fn):
                flush_fn()
        except (serial.SerialException, OSError, ValueError) as exc:
            self._handle_unexpected_disconnect(str(exc))
            raise CommunicationError(f"Unexpected serial write failure: {exc}") from exc

    def _read_line(self, serial_obj: Any) -> bytes:
        try:
            raw = serial_obj.readline()
        except (serial.SerialException, OSError, ValueError) as exc:
            self._handle_unexpected_disconnect(str(exc))
            raise CommunicationError(f"Unexpected serial read failure: {exc}") from exc

        if isinstance(raw, str):
            return raw.encode("utf-8")
        if raw is None:
            return b""
        return bytes(raw)

    def _handle_unexpected_disconnect(self, reason: str) -> None:
        callbacks: list[Callable[[str], None]] = []
        with self._state_lock:
            serial_obj = self._serial
            port_name = self._port
            self._serial = None
            self._connected = False
            self._port = None
            self._last_error = reason
            self._pending_commands.clear()
            self._outbound_queue.clear()
            callbacks = list(self._disconnect_callbacks)

        if serial_obj is not None:
            close_fn = getattr(serial_obj, "close", None)
            if callable(close_fn):
                try:
                    close_fn()
                except Exception:
                    pass

        self._logger.error(
            "Unexpected serial disconnect on port %s: %s",
            port_name or "<unknown>",
            reason,
        )
        for callback in callbacks:
            try:
                callback(reason)
            except Exception:
                pass
