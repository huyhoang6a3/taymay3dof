from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class ConnectionState(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTING = "CONNECTING"
    CONNECTED = "CONNECTED"
    ERROR = "ERROR"


class CommandStatus(str, Enum):
    ACCEPTED = "ACCEPTED"
    RUNNING = "RUNNING"
    COMPLETED = "COMPLETED"
    REJECTED = "REJECTED"
    ERROR = "ERROR"
    STOPPED = "STOPPED"


@dataclass(frozen=True)
class HardwareResponse:
    command_id: int
    status: CommandStatus
    message: str
    payload: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class HardwareStatusSnapshot:
    connection_state: ConnectionState
    port: str | None
    is_mock: bool
    is_armed: bool
    is_estopped: bool
    last_error: str | None = None


class HardwareInterface(ABC):
    @abstractmethod
    def connect(
        self,
        port: str | None = None,
        baudrate: int = 115200,
        timeout: float = 1.0,
    ) -> bool:
        pass

    @abstractmethod
    def disconnect(self) -> None:
        pass

    @abstractmethod
    def is_connected(self) -> bool:
        pass

    @abstractmethod
    def get_status(self) -> HardwareStatusSnapshot:
        pass

    @abstractmethod
    def arm(self) -> None:
        pass

    @abstractmethod
    def disarm(self) -> None:
        pass

    @abstractmethod
    def is_armed(self) -> bool:
        pass

    @abstractmethod
    def send_joint_targets(
        self,
        targets_deg: dict[str, float],
        speed: float,
        source: str = "JOINT",
    ) -> HardwareResponse:
        pass

    @abstractmethod
    def send_servo_pulse(self, channel: int, pulse_us: int) -> HardwareResponse:
        pass

    @abstractmethod
    def emergency_stop(self) -> HardwareResponse:
        pass

    @abstractmethod
    def clear_emergency_stop(self) -> None:
        pass

    @abstractmethod
    def ping(self) -> HardwareResponse:
        pass
