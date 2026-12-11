import logging
import threading
from typing import Callable

from src.configuration.config_manager import ConfigManager
from src.configuration.models import RobotProfile
from src.configuration.preset_manager import PresetManager
from src.control.calibration_service import CalibrationService
from src.control.cartesian_controller import CartesianController
from src.control.gripper_controller import GripperController
from src.control.joint_controller import JointController
from src.domain.robot_model import RobotModel
from src.domain.robot_state import RobotState
from src.hardware.hardware_interface import HardwareInterface, HardwareResponse, HardwareStatusSnapshot
from src.hardware.mock_hardware import MockHardware
from src.hardware.serial_hardware import SerialHardware
from src.hardware.serial_manager import SerialManager, SerialPortInfo
from src.kinematics.forward_kinematics import ForwardKinematics
from src.kinematics.inverse_kinematics import InverseKinematics
from src.kinematics.workspace import WorkspaceAnalyzer
from src.motion.interpolation import MotionInterpolator
from src.motion.motion_validator import MotionValidator
from src.utils.exceptions import SafetyViolationError
from src.utils.logger import EventBusLogHandler


class ApplicationController:
    def __init__(
        self,
        config_manager: ConfigManager | None = None,
        preset_manager: PresetManager | None = None,
        hardware: HardwareInterface | None = None,
        mock_hardware: HardwareInterface | None = None,
        serial_hardware: HardwareInterface | None = None,
        logger: logging.Logger | None = None,
        event_handler: EventBusLogHandler | None = None,
    ) -> None:
        self._logger = logger or logging.getLogger("eezybotarm")
        self._event_handler = event_handler
        self._lock = threading.RLock()

        self._config_manager = config_manager if config_manager is not None else ConfigManager()
        self._preset_manager = (
            preset_manager
            if preset_manager is not None
            else PresetManager(presets_dir=self._config_manager.presets_dir)
        )

        self._custom_hardware = hardware
        self._mock_hardware = (
            mock_hardware
            if mock_hardware is not None
            else (
                hardware
                if hardware is not None and hardware.get_status().is_mock
                else MockHardware(logger=self._logger)
            )
        )
        self._serial_hardware = (
            serial_hardware
            if serial_hardware is not None
            else (
                hardware
                if hardware is not None and not hardware.get_status().is_mock
                else SerialHardware(logger=self._logger)
            )
        )
        self._hardware: HardwareInterface = (
            hardware if hardware is not None else self._mock_hardware
        )

        active_profile = self._config_manager.get_active_profile()
        self._robot_model = RobotModel(active_profile)
        self._fk = ForwardKinematics(self._robot_model)
        self._ik = InverseKinematics(self._robot_model, fk=self._fk)
        self._workspace = WorkspaceAnalyzer(self._robot_model, fk=self._fk)
        self._interpolator = MotionInterpolator(self._robot_model)
        self._motion_validator = MotionValidator(self._robot_model)

        initial_joints = dict(self._robot_model.home_angles)
        initial_xyz = self._fk.compute_tcp(initial_joints, validate=False)
        hw_status = self._hardware.get_status()
        self._robot_state = RobotState(
            estimated_joints=initial_joints,
            estimated_cartesian=initial_xyz,
            has_position_feedback=False,
            is_moving=False,
            is_armed=False,
            is_estopped=hw_status.is_estopped,
            active_profile_name=self._robot_model.profile_name,
            is_calibrated=self._robot_model.is_calibrated,
        )

        self._joint_controller = JointController(
            self._robot_model,
            self._robot_state,
            self._hardware,
            logger=self._logger,
            fk=self._fk,
        )
        self._gripper_controller = GripperController(
            self._robot_model,
            self._robot_state,
            self._hardware,
            logger=self._logger,
        )
        self._cartesian_controller = CartesianController(
            self._robot_model,
            self._robot_state,
            self._fk,
            self._ik,
            self._workspace,
            self._interpolator,
            self._motion_validator,
            self._hardware,
            logger=self._logger,
        )
        self._calibration_service = CalibrationService(
            self._config_manager,
            self._hardware,
            logger=self._logger,
        )

        self._profile_subscribers: list[Callable[[RobotModel], None]] = []
        self._state_subscribers: list[Callable[[RobotState], None]] = []

    @property
    def config_manager(self) -> ConfigManager:
        return self._config_manager

    @property
    def preset_manager(self) -> PresetManager:
        return self._preset_manager

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    @property
    def robot_state(self) -> RobotState:
        return self._robot_state

    @property
    def fk(self) -> ForwardKinematics:
        return self._fk

    @property
    def ik(self) -> InverseKinematics:
        return self._ik

    @property
    def workspace(self) -> WorkspaceAnalyzer:
        return self._workspace

    @property
    def interpolator(self) -> MotionInterpolator:
        return self._interpolator

    @property
    def motion_validator(self) -> MotionValidator:
        return self._motion_validator

    @property
    def joint_controller(self) -> JointController:
        return self._joint_controller

    @property
    def gripper_controller(self) -> GripperController:
        return self._gripper_controller

    @property
    def cartesian_controller(self) -> CartesianController:
        return self._cartesian_controller

    @property
    def calibration_service(self) -> CalibrationService:
        return self._calibration_service

    @property
    def hardware(self) -> HardwareInterface:
        return self._hardware

    @property
    def logger(self) -> logging.Logger:
        return self._logger

    @property
    def event_handler(self) -> EventBusLogHandler | None:
        return self._event_handler

    def subscribe_profile_changed(self, callback: Callable[[RobotModel], None]) -> None:
        with self._lock:
            if callback not in self._profile_subscribers:
                self._profile_subscribers.append(callback)

    def unsubscribe_profile_changed(self, callback: Callable[[RobotModel], None]) -> None:
        with self._lock:
            if callback in self._profile_subscribers:
                self._profile_subscribers.remove(callback)

    def subscribe_state_changed(self, callback: Callable[[RobotState], None]) -> None:
        with self._lock:
            if callback not in self._state_subscribers:
                self._state_subscribers.append(callback)

    def unsubscribe_state_changed(self, callback: Callable[[RobotState], None]) -> None:
        with self._lock:
            if callback in self._state_subscribers:
                self._state_subscribers.remove(callback)

    def _notify_profile_changed(self) -> None:
        with self._lock:
            subscribers = list(self._profile_subscribers)
            model = self._robot_model
        for cb in subscribers:
            cb(model)

    def _notify_state_changed(self) -> None:
        with self._lock:
            subscribers = list(self._state_subscribers)
            snapshot = self._robot_state.snapshot()
        for cb in subscribers:
            cb(snapshot)

    def sync_state_from_hardware(self) -> HardwareStatusSnapshot:
        status = self._hardware.get_status()
        self._robot_state.is_armed = status.is_armed and self._hardware.is_connected()
        self._robot_state.is_estopped = status.is_estopped
        return status

    def list_available_ports(self) -> list[SerialPortInfo]:
        serial_mgr = getattr(self._serial_hardware, "_serial_manager", None)
        if isinstance(serial_mgr, SerialManager):
            return serial_mgr.list_available_ports()
        return SerialManager(logger=self._logger).list_available_ports()

    def _set_active_hardware(self, hardware: HardwareInterface) -> None:
        self._hardware = hardware
        self._joint_controller.set_hardware(hardware)
        self._gripper_controller.set_hardware(hardware)
        self._cartesian_controller.set_hardware(hardware)
        self._calibration_service.set_hardware(hardware)

    def connect(
        self,
        port: str | None = None,
        use_mock: bool = False,
        baudrate: int | None = None,
        timeout: float | None = None,
    ) -> bool:
        with self._lock:
            if self._robot_state.is_moving:
                raise SafetyViolationError(
                    "Cannot change hardware connection while robot is moving"
                )

            if self._hardware.is_connected():
                self._hardware.disarm()
                self._hardware.disconnect()

            if self._custom_hardware is not None and not use_mock and (
                port is None or port == "MOCK"
            ):
                target_hw = self._custom_hardware
            elif use_mock or port is None or port.strip().upper() == "MOCK":
                target_hw = self._mock_hardware
            else:
                target_hw = self._serial_hardware

            self._set_active_hardware(target_hw)
            comm = self._robot_model.profile.communication
            eff_baud = comm.baudrate if baudrate is None else baudrate
            eff_timeout = comm.timeout_s if timeout is None else timeout
            eff_port = "MOCK" if target_hw.get_status().is_mock and port is None else port

            connected = target_hw.connect(
                port=eff_port,
                baudrate=eff_baud,
                timeout=eff_timeout,
            )
            self._robot_state.is_armed = False
            self._robot_state.is_moving = False
            self._robot_state.is_estopped = target_hw.get_status().is_estopped
            self._logger.info(
                "Hardware connect(%s, mock=%s) -> %s (disarmed, no auto-home)",
                eff_port,
                target_hw.get_status().is_mock,
                connected,
            )
        self._notify_state_changed()
        return connected

    def disconnect(self) -> None:
        with self._lock:
            self._cartesian_controller.cancel_active_motion()
            self._robot_state.is_moving = False
            self._robot_state.is_armed = False
            if self._hardware.is_connected():
                self._hardware.disarm()
            self._hardware.disconnect()
            self._robot_state.is_estopped = self._hardware.get_status().is_estopped
            self._logger.info("Hardware disconnected; pending motions cleared and disarmed")
        self._notify_state_changed()

    def arm(self) -> None:
        with self._lock:
            self._hardware.arm()
            self.sync_state_from_hardware()
            self._logger.info("Hardware armed explicitly")
        self._notify_state_changed()

    def disarm(self) -> None:
        with self._lock:
            self._hardware.disarm()
            self.sync_state_from_hardware()
            self._logger.info("Hardware disarmed")
        self._notify_state_changed()

    def emergency_stop(self) -> HardwareResponse:
        with self._lock:
            self._robot_state.is_estopped = True
            self._robot_state.is_armed = False
            self._robot_state.is_moving = False
            self._cartesian_controller.cancel_active_motion()
            response = self._hardware.emergency_stop()
            self.sync_state_from_hardware()
            self._logger.warning("Application emergency stop executed: %s", response.message)
        self._notify_state_changed()
        return response

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._hardware.clear_emergency_stop()
            self.sync_state_from_hardware()
            self._logger.info("Emergency stop cleared (hardware remains disarmed)")
        self._notify_state_changed()

    def _rebuild_from_profile(self, profile: RobotProfile) -> RobotModel:
        new_model = RobotModel(profile)
        new_fk = ForwardKinematics(new_model)
        new_ik = InverseKinematics(new_model, fk=new_fk)
        new_workspace = WorkspaceAnalyzer(new_model, fk=new_fk)
        new_interpolator = MotionInterpolator(new_model)
        new_validator = MotionValidator(new_model)

        self._robot_model = new_model
        self._fk = new_fk
        self._ik = new_ik
        self._workspace = new_workspace
        self._interpolator = new_interpolator
        self._motion_validator = new_validator

        self._joint_controller.update_model(new_model, fk=new_fk)
        self._gripper_controller.update_model(new_model)
        self._cartesian_controller.update_components(
            new_model,
            new_fk,
            new_ik,
            new_workspace,
            new_interpolator,
            new_validator,
        )

        self._robot_state.active_profile_name = new_model.profile_name
        self._robot_state.is_calibrated = new_model.is_calibrated

        current_joints = dict(self._robot_state.estimated_joints)
        if not current_joints or not new_model.constraints.is_within_limits(
            current_joints, require_all=True
        ):
            next_joints = dict(new_model.home_angles)
        else:
            next_joints = current_joints
        next_xyz = new_fk.compute_tcp(next_joints, validate=False)
        self._robot_state.update_estimated_state(
            estimated_joints=next_joints,
            estimated_cartesian=next_xyz,
            is_moving=False,
        )
        return new_model

    def switch_profile(self, profile_name: str) -> RobotModel:
        with self._lock:
            if self._robot_state.is_moving:
                raise SafetyViolationError(
                    "Cannot switch active profile while robot is moving"
                )
            profile = self._config_manager.switch_profile(
                profile_name,
                robot_is_moving=self._robot_state.is_moving,
            )
            new_model = self._rebuild_from_profile(profile)
            self._logger.info("Switched active profile to '%s'", new_model.profile_name)
        self._notify_profile_changed()
        self._notify_state_changed()
        return new_model

    def apply_profile(self, profile: RobotProfile) -> RobotModel:
        with self._lock:
            if self._robot_state.is_moving:
                raise SafetyViolationError(
                    "Cannot apply profile while robot is moving"
                )
            saved = self._config_manager.apply_profile(
                profile,
                robot_is_moving=self._robot_state.is_moving,
            )
            new_model = self._rebuild_from_profile(saved)
            self._logger.info("Applied profile '%s'", new_model.profile_name)
        self._notify_profile_changed()
        self._notify_state_changed()
        return new_model

    def restore_default_profile(self) -> RobotModel:
        with self._lock:
            if self._robot_state.is_moving:
                raise SafetyViolationError(
                    "Cannot restore default profile while robot is moving"
                )
            profile = self._config_manager.restore_default(
                robot_is_moving=self._robot_state.is_moving
            )
            new_model = self._rebuild_from_profile(profile)
            self._logger.info("Restored default profile '%s'", new_model.profile_name)
        self._notify_profile_changed()
        self._notify_state_changed()
        return new_model

    def restore_backup_profile(self, profile_name: str | None = None) -> RobotModel:
        with self._lock:
            if self._robot_state.is_moving:
                raise SafetyViolationError(
                    "Cannot restore backup profile while robot is moving"
                )
            profile = self._config_manager.restore_backup(
                profile_name=profile_name,
                robot_is_moving=self._robot_state.is_moving,
            )
            if profile.profile_name != self._config_manager.get_active_profile_name():
                profile = self._config_manager.switch_profile(
                    profile.profile_name,
                    robot_is_moving=False,
                )
            new_model = self._rebuild_from_profile(profile)
            self._logger.info("Restored backup profile '%s'", new_model.profile_name)
        self._notify_profile_changed()
        self._notify_state_changed()
        return new_model
