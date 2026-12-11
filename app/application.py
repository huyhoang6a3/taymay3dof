import logging
from pathlib import Path

from app.controllers.app_controller import ApplicationController
from src.configuration.config_manager import ConfigManager
from src.configuration.preset_manager import PresetManager
from src.hardware.hardware_interface import HardwareInterface
from src.utils.logger import EventBusLogHandler, close_logging, setup_logging


class RobotApplication:
    def __init__(
        self,
        project_root: Path | None = None,
        config_manager: ConfigManager | None = None,
        preset_manager: PresetManager | None = None,
        hardware: HardwareInterface | None = None,
        mock_hardware: HardwareInterface | None = None,
        serial_hardware: HardwareInterface | None = None,
        logger_name: str = "eezybotarm",
        log_level: int = logging.INFO,
    ) -> None:
        self._config_manager = (
            config_manager
            if config_manager is not None
            else ConfigManager(project_root=project_root)
        )
        self._preset_manager = (
            preset_manager
            if preset_manager is not None
            else PresetManager(presets_dir=self._config_manager.presets_dir)
        )
        self._logger, self._event_handler = setup_logging(
            log_dir=self._config_manager.logs_dir,
            logger_name=logger_name,
            level=log_level,
        )
        self._controller = ApplicationController(
            config_manager=self._config_manager,
            preset_manager=self._preset_manager,
            hardware=hardware,
            mock_hardware=mock_hardware,
            serial_hardware=serial_hardware,
            logger=self._logger,
            event_handler=self._event_handler,
        )

    @property
    def config_manager(self) -> ConfigManager:
        return self._config_manager

    @property
    def preset_manager(self) -> PresetManager:
        return self._preset_manager

    @property
    def controller(self) -> ApplicationController:
        return self._controller

    @property
    def logger(self) -> logging.Logger:
        return self._logger

    @property
    def log_event_handler(self) -> EventBusLogHandler:
        return self._event_handler

    def shutdown(self) -> None:
        try:
            self._controller.disconnect()
        finally:
            close_logging(self._logger)

    def __enter__(self) -> "RobotApplication":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.shutdown()
