import argparse
import importlib
from pathlib import Path
import sys
from typing import Any

from src.utils.logger import close_logging, setup_logging


REQUIRED_DIRECTORIES = (
    "app",
    "src",
    "gui",
    "configs",
    "data",
    "docs",
    "tests",
)

CORE_MODULES = (
    "src.utils.exceptions",
    "src.utils.logger",
    "src.hardware.hardware_interface",
)


def get_project_root() -> Path:
    return Path(__file__).resolve().parent.parent


def run_self_check(project_root: Path | None = None) -> dict[str, Any]:
    root = Path(project_root) if project_root is not None else get_project_root()
    missing_dirs = [name for name in REQUIRED_DIRECTORIES if not (root / name).is_dir()]
    if missing_dirs:
        raise FileNotFoundError(f"Missing required directories: {', '.join(missing_dirs)}")

    log_dir = root / "data" / "logs"
    logger, _ = setup_logging(log_dir=log_dir, logger_name="eezybotarm_boot")
    try:
        loaded_modules: list[str] = []
        for module_name in CORE_MODULES:
            importlib.import_module(module_name)
            loaded_modules.append(module_name)

        logger.info("EEZYbotARM Mk2 application foundation check passed (offline safe mode).")
        return {
            "ok": True,
            "project_root": str(root),
            "log_dir": str(log_dir),
            "modules": loaded_modules,
            "hardware_auto_connect": False,
            "auto_home_on_startup": False,
        }
    finally:
        close_logging(logger)


def launch_gui(project_root: Path | None = None) -> int:
    qtwidgets = importlib.import_module("PySide6.QtWidgets")
    app_mod = importlib.import_module("app.application")
    gui_mod = importlib.import_module("gui.main_window")

    qapp_cls = getattr(qtwidgets, "QApplication")
    robot_app_cls = getattr(app_mod, "RobotApplication")
    main_window_cls = getattr(gui_mod, "MainWindow")

    qt_app = qapp_cls.instance()
    if qt_app is None:
        qt_app = qapp_cls(sys.argv)
    qt_app.setApplicationName("EEZYbotARM Mk2 Control")

    robot_app = robot_app_cls(project_root=project_root)
    window = main_window_cls(robot_app)
    window.show()
    try:
        return int(qt_app.exec())
    finally:
        window.cleanup()
        robot_app.shutdown()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="eezybotarm-mk2-control")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Run foundation self-check without connecting to hardware.",
    )
    args = parser.parse_args(argv)

    if args.check:
        result = run_self_check()
        print(f"OK | root={result['project_root']} | modules={len(result['modules'])}")
        return 0

    return launch_gui()


if __name__ == "__main__":
    raise SystemExit(main())
