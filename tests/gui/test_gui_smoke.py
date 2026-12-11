import ast
import os
from pathlib import Path
import shutil

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
import pytest

from app.application import RobotApplication
from app.main import get_project_root, main as app_main, run_self_check
from gui.main_window import MainWindow
from gui.widgets.coordinate_frame_dialog import CoordinateFrameDialog
from src.configuration.config_manager import DEFAULT_PROFILE_NAME
from src.hardware.mock_hardware import MockHardware
from src.visualization.scene_builder import SceneBuilder


def _create_workspace(project_root: Path, tmp_path: Path) -> Path:
    workspace = tmp_path / "gui_ws"
    (workspace / "configs" / "profiles").mkdir(parents=True, exist_ok=True)
    (workspace / "data" / "presets").mkdir(parents=True, exist_ok=True)
    (workspace / "data" / "logs").mkdir(parents=True, exist_ok=True)

    shutil.copyfile(
        project_root / "configs" / "app_config.json",
        workspace / "configs" / "app_config.json",
    )
    shutil.copyfile(
        project_root / "configs" / "config_schema.json",
        workspace / "configs" / "config_schema.json",
    )
    shutil.copyfile(
        project_root / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
        workspace / "configs" / "profiles" / f"{DEFAULT_PROFILE_NAME}.json",
    )
    return workspace


def _ensure_qt_app() -> QApplication:
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def test_gui_smoke_end_to_end_offscreen(project_root: Path, tmp_path: Path) -> None:
    qt_app = _ensure_qt_app()
    workspace = _create_workspace(project_root, tmp_path)
    mock_hw = MockHardware()

    robot_app = RobotApplication(project_root=workspace, hardware=mock_hw)
    window = MainWindow(robot_app, visualizer_backend="matplotlib")
    try:
        ctrl = robot_app.controller

        assert ctrl.hardware.is_connected() is False
        assert ctrl.hardware.is_armed() is False
        assert ctrl.robot_state.is_estopped is False
        assert mock_hw.command_history == []
        assert window.visualizer.active_backend == "matplotlib"

        expected_tabs = [
            "Tổng quan",
            "Điều khiển khớp",
            "Điều khiển tọa độ",
            "Hiệu chuẩn",
            "Cấu hình robot",
            "Mô phỏng 3D",
            "Nhật ký",
        ]
        assert window.tabs.count() == len(expected_tabs)
        for idx, title in enumerate(expected_tabs):
            window.tabs.setCurrentIndex(idx)
            assert window.tabs.tabText(idx) == title
            qt_app.processEvents()

        window.tabs.setCurrentIndex(1)
        base_slider = window.joint_panel._sliders["base"]
        base_slider._spin.setValue(25.0)
        base_slider._apply_btn.click()
        qt_app.processEvents()
        assert ctrl.robot_state.estimated_joints["base"] == pytest.approx(25.0)

        prev_xyz = ctrl.robot_state.estimated_cartesian
        window._on_gripper_open()
        assert ctrl.robot_state.estimated_joints["gripper"] == pytest.approx(
            ctrl.robot_model.profile.gripper.open_angle_deg
        )
        assert ctrl.robot_state.estimated_cartesian == prev_xyz

        window._toggle_connect()
        assert ctrl.hardware.is_connected() is True
        assert ctrl.hardware.is_armed() is False
        window._toggle_arm()
        assert ctrl.hardware.is_armed() is True

        window.tabs.setCurrentIndex(2)
        target_xyz = ctrl.fk.compute_tcp({"base": -15.0, "shoulder": 85.0, "elbow": 95.0})
        window._on_cartesian_preview(target_xyz[0], target_xyz[1], target_xyz[2], 1.0)
        assert window._preview_trajectory is not None
        assert "Hợp lệ" in window.cartesian_panel._status_label.text()

        window._on_cartesian_move(target_xyz[0], target_xyz[1], target_xyz[2], 1.0)
        est_xyz = ctrl.robot_state.estimated_cartesian
        assert est_xyz is not None
        assert est_xyz[0] == pytest.approx(target_xyz[0], abs=0.5)
        assert est_xyz[1] == pytest.approx(target_xyz[1], abs=0.5)
        assert est_xyz[2] == pytest.approx(target_xyz[2], abs=0.5)

        window.tabs.setCurrentIndex(4)
        candidate = window.config_panel.build_candidate_profile()
        window._on_validate_profile(candidate)
        assert "hợp lệ" in window.config_panel._validation_label.text().lower()

        window.config_panel.set_moving_state(True)
        window.config_panel._on_apply()
        assert "Từ chối áp dụng cấu hình" in window.config_panel._validation_label.text()
        window.config_panel.set_moving_state(False)

        dialog = CoordinateFrameDialog(ctrl.robot_model, window)
        assert "EEZYbotARM Mk2" in dialog.windowTitle()
        dialog.close()

        window.tabs.setCurrentIndex(5)
        window.visualizer.set_camera_view("top")
        window.visualizer.set_show_axes(False)
        window.visualizer.set_show_workspace(True)
        window.visualizer.reset_camera()
        mesh_status = window.visualizer.get_mesh_status()
        assert mesh_status["backend"] == "matplotlib"

        window._estop_btn.click()
        qt_app.processEvents()
        assert ctrl.robot_state.is_estopped is True
        assert ctrl.robot_state.is_armed is False
        assert "E-STOP" in window.safety_banner._estop_badge.text()

        window._reset_estop_btn.click()
        qt_app.processEvents()
        assert ctrl.robot_state.is_estopped is False
        assert ctrl.robot_state.is_armed is False

        window.tabs.setCurrentIndex(6)
        robot_app.logger.info("Thông điệp kiểm thử GUI tiếng Việt")
        qt_app.processEvents()
        assert "Thông điệp kiểm thử GUI tiếng Việt" in window.logs_panel._text.toPlainText()

        window.close()
        qt_app.processEvents()
    finally:
        window.cleanup()
        robot_app.shutdown()


def test_scene_builder_parallel_linkage_and_trajectory(project_root: Path, tmp_path: Path) -> None:
    workspace = _create_workspace(project_root, tmp_path)
    with RobotApplication(project_root=workspace) as robot_app:
        ctrl = robot_app.controller
        fk_res = ctrl.fk.compute({"base": 0.0, "shoulder": 90.0, "elbow": 90.0})
        ws = ctrl.workspace.sample_workspace(step_deg=30.0)
        preview = ctrl.cartesian_controller.preview_move((180.0, 40.0, 140.0))

        builder = SceneBuilder(meshes_dir=project_root / "assets" / "meshes")
        scene = builder.build_scene(
            fk_result=fk_res,
            robot_model=ctrl.robot_model,
            workspace_summary=ws,
            preview_trajectory=preview.trajectory,
        )
        roles = [link.role for link in scene.links]
        assert "base" in roles
        assert "main_arm" in roles
        assert "forearm" in roles
        assert roles.count("parallel_link") >= 3
        assert len(scene.joints) == 6
        assert len(scene.workspace_points) > 0
        assert len(scene.trajectory_points) >= 2


def test_presentation_dependency_boundaries_and_entry_check(project_root: Path) -> None:
    forbidden_roots = {"serial", "pyserial"}
    for folder in (project_root / "gui", project_root / "src" / "visualization"):
        for file_path in sorted(folder.rglob("*.py")):
            tree = ast.parse(file_path.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        top_pkg = alias.name.split(".")[0]
                        assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"
                elif isinstance(node, ast.ImportFrom) and node.module:
                    top_pkg = node.module.split(".")[0]
                    assert top_pkg not in forbidden_roots, f"{file_path} imports {top_pkg}"

    assert get_project_root() == project_root
    check_res = run_self_check(project_root)
    assert check_res["ok"] is True
    assert app_main(["--check"]) == 0
