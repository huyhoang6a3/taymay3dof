import os
from pathlib import Path
from typing import Any

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget

from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import FKResult
from src.kinematics.workspace import WorkspaceSummary
from src.motion.trajectory import Trajectory
from src.visualization.scene_builder import FrameAxesPrimitive, RobotSceneData, SceneBuilder


CAMERA_ANGLES = {
    "isometric": (26.0, -45.0),
    "top": (89.0, -90.0),
    "front": (5.0, 0.0),
    "side": (5.0, -90.0),
}


class RobotVisualizerWidget(QWidget):
    def __init__(
        self,
        parent: QWidget | None = None,
        backend: str = "auto",
        meshes_dir: Path | None = None,
    ) -> None:
        super().__init__(parent)
        self._scene_builder = SceneBuilder(meshes_dir=meshes_dir)
        self._show_axes = True
        self._show_workspace = True
        self._show_trajectory = True
        self._show_meshes = True
        self._camera_view = "isometric"
        self._last_scene: RobotSceneData | None = None
        self._last_workspace_color = "#A3BE8C"
        self._available_meshes: list[str] = []
        self._missing_meshes: list[str] = []

        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._layout.setSpacing(2)

        self._status_label = QLabel("")
        self._status_label.setObjectName("visualizerStatusLabel")
        self._status_label.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        self._layout.addWidget(self._status_label)

        self._plotter: Any = None
        self._figure: Any = None
        self._ax: Any = None
        self._canvas: Any = None
        self._active_backend = self._init_backend(backend)
        self._update_status_text()

    @property
    def active_backend(self) -> str:
        return self._active_backend

    @property
    def scene_builder(self) -> SceneBuilder:
        return self._scene_builder

    @property
    def show_axes(self) -> bool:
        return self._show_axes

    @property
    def show_workspace(self) -> bool:
        return self._show_workspace

    @property
    def show_trajectory(self) -> bool:
        return self._show_trajectory

    @property
    def show_meshes(self) -> bool:
        return self._show_meshes

    def _init_backend(self, requested: str) -> str:
        norm = requested.strip().lower()
        if norm not in ("auto", "matplotlib", "pyvista"):
            norm = "auto"

        is_offscreen = os.environ.get("QT_QPA_PLATFORM", "").strip().lower() == "offscreen"
        if norm == "pyvista" or (norm == "auto" and not is_offscreen):
            if self._try_init_pyvista():
                return "pyvista"
        self._init_matplotlib()
        return "matplotlib"

    def _try_init_pyvista(self) -> bool:
        try:
            from pyvistaqt import QtInteractor

            plotter = QtInteractor(self)
            plotter.set_background("#1B212C", top="#252E3D")
            self._plotter = plotter
            self._layout.addWidget(plotter.interactor, 1)
            return True
        except Exception:
            self._plotter = None
            return False

    def _init_matplotlib(self) -> None:
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
        from matplotlib.figure import Figure

        self._figure = Figure(figsize=(5.5, 4.5), dpi=100, facecolor="#1B212C")
        self._canvas = FigureCanvasQTAgg(self._figure)
        self._ax = self._figure.add_subplot(111, projection="3d")
        self._layout.addWidget(self._canvas, 1)

    def _update_status_text(self) -> None:
        backend_label = "PyVista 3D" if self._active_backend == "pyvista" else "Matplotlib 3D"
        mesh_count = len(self._available_meshes)
        self._status_label.setText(
            f"Mô phỏng 3D ({backend_label}) | Tệp STL tìm thấy: {mesh_count} | Góc nhìn: {self._camera_view}"
        )

    def get_mesh_status(self) -> dict[str, Any]:
        return {
            "meshes_dir": str(self._scene_builder.meshes_dir),
            "available": list(self._available_meshes),
            "missing": list(self._missing_meshes),
            "backend": self._active_backend,
        }

    def set_show_axes(self, visible: bool) -> None:
        self._show_axes = bool(visible)
        self._render_current_scene()

    def set_show_workspace(self, visible: bool) -> None:
        self._show_workspace = bool(visible)
        self._render_current_scene()

    def set_show_trajectory(self, visible: bool) -> None:
        self._show_trajectory = bool(visible)
        self._render_current_scene()

    def set_show_meshes(self, visible: bool) -> None:
        self._show_meshes = bool(visible)
        self._render_current_scene()

    def set_camera_view(self, view_name: str) -> None:
        norm = view_name.strip().lower()
        if norm not in CAMERA_ANGLES:
            norm = "isometric"
        self._camera_view = norm
        self._apply_camera_view()
        self._update_status_text()

    def reset_camera(self) -> None:
        self.set_camera_view("isometric")

    def update_scene(
        self,
        fk_result: FKResult,
        robot_model: RobotModel,
        workspace_summary: WorkspaceSummary | None = None,
        preview_trajectory: Trajectory | None = None,
    ) -> RobotSceneData:
        scene = self._scene_builder.build_scene(
            fk_result=fk_result,
            robot_model=robot_model,
            workspace_summary=workspace_summary,
            preview_trajectory=preview_trajectory,
        )
        self._last_scene = scene
        self._last_workspace_color = robot_model.profile.visualization.colors.get(
            "workspace", "#A3BE8C"
        )
        self._available_meshes = list(scene.available_mesh_files)
        self._missing_meshes = list(scene.missing_mesh_files)
        self._render_current_scene()
        self._update_status_text()
        return scene

    def _render_current_scene(self) -> None:
        if self._last_scene is None:
            return
        if self._active_backend == "pyvista" and self._plotter is not None:
            self._render_pyvista(self._last_scene)
        elif self._ax is not None:
            self._render_matplotlib(self._last_scene)

    def _apply_camera_view(self) -> None:
        if self._active_backend == "pyvista" and self._plotter is not None:
            if self._camera_view == "top":
                self._plotter.view_xy()
            elif self._camera_view == "front":
                self._plotter.view_yz()
            elif self._camera_view == "side":
                self._plotter.view_xz()
            else:
                self._plotter.view_isometric()
            self._plotter.reset_camera()
            self._plotter.render()
            return

        if self._ax is not None and self._canvas is not None:
            elev, azim = CAMERA_ANGLES.get(self._camera_view, (26.0, -45.0))
            self._ax.view_init(elev=elev, azim=azim)
            self._canvas.draw_idle()

    def _render_matplotlib(self, scene: RobotSceneData) -> None:
        ax = self._ax
        ax.clear()
        ax.set_facecolor("#1B212C")
        ax.tick_params(colors="#CBD5E1", labelsize=8)
        ax.set_xlabel("X (mm)", color="#E2E8F0", fontsize=8)
        ax.set_ylabel("Y (mm)", color="#E2E8F0", fontsize=8)
        ax.set_zlabel("Z (mm)", color="#E2E8F0", fontsize=8)

        xmin, xmax, ymin, ymax, zmin, zmax = scene.bounds_mm
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_zlim(zmin, zmax)

        if self._show_workspace and scene.workspace_points:
            xs = [p[0] for p in scene.workspace_points]
            ys = [p[1] for p in scene.workspace_points]
            zs = [p[2] for p in scene.workspace_points]
            ax.scatter(
                xs,
                ys,
                zs,
                s=6,
                c=self._last_workspace_color,
                alpha=0.18,
                depthshade=False,
            )

        if self._show_trajectory and len(scene.trajectory_points) >= 2:
            txs = [p[0] for p in scene.trajectory_points]
            tys = [p[1] for p in scene.trajectory_points]
            tzs = [p[2] for p in scene.trajectory_points]
            ax.plot(txs, tys, tzs, color="#FACC15", linewidth=2.0, linestyle="--")

        for link in scene.links:
            lw = 4.2 if link.role in ("base", "main_arm", "forearm") else 2.2
            ls = "--" if link.role == "parallel_link" else "-"
            ax.plot(
                [link.start_mm[0], link.end_mm[0]],
                [link.start_mm[1], link.end_mm[1]],
                [link.start_mm[2], link.end_mm[2]],
                color=link.color,
                linewidth=lw,
                linestyle=ls,
            )

        for joint in scene.joints:
            ax.scatter(
                [joint.position_mm[0]],
                [joint.position_mm[1]],
                [joint.position_mm[2]],
                s=joint.radius_mm * 8.0,
                c=joint.color,
                edgecolors="#F8FAFC",
                linewidths=0.8,
            )

        tcp = scene.tcp_position_mm
        ax.scatter(
            [tcp[0]],
            [tcp[1]],
            [tcp[2]],
            s=75,
            c="#EF4444",
            marker="D",
            edgecolors="#FFFFFF",
            linewidths=1.0,
        )

        if self._show_axes:
            self._draw_matplotlib_frame(ax, scene.base_frame, lw=2.0)
            self._draw_matplotlib_frame(ax, scene.tcp_frame, lw=1.4)

        elev, azim = CAMERA_ANGLES.get(self._camera_view, (26.0, -45.0))
        ax.view_init(elev=elev, azim=azim)
        self._canvas.draw_idle()

    def _draw_matplotlib_frame(self, ax: Any, frame: FrameAxesPrimitive, lw: float) -> None:
        ox, oy, oz = frame.origin_mm
        ax.plot([ox, frame.x_end_mm[0]], [oy, frame.x_end_mm[1]], [oz, frame.x_end_mm[2]], color="#EF4444", linewidth=lw)
        ax.plot([ox, frame.y_end_mm[0]], [oy, frame.y_end_mm[1]], [oz, frame.y_end_mm[2]], color="#22C55E", linewidth=lw)
        ax.plot([ox, frame.z_end_mm[0]], [oy, frame.z_end_mm[1]], [oz, frame.z_end_mm[2]], color="#3B82F6", linewidth=lw)

    def _render_pyvista(self, scene: RobotSceneData) -> None:
        import numpy as np
        import pyvista as pv

        plotter = self._plotter
        plotter.clear()

        if self._show_workspace and scene.workspace_points:
            cloud = pv.PolyData(np.array(scene.workspace_points, dtype=float))
            plotter.add_mesh(
                cloud,
                color=self._last_workspace_color,
                point_size=4.0,
                opacity=0.25,
                render_points_as_spheres=True,
            )

        if self._show_trajectory and len(scene.trajectory_points) >= 2:
            pts = np.array(scene.trajectory_points, dtype=float)
            polyline = pv.lines_from_points(pts)
            plotter.add_mesh(polyline, color="#FACC15", line_width=3.0)

        for link in scene.links:
            line = pv.Line(link.start_mm, link.end_mm)
            tube = line.tube(radius=link.radius_mm)
            plotter.add_mesh(tube, color=link.color, smooth_shading=True)

        for joint in scene.joints:
            sphere = pv.Sphere(radius=joint.radius_mm, center=joint.position_mm)
            plotter.add_mesh(sphere, color=joint.color, smooth_shading=True)

        tcp_sphere = pv.Sphere(radius=7.5, center=scene.tcp_position_mm)
        plotter.add_mesh(tcp_sphere, color="#EF4444", smooth_shading=True)

        if self._show_meshes and scene.meshes:
            for spec in scene.meshes:
                try:
                    mesh = pv.read(str(spec.file_path))
                    mesh = mesh.rotate_z(spec.yaw_deg, inplace=False)
                    tx = spec.origin_mm[0] + spec.offset_mm[0]
                    ty = spec.origin_mm[1] + spec.offset_mm[1]
                    tz = spec.origin_mm[2] + spec.offset_mm[2]
                    mesh = mesh.translate((tx, ty, tz), inplace=False)
                    plotter.add_mesh(mesh, color=spec.color, opacity=0.72, smooth_shading=True)
                except Exception:
                    continue

        if self._show_axes:
            self._draw_pyvista_frame(plotter, pv, scene.base_frame)
            self._draw_pyvista_frame(plotter, pv, scene.tcp_frame)
            plotter.add_axes()

        plotter.show_grid(color="#475569")
        self._apply_camera_view()

    def _draw_pyvista_frame(self, plotter: Any, pv: Any, frame: FrameAxesPrimitive) -> None:
        ox, oy, oz = frame.origin_mm
        plotter.add_mesh(pv.Line((ox, oy, oz), frame.x_end_mm), color="#EF4444", line_width=3.0)
        plotter.add_mesh(pv.Line((ox, oy, oz), frame.y_end_mm), color="#22C55E", line_width=3.0)
        plotter.add_mesh(pv.Line((ox, oy, oz), frame.z_end_mm), color="#3B82F6", line_width=3.0)

    def close_visualizer(self) -> None:
        if self._plotter is not None:
            try:
                self._plotter.close()
            except Exception:
                pass
            self._plotter = None
