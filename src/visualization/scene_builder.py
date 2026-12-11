from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any

from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import FKResult, ForwardKinematics
from src.kinematics.workspace import WorkspaceSummary
from src.motion.trajectory import Trajectory


@dataclass(frozen=True)
class LinkPrimitive:
    start_mm: tuple[float, float, float]
    end_mm: tuple[float, float, float]
    role: str
    color: str
    radius_mm: float = 4.0


@dataclass(frozen=True)
class JointPrimitive:
    name: str
    position_mm: tuple[float, float, float]
    color: str
    radius_mm: float = 6.0


@dataclass(frozen=True)
class FrameAxesPrimitive:
    origin_mm: tuple[float, float, float]
    x_end_mm: tuple[float, float, float]
    y_end_mm: tuple[float, float, float]
    z_end_mm: tuple[float, float, float]
    label: str


@dataclass(frozen=True)
class MeshSpec:
    part_name: str
    file_path: Path
    offset_mm: tuple[float, float, float]
    origin_mm: tuple[float, float, float]
    yaw_deg: float
    color: str


@dataclass(frozen=True)
class RobotSceneData:
    links: list[LinkPrimitive]
    joints: list[JointPrimitive]
    tcp_position_mm: tuple[float, float, float]
    base_frame: FrameAxesPrimitive
    tcp_frame: FrameAxesPrimitive
    workspace_points: list[tuple[float, float, float]] = field(default_factory=list)
    workspace_bounds_mm: tuple[float, float, float, float, float, float] | None = None
    trajectory_points: list[tuple[float, float, float]] = field(default_factory=list)
    meshes: list[MeshSpec] = field(default_factory=list)
    available_mesh_files: list[str] = field(default_factory=list)
    missing_mesh_files: list[str] = field(default_factory=list)
    bounds_mm: tuple[float, float, float, float, float, float] = (-350.0, 350.0, -350.0, 350.0, 0.0, 420.0)


def _default_meshes_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "assets" / "meshes"


class SceneBuilder:
    def __init__(self, meshes_dir: Path | None = None) -> None:
        self._meshes_dir = Path(meshes_dir) if meshes_dir is not None else _default_meshes_dir()

    @property
    def meshes_dir(self) -> Path:
        return self._meshes_dir

    def inspect_mesh_files(self, robot_model: RobotModel) -> tuple[list[str], list[str]]:
        expected = sorted(set(robot_model.profile.visualization.mesh_offsets.keys()) | {"base", "main_arm", "forearm", "gripper"})
        available: list[str] = []
        missing: list[str] = []
        for part in expected:
            candidate = self._meshes_dir / f"{part}.stl"
            if candidate.is_file():
                available.append(candidate.name)
            else:
                missing.append(candidate.name)
        return available, missing

    def build_scene(
        self,
        fk_result: FKResult,
        robot_model: RobotModel,
        workspace_summary: WorkspaceSummary | None = None,
        preview_trajectory: Trajectory | None = None,
        fk_solver: ForwardKinematics | None = None,
        axis_length_mm: float = 45.0,
    ) -> RobotSceneData:
        colors = robot_model.profile.visualization.colors
        c_base = colors.get("base", "#3B4252")
        c_main = colors.get("main_arm", "#4C566A")
        c_forearm = colors.get("forearm", "#5E81AC")
        c_parallel = colors.get("parallel_link", "#88C0D0")
        c_gripper = colors.get("gripper", "#D08770")

        segments = fk_result.link_segments
        role_map = [
            ("base", c_base, 7.0),
            ("main_arm", c_main, 5.5),
            ("parallel_link", c_parallel, 3.5),
            ("parallel_link", c_parallel, 3.5),
            ("parallel_link", c_parallel, 3.5),
            ("forearm", c_forearm, 5.0),
        ]
        links: list[LinkPrimitive] = []
        for idx, (start_pt, end_pt) in enumerate(segments):
            if idx < len(role_map):
                role, color, radius = role_map[idx]
            else:
                role, color, radius = ("gripper", c_gripper, 3.5)
            links.append(
                LinkPrimitive(
                    start_mm=start_pt,
                    end_mm=end_pt,
                    role=role,
                    color=color,
                    radius_mm=radius,
                )
            )

        joints = [
            JointPrimitive("base_pivot", fk_result.base_pivot_mm, c_base, 8.0),
            JointPrimitive("shoulder_pivot", fk_result.shoulder_pivot_mm, c_main, 7.0),
            JointPrimitive("elbow_joint", fk_result.elbow_joint_mm, c_forearm, 6.5),
            JointPrimitive("rear_lever_tip", fk_result.rear_lever_tip_mm, c_parallel, 4.5),
            JointPrimitive("parallel_anchor", fk_result.parallel_anchor_mm, c_parallel, 4.5),
            JointPrimitive("wrist", fk_result.wrist_position_mm, c_gripper, 5.5),
        ]

        base_frame = FrameAxesPrimitive(
            origin_mm=(0.0, 0.0, 0.0),
            x_end_mm=(axis_length_mm, 0.0, 0.0),
            y_end_mm=(0.0, axis_length_mm, 0.0),
            z_end_mm=(0.0, 0.0, axis_length_mm),
            label="O (Base)",
        )

        psi = math.radians(fk_result.joint_angles_deg.get("base", 0.0))
        cos_psi = math.cos(psi)
        sin_psi = math.sin(psi)
        tx, ty, tz = fk_result.tcp_position_mm
        tcp_len = axis_length_mm * 0.7
        tcp_frame = FrameAxesPrimitive(
            origin_mm=fk_result.tcp_position_mm,
            x_end_mm=(tx + tcp_len * cos_psi, ty + tcp_len * sin_psi, tz),
            y_end_mm=(tx - tcp_len * sin_psi, ty + tcp_len * cos_psi, tz),
            z_end_mm=(tx, ty, tz + tcp_len),
            label="TCP",
        )

        ws_points: list[tuple[float, float, float]] = []
        ws_bounds: tuple[float, float, float, float, float, float] | None = None
        if workspace_summary is not None:
            pts = workspace_summary.sample_points
            stride = max(1, len(pts) // 450)
            ws_points = [pt.xyz_mm for pt in pts[::stride]]
            ws_bounds = (
                workspace_summary.x_range_mm[0],
                workspace_summary.x_range_mm[1],
                workspace_summary.y_range_mm[0],
                workspace_summary.y_range_mm[1],
                workspace_summary.z_range_mm[0],
                workspace_summary.z_range_mm[1],
            )

        traj_points: list[tuple[float, float, float]] = []
        if preview_trajectory is not None and not preview_trajectory.is_empty:
            solver = fk_solver if fk_solver is not None else ForwardKinematics(robot_model)
            waypoints = preview_trajectory.waypoints
            stride = max(1, len(waypoints) // 60)
            sampled = waypoints[::stride]
            if sampled[-1] is not waypoints[-1]:
                sampled = list(sampled) + [waypoints[-1]]
            for wp in sampled:
                try:
                    traj_points.append(solver.compute_tcp(wp.angles_deg, validate=False))
                except Exception:
                    continue

        available_files, missing_files = self.inspect_mesh_files(robot_model)
        meshes: list[MeshSpec] = []
        offsets = robot_model.profile.visualization.mesh_offsets
        base_yaw = float(fk_result.joint_angles_deg.get("base", 0.0))
        part_origins = {
            "base": fk_result.base_pivot_mm,
            "main_arm": fk_result.shoulder_pivot_mm,
            "forearm": fk_result.elbow_joint_mm,
            "gripper": fk_result.wrist_position_mm,
        }
        for file_name in available_files:
            part_name = Path(file_name).stem
            raw_off = offsets.get(part_name, [0.0, 0.0, 0.0])
            offset_tuple = (float(raw_off[0]), float(raw_off[1]), float(raw_off[2]))
            meshes.append(
                MeshSpec(
                    part_name=part_name,
                    file_path=self._meshes_dir / file_name,
                    offset_mm=offset_tuple,
                    origin_mm=part_origins.get(part_name, (0.0, 0.0, 0.0)),
                    yaw_deg=base_yaw,
                    color=colors.get(part_name, "#7F8C8D"),
                )
            )

        reach_bound = max(
            260.0,
            robot_model.geometry.max_planar_reach_mm + abs(robot_model.geometry.total_end_effector_offset_mm[0]) + 40.0,
        )
        z_max = max(320.0, robot_model.geometry.base_height_mm + robot_model.geometry.link1_length_mm + robot_model.geometry.link2_length_mm + 40.0)
        z_min = min(-20.0, ws_bounds[4] - 20.0) if ws_bounds is not None else -20.0
        bounds = (-reach_bound, reach_bound, -reach_bound, reach_bound, z_min, z_max)

        return RobotSceneData(
            links=links,
            joints=joints,
            tcp_position_mm=fk_result.tcp_position_mm,
            base_frame=base_frame,
            tcp_frame=tcp_frame,
            workspace_points=ws_points,
            workspace_bounds_mm=ws_bounds,
            trajectory_points=traj_points,
            meshes=meshes,
            available_mesh_files=available_files,
            missing_mesh_files=missing_files,
            bounds_mm=bounds,
        )
