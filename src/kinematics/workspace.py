from dataclasses import dataclass
import math

from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import ForwardKinematics
from src.utils.exceptions import ValidationError


@dataclass(frozen=True)
class WorkspacePoint:
    x_mm: float
    y_mm: float
    z_mm: float
    joint_angles_deg: dict[str, float]

    @property
    def xyz_mm(self) -> tuple[float, float, float]:
        return (self.x_mm, self.y_mm, self.z_mm)


@dataclass(frozen=True)
class WorkspaceSummary:
    x_range_mm: tuple[float, float]
    y_range_mm: tuple[float, float]
    z_range_mm: tuple[float, float]
    max_radius_mm: float
    min_radius_mm: float
    sample_points: list[WorkspacePoint]
    step_deg: float


def _frange_inclusive(min_val: float, max_val: float, step: float) -> list[float]:
    values: list[float] = []
    cur = min_val
    while cur < max_val - 1e-9:
        values.append(float(cur))
        cur += step
    if not values or abs(values[-1] - max_val) > 1e-6:
        values.append(float(max_val))
    return values


class WorkspaceAnalyzer:
    def __init__(
        self,
        robot_model: RobotModel,
        fk: ForwardKinematics | None = None,
    ) -> None:
        self._robot_model = robot_model
        self._fk = fk if fk is not None else ForwardKinematics(robot_model)

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    @property
    def fk(self) -> ForwardKinematics:
        return self._fk

    def sample_workspace(self, step_deg: float = 15.0) -> WorkspaceSummary:
        if isinstance(step_deg, bool) or not isinstance(step_deg, (int, float)) or not math.isfinite(float(step_deg)) or float(step_deg) <= 0.0:
            raise ValidationError("step_deg must be a positive finite number")
        step = float(step_deg)

        constraints = self._robot_model.constraints
        base_lim = constraints.get_limit("base")
        shoulder_lim = constraints.get_limit("shoulder")
        elbow_lim = constraints.get_limit("elbow")
        if not (base_lim.enabled and shoulder_lim.enabled and elbow_lim.enabled):
            raise ValidationError("All kinematic joints (base, shoulder, elbow) must be enabled to sample workspace")

        base_vals = _frange_inclusive(base_lim.min_angle_deg, base_lim.max_angle_deg, step)
        shoulder_vals = _frange_inclusive(shoulder_lim.min_angle_deg, shoulder_lim.max_angle_deg, step)
        elbow_vals = _frange_inclusive(elbow_lim.min_angle_deg, elbow_lim.max_angle_deg, step)

        rel_min = constraints.elbow_minus_shoulder_min_deg
        rel_max = constraints.elbow_minus_shoulder_max_deg

        valid_planar_pairs: list[tuple[float, float]] = []
        for s_deg in shoulder_vals:
            for e_deg in elbow_vals:
                diff = e_deg - s_deg
                if rel_min - 1e-9 <= diff <= rel_max + 1e-9:
                    valid_planar_pairs.append((s_deg, e_deg))

        points: list[WorkspacePoint] = []
        min_x = float("inf")
        max_x = float("-inf")
        min_y = float("inf")
        max_y = float("-inf")
        min_z = float("inf")
        max_z = float("-inf")
        min_r = float("inf")
        max_r = float("-inf")

        for b_deg in base_vals:
            for s_deg, e_deg in valid_planar_pairs:
                angles = {"base": b_deg, "shoulder": s_deg, "elbow": e_deg}
                x, y, z = self._fk.compute_tcp(angles, validate=False)
                r = math.hypot(x, y)
                points.append(WorkspacePoint(x_mm=x, y_mm=y, z_mm=z, joint_angles_deg=angles))
                min_x = min(min_x, x)
                max_x = max(max_x, x)
                min_y = min(min_y, y)
                max_y = max(max_y, y)
                min_z = min(min_z, z)
                max_z = max(max_z, z)
                min_r = min(min_r, r)
                max_r = max(max_r, r)

        if not points:
            raise ValidationError("No valid kinematic joint combinations exist within current constraints")

        return WorkspaceSummary(
            x_range_mm=(float(min_x), float(max_x)),
            y_range_mm=(float(min_y), float(max_y)),
            z_range_mm=(float(min_z), float(max_z)),
            max_radius_mm=float(max_r),
            min_radius_mm=float(min_r),
            sample_points=points,
            step_deg=step,
        )

    def is_roughly_reachable(
        self,
        xyz_mm: tuple[float, float, float],
        tolerance_mm: float = 1e-3,
    ) -> bool:
        if not isinstance(xyz_mm, (tuple, list)) or len(xyz_mm) != 3:
            raise ValidationError("xyz_mm must be a 3-element (x, y, z) coordinate")
        coords: list[float] = []
        for axis, val in zip(("x", "y", "z"), xyz_mm):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                raise ValidationError(f"Expected finite coordinate for '{axis}', got {val!r}")
            coords.append(float(val))
        x, y, z = coords

        constraints = self._robot_model.constraints
        base_lim = constraints.get_limit("base")
        shoulder_lim = constraints.get_limit("shoulder")
        elbow_lim = constraints.get_limit("elbow")
        if not (base_lim.enabled and shoulder_lim.enabled and elbow_lim.enabled):
            return False

        geom = self._robot_model.geometry
        tcp_y = geom.tcp_offset_mm[1]
        rho = math.hypot(x, y)
        if rho < tolerance_mm:
            return False
        if rho + tolerance_mm < abs(tcp_y):
            return False

        r_eff_mag = math.sqrt(max(0.0, rho * rho - tcp_y * tcp_y))
        azimuth = math.atan2(y, x)
        l1 = geom.link1_length_mm
        l2 = geom.link2_length_mm
        min_reach = abs(l1 - l2) - tolerance_mm
        max_reach = l1 + l2 + tolerance_mm
        end_offset_r = geom.wrist_horizontal_offset_mm + geom.tcp_offset_mm[0]
        end_offset_z = geom.wrist_vertical_offset_mm + geom.tcp_offset_mm[2]

        for r_eff in (r_eff_mag, -r_eff_mag):
            psi_deg = math.degrees(azimuth - math.atan2(tcp_y, r_eff))
            base_ok = False
            base_mid = 0.5 * (base_lim.min_angle_deg + base_lim.max_angle_deg)
            base_k = round((base_mid - psi_deg) / 360.0)
            for k in (base_k - 1, base_k, base_k + 1):
                shifted = psi_deg + 360.0 * k
                if base_lim.min_angle_deg - 1e-6 <= shifted <= base_lim.max_angle_deg + 1e-6:
                    base_ok = True
                    break
            if not base_ok:
                continue

            dx = r_eff - geom.base_radial_offset_mm - end_offset_r
            dz = z - geom.base_height_mm - end_offset_z
            dist = math.hypot(dx, dz)
            if min_reach <= dist <= max_reach:
                return True

        return False
