from dataclasses import dataclass
import math
from typing import Mapping

import numpy as np
from scipy.optimize import least_squares

from src.configuration.models import KINEMATIC_JOINTS
from src.domain.robot_model import RobotModel
from src.kinematics.forward_kinematics import FKResult, ForwardKinematics
from src.utils.exceptions import (
    JointLimitError,
    SingularityError,
    UnreachableTargetError,
    ValidationError,
)


@dataclass(frozen=True)
class IKSolution:
    joint_angles_deg: dict[str, float]
    fk_result: FKResult
    position_error_mm: float
    candidates_count: int
    selected_reason: str


def _validate_target_xyz(target_xyz_mm: tuple[float, float, float] | list[float]) -> tuple[float, float, float]:
    if not isinstance(target_xyz_mm, (tuple, list)) or len(target_xyz_mm) != 3:
        raise ValidationError("target_xyz_mm must be a 3-element (x, y, z) coordinate")
    coords: list[float] = []
    for axis, raw in zip(("x", "y", "z"), target_xyz_mm):
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
            raise ValidationError(f"Expected finite numeric coordinate for '{axis}', got {raw!r}")
        coords.append(float(raw))
    return (coords[0], coords[1], coords[2])


def _wrap_angle_into_limits(angle_deg: float, min_deg: float, max_deg: float) -> float:
    best = angle_deg
    best_dist = float("inf")
    base_k = round(((0.5 * (min_deg + max_deg)) - angle_deg) / 360.0)
    for k in (base_k - 1, base_k, base_k + 1):
        shifted = angle_deg + 360.0 * k
        if min_deg - 1e-9 <= shifted <= max_deg + 1e-9:
            return min(max_deg, max(min_deg, shifted))
        dist = min(abs(shifted - min_deg), abs(shifted - max_deg))
        if dist < best_dist:
            best_dist = dist
            best = shifted
    return best


def _euclidean_distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


class InverseKinematics:
    def __init__(
        self,
        robot_model: RobotModel,
        fk: ForwardKinematics | None = None,
        singularity_radius_mm: float = 1e-3,
    ) -> None:
        if singularity_radius_mm <= 0.0 or not math.isfinite(singularity_radius_mm):
            raise ValidationError("singularity_radius_mm must be positive and finite")
        self._robot_model = robot_model
        self._fk = fk if fk is not None else ForwardKinematics(robot_model)
        self._singularity_radius_mm = float(singularity_radius_mm)

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    @property
    def fk(self) -> ForwardKinematics:
        return self._fk

    def _reference_angles(self, current_angles_deg: Mapping[str, float] | None) -> tuple[dict[str, float], str]:
        home = self._robot_model.home_angles
        if current_angles_deg is None:
            return ({j: float(home[j]) for j in KINEMATIC_JOINTS}, "nearest_to_home")
        if not isinstance(current_angles_deg, Mapping):
            raise ValidationError("current_angles_deg must be a mapping")
        ref: dict[str, float] = {}
        for j in KINEMATIC_JOINTS:
            val = current_angles_deg.get(j, home[j])
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                raise ValidationError(f"Expected finite numeric angle for '{j}' in current_angles_deg")
            ref[j] = float(val)
        return (ref, "nearest_to_current")

    def _base_candidates(self, x: float, y: float, tcp_y: float) -> list[tuple[float, float]]:
        rho = math.hypot(x, y)
        if rho < self._singularity_radius_mm:
            if abs(tcp_y) < self._singularity_radius_mm:
                raise SingularityError(
                    "Target lies on base rotation axis singularity (radial distance near 0 mm)"
                )
            raise UnreachableTargetError(
                f"Target radial distance {rho:.3f} mm is smaller than lateral TCP offset |{tcp_y:.3f}| mm"
            )

        if rho + 1e-9 < abs(tcp_y):
            raise UnreachableTargetError(
                f"Target radial distance {rho:.3f} mm cannot be reached with lateral TCP offset {tcp_y:.3f} mm"
            )

        r_eff_mag = math.sqrt(max(0.0, rho * rho - tcp_y * tcp_y))
        target_azimuth = math.atan2(y, x)
        candidates: list[tuple[float, float]] = []
        for r_eff in (r_eff_mag, -r_eff_mag):
            psi = target_azimuth - math.atan2(tcp_y, r_eff)
            candidates.append((math.degrees(psi), r_eff))
            if r_eff_mag < 1e-9:
                break
        return candidates

    def _refine_candidate(
        self,
        initial_angles: dict[str, float],
        target_xyz: tuple[float, float, float],
    ) -> dict[str, float]:
        constraints = self._robot_model.constraints
        lower = np.array([constraints.get_limit(j).min_angle_deg for j in KINEMATIC_JOINTS], dtype=float)
        upper = np.array([constraints.get_limit(j).max_angle_deg for j in KINEMATIC_JOINTS], dtype=float)
        x0 = np.clip(np.array([initial_angles[j] for j in KINEMATIC_JOINTS], dtype=float), lower, upper)
        target_arr = np.array(target_xyz, dtype=float)

        def residuals(vec: np.ndarray) -> np.ndarray:
            cand = {
                "base": float(vec[0]),
                "shoulder": float(vec[1]),
                "elbow": float(vec[2]),
            }
            pos = self._fk.compute_tcp(cand, validate=False)
            return np.array(pos, dtype=float) - target_arr

        res = least_squares(residuals, x0, bounds=(lower, upper), xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=100)
        return {
            "base": float(res.x[0]),
            "shoulder": float(res.x[1]),
            "elbow": float(res.x[2]),
        }

    def solve(
        self,
        target_xyz_mm: tuple[float, float, float],
        current_angles_deg: Mapping[str, float] | None = None,
        tolerance_mm: float = 0.5,
    ) -> IKSolution:
        if isinstance(tolerance_mm, bool) or not isinstance(tolerance_mm, (int, float)) or not math.isfinite(float(tolerance_mm)) or float(tolerance_mm) <= 0.0:
            raise ValidationError("tolerance_mm must be a positive finite number")
        tol = float(tolerance_mm)

        x, y, z = _validate_target_xyz(target_xyz_mm)
        ref_angles, reason_prefix = self._reference_angles(current_angles_deg)

        geom = self._robot_model.geometry
        constraints = self._robot_model.constraints
        l1 = geom.link1_length_mm
        l2 = geom.link2_length_mm
        min_link_reach = abs(l1 - l2)
        max_link_reach = l1 + l2
        end_offset_r = geom.wrist_horizontal_offset_mm + geom.tcp_offset_mm[0]
        end_offset_z = geom.wrist_vertical_offset_mm + geom.tcp_offset_mm[2]

        base_candidates = self._base_candidates(x, y, geom.tcp_offset_mm[1])

        base_limit = constraints.get_limit("base")
        shoulder_limit = constraints.get_limit("shoulder")
        elbow_limit = constraints.get_limit("elbow")

        geometrically_reachable = 0
        singularity_hit = False
        limit_errors: list[str] = []
        valid_solutions: list[tuple[float, float, str, dict[str, float], FKResult]] = []

        for base_idx, (raw_base_deg, r_eff) in enumerate(base_candidates):
            base_deg = _wrap_angle_into_limits(raw_base_deg, base_limit.min_angle_deg, base_limit.max_angle_deg)
            dx = r_eff - geom.base_radial_offset_mm - end_offset_r
            dz = z - geom.base_height_mm - end_offset_z
            dist = math.hypot(dx, dz)

            if dist > max_link_reach + 1e-6 or dist < min_link_reach - 1e-6:
                continue

            if dist < self._singularity_radius_mm:
                singularity_hit = True
                continue

            geometrically_reachable += 1
            cos_beta = (l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)
            cos_beta = max(-1.0, min(1.0, cos_beta))
            beta = math.acos(cos_beta)
            alpha = math.atan2(dz, dx)

            for branch_name, theta2 in (("elbow_up", alpha + beta), ("elbow_down", alpha - beta)):
                ex = dx - l1 * math.cos(theta2)
                ez = dz - l1 * math.sin(theta2)
                phi = math.atan2(ez, ex)

                shoulder_deg = _wrap_angle_into_limits(
                    math.degrees(theta2), shoulder_limit.min_angle_deg, shoulder_limit.max_angle_deg
                )
                elbow_deg = _wrap_angle_into_limits(
                    math.degrees(phi) + 90.0, elbow_limit.min_angle_deg, elbow_limit.max_angle_deg
                )
                cand_angles = {
                    "base": float(base_deg),
                    "shoulder": float(shoulder_deg),
                    "elbow": float(elbow_deg),
                }

                try:
                    validated = constraints.validate_joints(cand_angles, require_all=False)
                except JointLimitError as exc:
                    limit_errors.append(str(exc))
                    continue

                fk_res = self._fk.compute(validated, validate=True)
                err = _euclidean_distance(fk_res.tcp_position_mm, (x, y, z))
                if err > min(1e-4, tol * 0.2):
                    refined = self._refine_candidate(validated, (x, y, z))
                    try:
                        refined_valid = constraints.validate_joints(refined, require_all=False)
                    except JointLimitError:
                        refined_valid = None
                    if refined_valid is not None:
                        refined_fk = self._fk.compute(refined_valid, validate=True)
                        refined_err = _euclidean_distance(refined_fk.tcp_position_mm, (x, y, z))
                        if refined_err < err:
                            validated = refined_valid
                            fk_res = refined_fk
                            err = refined_err

                if err > tol:
                    continue

                joint_dist = sum((validated[j] - ref_angles[j]) ** 2 for j in KINEMATIC_JOINTS)
                branch_label = branch_name if base_idx == 0 else f"flipped_{branch_name}"
                valid_solutions.append((joint_dist, err, branch_label, validated, fk_res))

        if not valid_solutions:
            if singularity_hit and geometrically_reachable == 0:
                raise SingularityError(
                    "Target coincides with shoulder-elbow zero-distance singularity"
                )
            if geometrically_reachable == 0:
                raise UnreachableTargetError(
                    f"Target ({x:.2f}, {y:.2f}, {z:.2f}) mm is outside kinematic reach "
                    f"[{min_link_reach:.2f}, {max_link_reach:.2f}] mm from shoulder"
                )
            if limit_errors:
                raise JointLimitError(
                    f"Target ({x:.2f}, {y:.2f}, {z:.2f}) mm violates joint/linkage limits: {limit_errors[0]}"
                )
            raise UnreachableTargetError(
                f"Target ({x:.2f}, {y:.2f}, {z:.2f}) mm could not be solved within {tol:.3f} mm"
            )

        valid_solutions.sort(key=lambda item: (item[0], item[1]))
        _, best_err, best_branch, best_angles, best_fk = valid_solutions[0]
        count = len(valid_solutions)
        selected_reason = (
            f"single_valid_candidate:{best_branch}"
            if count == 1
            else f"{reason_prefix}:{best_branch}"
        )

        return IKSolution(
            joint_angles_deg=best_angles,
            fk_result=best_fk,
            position_error_mm=float(best_err),
            candidates_count=count,
            selected_reason=selected_reason,
        )
