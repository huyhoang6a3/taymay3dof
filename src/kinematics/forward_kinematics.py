from dataclasses import dataclass
import math
from typing import Mapping

from src.configuration.models import CANONICAL_JOINTS, KINEMATIC_JOINTS
from src.domain.robot_model import RobotModel
from src.utils.exceptions import ValidationError


@dataclass(frozen=True)
class FKResult:
    tcp_position_mm: tuple[float, float, float]
    wrist_position_mm: tuple[float, float, float]
    base_pivot_mm: tuple[float, float, float]
    shoulder_pivot_mm: tuple[float, float, float]
    elbow_joint_mm: tuple[float, float, float]
    rear_lever_tip_mm: tuple[float, float, float]
    parallel_anchor_mm: tuple[float, float, float]
    joint_angles_deg: dict[str, float]
    link_segments: list[tuple[tuple[float, float, float], tuple[float, float, float]]]


def _to_3d(r: float, z: float, cos_psi: float, sin_psi: float) -> tuple[float, float, float]:
    return (float(r * cos_psi), float(r * sin_psi), float(z))


def _solve_parallel_anchor_rz(
    shoulder_rz: tuple[float, float],
    elbow_rz: tuple[float, float],
    rear_tip_rz: tuple[float, float],
    u_phi: tuple[float, float],
    rear_len: float,
    parallel_len: float,
    link1_len: float,
) -> tuple[float, float]:
    approx_r = elbow_rz[0] - rear_len * u_phi[0]
    approx_z = elbow_rz[1] - rear_len * u_phi[1]
    if abs(parallel_len - link1_len) <= 1e-6:
        return (approx_r, approx_z)

    dx = rear_tip_rz[0] - elbow_rz[0]
    dz = rear_tip_rz[1] - elbow_rz[1]
    dist = math.hypot(dx, dz)
    if dist > 1e-9 and abs(rear_len - parallel_len) <= dist <= (rear_len + parallel_len):
        a = (rear_len * rear_len - parallel_len * parallel_len + dist * dist) / (2.0 * dist)
        h_sq = max(0.0, rear_len * rear_len - a * a)
        h = math.sqrt(h_sq)
        mid_r = elbow_rz[0] + (a / dist) * dx
        mid_z = elbow_rz[1] + (a / dist) * dz
        rx = -dz * (h / dist)
        rz = dx * (h / dist)
        cand1 = (mid_r + rx, mid_z + rz)
        cand2 = (mid_r - rx, mid_z - rz)
        d1 = (cand1[0] - approx_r) ** 2 + (cand1[1] - approx_z) ** 2
        d2 = (cand2[0] - approx_r) ** 2 + (cand2[1] - approx_z) ** 2
        return cand1 if d1 <= d2 else cand2

    se_r = elbow_rz[0] - shoulder_rz[0]
    se_z = elbow_rz[1] - shoulder_rz[1]
    se_len = math.hypot(se_r, se_z)
    if se_len <= 1e-9:
        return (approx_r, approx_z)
    scale = parallel_len / se_len
    return (rear_tip_rz[0] + se_r * scale, rear_tip_rz[1] + se_z * scale)


class ForwardKinematics:
    def __init__(self, robot_model: RobotModel) -> None:
        self._robot_model = robot_model

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    def _normalize_angles(
        self,
        joint_angles_deg: Mapping[str, float],
        validate: bool,
    ) -> dict[str, float]:
        if not isinstance(joint_angles_deg, Mapping) or not joint_angles_deg:
            raise ValidationError("joint_angles_deg must be a non-empty mapping")

        missing = [name for name in KINEMATIC_JOINTS if name not in joint_angles_deg]
        if missing:
            raise ValidationError(f"Missing required kinematic joint(s): {', '.join(missing)}")

        if validate:
            return self._robot_model.constraints.validate_joints(joint_angles_deg, require_all=False)

        normalized: dict[str, float] = {}
        valid_names = set(CANONICAL_JOINTS)
        for name, raw_val in joint_angles_deg.items():
            if name not in valid_names:
                raise ValidationError(f"Unknown joint '{name}'")
            if isinstance(raw_val, bool) or not isinstance(raw_val, (int, float)) or not math.isfinite(float(raw_val)):
                raise ValidationError(f"Expected finite numeric angle for '{name}', got {raw_val!r}")
            normalized[name] = float(raw_val)
        return normalized

    def compute(
        self,
        joint_angles_deg: Mapping[str, float],
        validate: bool = True,
    ) -> FKResult:
        angles = self._normalize_angles(joint_angles_deg, validate=validate)
        geom = self._robot_model.geometry

        psi = math.radians(angles["base"])
        theta2 = math.radians(angles["shoulder"])
        phi = math.radians(angles["elbow"] - 90.0)

        cos_psi = math.cos(psi)
        sin_psi = math.sin(psi)
        cos_theta2 = math.cos(theta2)
        sin_theta2 = math.sin(theta2)
        cos_phi = math.cos(phi)
        sin_phi = math.sin(phi)

        base_pivot = (0.0, 0.0, 0.0)
        r_s = geom.base_radial_offset_mm
        z_s = geom.base_height_mm
        shoulder_pivot = _to_3d(r_s, z_s, cos_psi, sin_psi)

        r_e = r_s + geom.link1_length_mm * cos_theta2
        z_e = z_s + geom.link1_length_mm * sin_theta2
        elbow_joint = _to_3d(r_e, z_e, cos_psi, sin_psi)

        r_r = r_s - geom.rear_lever_length_mm * cos_phi
        z_r = z_s - geom.rear_lever_length_mm * sin_phi
        rear_lever_tip = _to_3d(r_r, z_r, cos_psi, sin_psi)

        r_a, z_a = _solve_parallel_anchor_rz(
            shoulder_rz=(r_s, z_s),
            elbow_rz=(r_e, z_e),
            rear_tip_rz=(r_r, z_r),
            u_phi=(cos_phi, sin_phi),
            rear_len=geom.rear_lever_length_mm,
            parallel_len=geom.parallel_link_length_mm,
            link1_len=geom.link1_length_mm,
        )
        parallel_anchor = _to_3d(r_a, z_a, cos_psi, sin_psi)

        r_forearm_end = r_e + geom.link2_length_mm * cos_phi
        z_forearm_end = z_e + geom.link2_length_mm * sin_phi
        forearm_end = _to_3d(r_forearm_end, z_forearm_end, cos_psi, sin_psi)

        r_wrist = r_forearm_end + geom.wrist_horizontal_offset_mm
        z_wrist = z_forearm_end + geom.wrist_vertical_offset_mm
        wrist_position = _to_3d(r_wrist, z_wrist, cos_psi, sin_psi)

        tcp_x, tcp_y, tcp_z = geom.tcp_offset_mm
        x_tcp = (r_wrist + tcp_x) * cos_psi - tcp_y * sin_psi
        y_tcp = (r_wrist + tcp_x) * sin_psi + tcp_y * cos_psi
        z_tcp = z_wrist + tcp_z
        tcp_position = (float(x_tcp), float(y_tcp), float(z_tcp))

        link_segments: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = [
            (base_pivot, shoulder_pivot),
            (shoulder_pivot, elbow_joint),
            (shoulder_pivot, rear_lever_tip),
            (elbow_joint, parallel_anchor),
            (rear_lever_tip, parallel_anchor),
            (elbow_joint, forearm_end),
        ]
        if geom.wrist_horizontal_offset_mm != 0.0 or geom.wrist_vertical_offset_mm != 0.0:
            link_segments.append((forearm_end, wrist_position))
        if tcp_x != 0.0 or tcp_y != 0.0 or tcp_z != 0.0:
            link_segments.append((wrist_position, tcp_position))

        return FKResult(
            tcp_position_mm=tcp_position,
            wrist_position_mm=wrist_position,
            base_pivot_mm=base_pivot,
            shoulder_pivot_mm=shoulder_pivot,
            elbow_joint_mm=elbow_joint,
            rear_lever_tip_mm=rear_lever_tip,
            parallel_anchor_mm=parallel_anchor,
            joint_angles_deg=dict(angles),
            link_segments=link_segments,
        )

    def compute_tcp(
        self,
        joint_angles_deg: Mapping[str, float],
        validate: bool = True,
    ) -> tuple[float, float, float]:
        return self.compute(joint_angles_deg, validate=validate).tcp_position_mm
