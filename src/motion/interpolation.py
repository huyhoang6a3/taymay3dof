import math
from typing import Mapping, Sequence

from src.configuration.models import CANONICAL_JOINTS
from src.domain.robot_model import RobotModel
from src.motion.trajectory import Trajectory, TrajectoryWaypoint
from src.utils.exceptions import ValidationError


def _order_joint_names(names: Sequence[str] | set[str]) -> tuple[str, ...]:
    canonical_order = [name for name in CANONICAL_JOINTS if name in names]
    extras = sorted(name for name in names if name not in CANONICAL_JOINTS)
    return tuple(canonical_order + extras)


def _validate_positive_finite(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)) or float(value) <= 0.0:
        raise ValidationError(f"Expected positive finite number for '{label}', got {value!r}")
    return float(value)


def _build_time_grid(duration_s: float, update_rate_hz: float) -> list[float]:
    if duration_s <= 0.0:
        return [0.0]
    dt = 1.0 / update_rate_hz
    times = [0.0]
    step_idx = 1
    while True:
        t = step_idx * dt
        if t >= duration_s - 1e-9:
            break
        times.append(float(t))
        step_idx += 1
    times.append(float(duration_s))
    return times


def _trapezoidal_bounds(
    duration_s: float,
    moving_specs: list[tuple[float, float, float]],
) -> tuple[float, float]:
    t_a_high = 0.5 * duration_s
    t_a_low = 0.0
    for dist, v_max, a_max in moving_specs:
        t_a_high = min(t_a_high, duration_s - (dist / v_max))
        disc = duration_s * duration_s - 4.0 * (dist / a_max)
        if disc < -1e-12:
            return (1.0, 0.0)
        disc_clamped = max(0.0, disc)
        req_low = 0.5 * (duration_s - math.sqrt(disc_clamped))
        t_a_low = max(t_a_low, req_low)
    return (t_a_low, t_a_high)


def _solve_trapezoidal_timing(moving_specs: list[tuple[float, float, float]]) -> tuple[float, float]:
    t_min = 0.0
    for dist, v_max, a_max in moving_specs:
        d_crit = (v_max * v_max) / a_max
        if dist >= d_crit:
            t_j = (dist / v_max) + (v_max / a_max)
        else:
            t_j = 2.0 * math.sqrt(dist / a_max)
        t_min = max(t_min, t_j)

    low_a, high_a = _trapezoidal_bounds(t_min, moving_specs)
    if low_a <= high_a + 1e-12:
        t_a = 0.5 * (low_a + max(low_a, high_a))
        t_a = min(0.5 * t_min, max(1e-9, t_a))
        return (t_min, t_a)

    t_hi = max(t_min * 1.5, t_min + 1e-3)
    for _ in range(60):
        l_hi, h_hi = _trapezoidal_bounds(t_hi, moving_specs)
        if l_hi <= h_hi + 1e-12:
            break
        t_hi *= 1.5

    t_lo = t_min
    for _ in range(50):
        mid = 0.5 * (t_lo + t_hi)
        l_mid, h_mid = _trapezoidal_bounds(mid, moving_specs)
        if l_mid <= h_mid + 1e-12:
            t_hi = mid
        else:
            t_lo = mid

    final_l, final_h = _trapezoidal_bounds(t_hi, moving_specs)
    t_a = 0.5 * (final_l + max(final_l, final_h))
    t_a = min(0.5 * t_hi, max(1e-9, t_a))
    return (t_hi, t_a)


def _evaluate_trapezoidal_s(t: float, duration_s: float, accel_time_s: float) -> float:
    if t <= 0.0:
        return 0.0
    if t >= duration_s:
        return 1.0
    cruise_denom = duration_s - accel_time_s
    if cruise_denom <= 0.0:
        return t / duration_s
    v_s = 1.0 / cruise_denom
    a_s = v_s / accel_time_s
    if t <= accel_time_s:
        return 0.5 * a_s * t * t
    if t <= duration_s - accel_time_s:
        return 0.5 * a_s * accel_time_s * accel_time_s + v_s * (t - accel_time_s)
    rem = duration_s - t
    return 1.0 - 0.5 * a_s * rem * rem


class MotionInterpolator:
    def __init__(self, robot_model: RobotModel) -> None:
        self._robot_model = robot_model

    @property
    def robot_model(self) -> RobotModel:
        return self._robot_model

    def interpolate(
        self,
        start_angles_deg: Mapping[str, float],
        target_angles_deg: Mapping[str, float],
        mode: str | None = None,
        speed_scale: float = 1.0,
        update_rate_hz: float | None = None,
        source: str = "JOINT",
        speed_deg_s: float | None = None,
    ) -> Trajectory:
        if not isinstance(start_angles_deg, Mapping) or not isinstance(target_angles_deg, Mapping):
            raise ValidationError("start_angles_deg and target_angles_deg must be mappings")
        if set(start_angles_deg.keys()) != set(target_angles_deg.keys()):
            raise ValidationError("start_angles_deg and target_angles_deg must contain identical joint keys")

        start_valid = self._robot_model.constraints.validate_joints(start_angles_deg, require_all=False)
        target_valid = self._robot_model.constraints.validate_joints(target_angles_deg, require_all=False)
        joint_names = _order_joint_names(start_valid.keys())

        scale = _validate_positive_finite(speed_scale, "speed_scale")
        if scale > 1.0:
            raise ValidationError("speed_scale cannot exceed 1.0")

        max_speed_cap = None
        if speed_deg_s is not None:
            max_speed_cap = _validate_positive_finite(speed_deg_s, "speed_deg_s")

        raw_rate = self._robot_model.profile.motion.update_rate_hz if update_rate_hz is None else update_rate_hz
        rate_hz = _validate_positive_finite(raw_rate, "update_rate_hz")

        raw_mode = self._robot_model.profile.motion.interpolation_mode if mode is None else mode
        if not isinstance(raw_mode, str):
            raise ValidationError("mode must be a string")
        norm_mode = raw_mode.strip().lower()
        if norm_mode not in ("linear", "trapezoidal"):
            raise ValidationError(f"Unsupported interpolation mode '{raw_mode}'")

        deltas = {j: target_valid[j] - start_valid[j] for j in joint_names}
        moving_joints = [j for j in joint_names if abs(deltas[j]) > 1e-9]
        if not moving_joints:
            wp = TrajectoryWaypoint(
                time_s=0.0,
                angles_deg={j: float(start_valid[j]) for j in joint_names},
                source=source,
            )
            return Trajectory(
                waypoints=[wp],
                duration_s=0.0,
                joint_names=joint_names,
                source=source,
            )

        moving_specs: list[tuple[float, float, float]] = []
        for j in moving_joints:
            j_cfg = self._robot_model.get_joint_config(j)
            v_lim = j_cfg.max_speed_deg_s
            if max_speed_cap is not None:
                v_lim = min(v_lim, max_speed_cap)
            v_eff = v_lim * scale
            a_eff = j_cfg.max_accel_deg_s2 * scale
            if v_eff <= 0.0 or a_eff <= 0.0:
                raise ValidationError(f"Joint '{j}' must have positive max_speed_deg_s and max_accel_deg_s2")
            moving_specs.append((abs(deltas[j]), v_eff, a_eff))

        if norm_mode == "linear":
            duration_s = max(dist / v_eff for dist, v_eff, _ in moving_specs)
            accel_time_s = 0.0
        else:
            duration_s, accel_time_s = _solve_trapezoidal_timing(moving_specs)

        times = _build_time_grid(duration_s, rate_hz)
        waypoints: list[TrajectoryWaypoint] = []
        for t in times:
            if norm_mode == "linear":
                s = min(1.0, max(0.0, t / duration_s))
            else:
                s = _evaluate_trapezoidal_s(t, duration_s, accel_time_s)
            angles = {
                j: float(start_valid[j] + s * deltas[j]) if j in moving_joints else float(start_valid[j])
                for j in joint_names
            }
            waypoints.append(TrajectoryWaypoint(time_s=float(t), angles_deg=angles, source=source))

        return Trajectory(
            waypoints=waypoints,
            duration_s=float(duration_s),
            joint_names=joint_names,
            source=source,
        )

    def interpolate_waypoints(
        self,
        waypoint_angles: Sequence[Mapping[str, float]],
        mode: str | None = None,
        speed_scale: float = 1.0,
        update_rate_hz: float | None = None,
        source: str = "JOINT",
        speed_deg_s: float | None = None,
    ) -> Trajectory:
        if len(waypoint_angles) < 2:
            raise ValidationError("interpolate_waypoints requires at least 2 waypoint poses")

        combined_waypoints: list[TrajectoryWaypoint] = []
        time_offset = 0.0
        joint_names: tuple[str, ...] = ()

        for idx in range(1, len(waypoint_angles)):
            segment = self.interpolate(
                start_angles_deg=waypoint_angles[idx - 1],
                target_angles_deg=waypoint_angles[idx],
                mode=mode,
                speed_scale=speed_scale,
                update_rate_hz=update_rate_hz,
                source=source,
                speed_deg_s=speed_deg_s,
            )
            if idx == 1:
                joint_names = segment.joint_names
                combined_waypoints.extend(segment.waypoints)
                time_offset = segment.duration_s
            else:
                if segment.duration_s <= 0.0:
                    continue
                for wp in segment.waypoints[1:]:
                    combined_waypoints.append(
                        TrajectoryWaypoint(
                            time_s=float(time_offset + wp.time_s),
                            angles_deg=dict(wp.angles_deg),
                            source=wp.source,
                        )
                    )
                time_offset += segment.duration_s

        return Trajectory(
            waypoints=combined_waypoints,
            duration_s=float(time_offset),
            joint_names=joint_names,
            source=source,
        )
