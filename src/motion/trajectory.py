from dataclasses import dataclass
import math

from src.utils.exceptions import ValidationError


@dataclass(frozen=True)
class TrajectoryWaypoint:
    time_s: float
    angles_deg: dict[str, float]
    source: str = "JOINT"


@dataclass(frozen=True)
class Trajectory:
    waypoints: list[TrajectoryWaypoint]
    duration_s: float
    joint_names: tuple[str, ...]
    source: str = "JOINT"

    @property
    def is_empty(self) -> bool:
        return len(self.waypoints) == 0

    @property
    def start_angles(self) -> dict[str, float]:
        if not self.waypoints:
            raise ValidationError("Cannot read start_angles from empty trajectory")
        return dict(self.waypoints[0].angles_deg)

    @property
    def end_angles(self) -> dict[str, float]:
        if not self.waypoints:
            raise ValidationError("Cannot read end_angles from empty trajectory")
        return dict(self.waypoints[-1].angles_deg)

    def sample_at(self, time_s: float) -> dict[str, float]:
        if isinstance(time_s, bool) or not isinstance(time_s, (int, float)) or not math.isfinite(float(time_s)):
            raise ValidationError(f"Expected finite time_s, got {time_s!r}")
        if not self.waypoints:
            raise ValidationError("Cannot sample an empty trajectory")

        t = float(time_s)
        if t <= self.waypoints[0].time_s:
            return dict(self.waypoints[0].angles_deg)
        if t >= self.waypoints[-1].time_s:
            return dict(self.waypoints[-1].angles_deg)

        for idx in range(1, len(self.waypoints)):
            prev_wp = self.waypoints[idx - 1]
            curr_wp = self.waypoints[idx]
            if t <= curr_wp.time_s:
                span = curr_wp.time_s - prev_wp.time_s
                if span <= 0.0:
                    return dict(curr_wp.angles_deg)
                alpha = (t - prev_wp.time_s) / span
                return {
                    joint: prev_wp.angles_deg[joint] + alpha * (curr_wp.angles_deg[joint] - prev_wp.angles_deg[joint])
                    for joint in self.joint_names
                }
        return dict(self.waypoints[-1].angles_deg)
