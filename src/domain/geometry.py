from dataclasses import dataclass
import math

from src.configuration.models import GeometryConfig
from src.utils.exceptions import ValidationError


def _assert_finite(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValidationError(f"Expected finite numeric value for {label}")
    return float(value)


@dataclass(frozen=True)
class RobotGeometry:
    base_height_mm: float
    base_radial_offset_mm: float
    link1_length_mm: float
    link2_length_mm: float
    rear_lever_length_mm: float
    parallel_link_length_mm: float
    wrist_horizontal_offset_mm: float
    wrist_vertical_offset_mm: float
    tcp_offset_mm: tuple[float, float, float]

    def __post_init__(self) -> None:
        base_height = _assert_finite(self.base_height_mm, "base_height_mm")
        base_radial = _assert_finite(self.base_radial_offset_mm, "base_radial_offset_mm")
        link1 = _assert_finite(self.link1_length_mm, "link1_length_mm")
        link2 = _assert_finite(self.link2_length_mm, "link2_length_mm")
        rear_lever = _assert_finite(self.rear_lever_length_mm, "rear_lever_length_mm")
        parallel_link = _assert_finite(self.parallel_link_length_mm, "parallel_link_length_mm")
        wrist_h = _assert_finite(self.wrist_horizontal_offset_mm, "wrist_horizontal_offset_mm")
        wrist_v = _assert_finite(self.wrist_vertical_offset_mm, "wrist_vertical_offset_mm")

        if base_height <= 0.0:
            raise ValidationError("base_height_mm must be strictly positive")
        if link1 <= 0.0:
            raise ValidationError("link1_length_mm must be strictly positive")
        if link2 <= 0.0:
            raise ValidationError("link2_length_mm must be strictly positive")
        if rear_lever <= 0.0:
            raise ValidationError("rear_lever_length_mm must be strictly positive")
        if parallel_link <= 0.0:
            raise ValidationError("parallel_link_length_mm must be strictly positive")
        if wrist_h < 0.0:
            raise ValidationError("wrist_horizontal_offset_mm cannot be negative")

        if len(self.tcp_offset_mm) != 3:
            raise ValidationError("tcp_offset_mm must contain exactly 3 elements")
        tcp = (
            _assert_finite(self.tcp_offset_mm[0], "tcp_offset_mm[0]"),
            _assert_finite(self.tcp_offset_mm[1], "tcp_offset_mm[1]"),
            _assert_finite(self.tcp_offset_mm[2], "tcp_offset_mm[2]"),
        )

        object.__setattr__(self, "base_height_mm", base_height)
        object.__setattr__(self, "base_radial_offset_mm", base_radial)
        object.__setattr__(self, "link1_length_mm", link1)
        object.__setattr__(self, "link2_length_mm", link2)
        object.__setattr__(self, "rear_lever_length_mm", rear_lever)
        object.__setattr__(self, "parallel_link_length_mm", parallel_link)
        object.__setattr__(self, "wrist_horizontal_offset_mm", wrist_h)
        object.__setattr__(self, "wrist_vertical_offset_mm", wrist_v)
        object.__setattr__(self, "tcp_offset_mm", tcp)

    @classmethod
    def from_config(cls, config: GeometryConfig) -> "RobotGeometry":
        if len(config.tcp_offset_mm) != 3:
            raise ValidationError("GeometryConfig.tcp_offset_mm must have 3 elements")
        return cls(
            base_height_mm=config.base_height_mm,
            base_radial_offset_mm=config.base_radial_offset_mm,
            link1_length_mm=config.link1_length_mm,
            link2_length_mm=config.link2_length_mm,
            rear_lever_length_mm=config.rear_lever_length_mm,
            parallel_link_length_mm=config.parallel_link_length_mm,
            wrist_horizontal_offset_mm=config.wrist_horizontal_offset_mm,
            wrist_vertical_offset_mm=config.wrist_vertical_offset_mm,
            tcp_offset_mm=(
                float(config.tcp_offset_mm[0]),
                float(config.tcp_offset_mm[1]),
                float(config.tcp_offset_mm[2]),
            ),
        )

    def to_config(self) -> GeometryConfig:
        return GeometryConfig(
            base_height_mm=self.base_height_mm,
            base_radial_offset_mm=self.base_radial_offset_mm,
            link1_length_mm=self.link1_length_mm,
            link2_length_mm=self.link2_length_mm,
            rear_lever_length_mm=self.rear_lever_length_mm,
            parallel_link_length_mm=self.parallel_link_length_mm,
            wrist_horizontal_offset_mm=self.wrist_horizontal_offset_mm,
            wrist_vertical_offset_mm=self.wrist_vertical_offset_mm,
            tcp_offset_mm=list(self.tcp_offset_mm),
        )

    def shoulder_pivot_local(self) -> tuple[float, float, float]:
        return (self.base_radial_offset_mm, 0.0, self.base_height_mm)

    @property
    def total_end_effector_offset_mm(self) -> tuple[float, float, float]:
        return (
            self.wrist_horizontal_offset_mm + self.tcp_offset_mm[0],
            self.tcp_offset_mm[1],
            self.wrist_vertical_offset_mm + self.tcp_offset_mm[2],
        )

    @property
    def max_planar_reach_mm(self) -> float:
        return (
            self.base_radial_offset_mm
            + self.link1_length_mm
            + self.link2_length_mm
            + self.wrist_horizontal_offset_mm
            + self.tcp_offset_mm[0]
        )

    @property
    def min_planar_reach_mm(self) -> float:
        return max(0.0, abs(self.link1_length_mm - self.link2_length_mm))
