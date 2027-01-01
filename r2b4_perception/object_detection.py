"""Immutable general detector values; no camera, ROS or motion dependencies."""
from __future__ import annotations
from dataclasses import dataclass
import math

def _positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _nonnegative_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


def _unit(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or not 0.0 <= float(value) <= 1.0
    ):
        raise ValueError(f"{name} must be finite and in [0, 1]")
    return float(value)


@dataclass(frozen=True, slots=True)
class ImageBox:
    """Normalized image-space bounding box."""

    ymin: float
    xmin: float
    ymax: float
    xmax: float

    def __post_init__(self) -> None:
        ymin = _unit(self.ymin, "ymin")
        xmin = _unit(self.xmin, "xmin")
        ymax = _unit(self.ymax, "ymax")
        xmax = _unit(self.xmax, "xmax")
        if ymax <= ymin or xmax <= xmin:
            raise ValueError("person bounding box must have positive area")

    @property
    def center_x(self) -> float:
        return (self.xmin + self.xmax) * 0.5

    @property
    def center_y(self) -> float:
        return (self.ymin + self.ymax) * 0.5

    @property
    def area(self) -> float:
        return (self.xmax - self.xmin) * (self.ymax - self.ymin)


@dataclass(frozen=True, slots=True)
class ObjectDetection:
    confidence: float
    box: ImageBox
    class_id: int = 0
    label: str = "person"
    clothing_color: str | None = None

    def __post_init__(self) -> None:
        _unit(self.confidence, "confidence")
        if not isinstance(self.box, ImageBox):
            raise TypeError("box must be ImageBox")
        _nonnegative_int(self.class_id, "object class_id")
        if not isinstance(self.label, str) or not 0 < len(self.label) <= 64:
            raise ValueError("invalid object label")


