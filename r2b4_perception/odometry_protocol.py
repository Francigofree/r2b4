"""Atomic original-pose provenance for the existing ROS odometry publisher."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math

PERSON_ODOMETRY_TOPIC = "/r2b4/person/odometry"
ODOMETRY_SCHEMA = "R2B4_PERSON_ODOMETRY_V1"
MAX_ODOMETRY_BYTES = 2048
LOCAL_FRAME_ID = "R2B4_ODOM_LOCAL"


@dataclass(frozen=True, slots=True)
class PersonOdometry:
    bridge_generation: int
    source_session_id: int
    source_pid: int
    odom_generation: int
    tick_id: int
    measurement_ns: int
    x_m: float
    y_m: float
    yaw_rad: float
    frame_id: str = LOCAL_FRAME_ID

    def __post_init__(self):
        for name in ("bridge_generation", "source_session_id", "source_pid",
                     "odom_generation", "tick_id", "measurement_ns"):
            value = getattr(self, name)
            bits = 32 if name == "source_pid" else 64
            minimum = 1 if name in {"bridge_generation", "source_session_id", "source_pid"} else 0
            if type(value) is not int or not minimum <= value < 2**bits:
                raise ValueError("invalid person odometry "+name)
        if self.frame_id != LOCAL_FRAME_ID:
            raise ValueError("invalid person odometry frame")
        for name in ("x_m", "y_m", "yaw_rad"):
            value = getattr(self, name)
            try:
                finite = type(value) in (int, float) and math.isfinite(value)
            except OverflowError:
                finite = False
            if not finite:
                raise ValueError("invalid person odometry "+name)

    @property
    def source_identity(self):
        return self.source_session_id, self.source_pid, self.odom_generation

    @property
    def epoch(self):
        return self.bridge_generation, *self.source_identity


def encode_person_odometry(pose: PersonOdometry) -> str:
    if not isinstance(pose, PersonOdometry):
        raise TypeError("person odometry requires a typed original pose")
    value = json.dumps({"schema": ODOMETRY_SCHEMA, **asdict(pose)}, allow_nan=False,
                       separators=(",", ":"))
    if len(value.encode()) > MAX_ODOMETRY_BYTES:
        raise ValueError("person odometry exceeds bound")
    return value


def decode_person_odometry(data: str) -> PersonOdometry:
    if not isinstance(data, str) or not 1 <= len(data.encode()) <= MAX_ODOMETRY_BYTES:
        raise ValueError("person odometry exceeds bound")
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError("duplicate person odometry field")
            result[key] = value
        return result
    try:
        value = json.loads(data, object_pairs_hook=pairs,
            parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite person odometry")))
    except (RecursionError, OverflowError) as exc:
        raise ValueError("invalid person odometry JSON") from exc
    if (not isinstance(value, dict) or set(value) != {"schema", *PersonOdometry.__dataclass_fields__}
            or value.pop("schema") != ODOMETRY_SCHEMA):
        raise ValueError("invalid person odometry fields/schema")
    return PersonOdometry(**value)
