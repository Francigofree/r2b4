"""Bounded native Following command provenance, independent of the motion runtime."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math


@dataclass(frozen=True, slots=True)
class FollowingCommand:
    produced_ns: int
    target_measurement_ns: int | None
    v_mps: float
    omega_rad_s: float
    controlled_stop: bool


def decode_following_command(data: str, *, ros_offset_ns: int) -> FollowingCommand:
    if not isinstance(data, str) or len(data.encode()) > 512:
        raise ValueError("Following command exceeds bound")
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError("duplicate Following command field")
            result[key] = value
        return result
    value = json.loads(data, object_pairs_hook=pairs,
        parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite Following command")))
    if not isinstance(value, dict) or set(value) != {
            "stamp_ns", "target_ns", "frame_id", "v_mps", "omega_rad_s", "controlled_stop"}:
        raise ValueError("invalid Following command fields")
    if value["frame_id"] != "base_link" or type(value["controlled_stop"]) is not bool:
        raise ValueError("invalid Following command frame/stop")
    for key in ("stamp_ns", "target_ns"):
        if type(value[key]) is not int or value[key] < 0:
            raise ValueError("invalid Following command stamp")
    for key in ("v_mps", "omega_rad_s"):
        if type(value[key]) not in (int, float) or not math.isfinite(value[key]):
            raise ValueError("invalid Following command velocity")
    produced = value["stamp_ns"] - ros_offset_ns
    target = value["target_ns"] - ros_offset_ns if value["target_ns"] else None
    if produced <= 0 or target is not None and not 0 < target <= produced:
        raise ValueError("invalid Following command chronology")
    zero = value["v_mps"] == value["omega_rad_s"] == 0.
    if value["controlled_stop"] and not zero:
        raise ValueError("Following stand-off requires exactly zero velocity")
    if (not zero or value["controlled_stop"]) and target is None:
        raise ValueError("Following motion/stand-off requires original target")
    return FollowingCommand(produced, target, value["v_mps"], value["omega_rad_s"], value["controlled_stop"])
