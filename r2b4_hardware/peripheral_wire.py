"""The concrete bounded native-peripheral socket messages.

No dynamic class loading or pickle is accepted at this process boundary.
Only the existing closed sensor samples and final approved actuation cross it.
"""
from __future__ import annotations

from dataclasses import asdict, is_dataclass
from enum import Enum
import json

from r2b4_hardware.live_inputs import LiveDeviceSnapshot
from r2b4_motion.contracts import (DataField, DeviceHealth, DeviceHealthState, DeviceSample,
                         FinalActuation, LocalizationRequirement, MotionValidity,
                         SafetyDecision, TickContext, WheelServoTarget)
from r2b4_motion.contracts.lidar import LidarCoveragePolicy, LidarSafetyEvidence, LidarSectorEvidence
from r2b4_motion.contracts.mcu import McuActuatorPermit, McuWheelMeasurement

MAX_PACKET_BYTES = 131_072
SCHEMA = "R2B4_NATIVE_PERIPHERALS_V1"


def encode_packet(value):
    payload = json.dumps(value, allow_nan=False, separators=(",", ":")).encode()
    if not 0 < len(payload) <= MAX_PACKET_BYTES:
        raise ValueError("peripheral packet exceeds bound")
    return payload


def decode_packet(payload):
    if not 0 < len(payload) <= MAX_PACKET_BYTES:
        raise ValueError("peripheral packet exceeds bound")
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError("duplicate peripheral field")
            result[key] = value
        return result
    result = json.loads(payload, object_pairs_hook=pairs,
        parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite peripheral value")))
    if not isinstance(result, dict):
        raise ValueError("peripheral packet must be an object")
    return result


def snapshot_to_wire(snapshot):
    if not isinstance(snapshot, LiveDeviceSnapshot):
        raise TypeError("peripheral snapshot must be typed")
    # These are closed immutable contracts. asdict on Python 3.11 deep-copies
    # every scalar (including all sector/DataField leaves) at producer rate.
    # Copy only the containers; the resulting JSON and original source times
    # are identical, with no cache that could retain changed/stale evidence.
    return _snapshot_fields(snapshot)


def _snapshot_fields(value):
    if value is None or type(value) in (str, int, float, bool):
        return value
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, tuple):
        return [_snapshot_fields(item) for item in value]
    if is_dataclass(value):
        return {name: _snapshot_fields(getattr(value, name)) for name in value.__dataclass_fields__}
    raise TypeError("unexpected native measurement wire field")


def snapshot_from_wire(value):
    if not isinstance(value, dict) or set(value) != {"context", "health", "samples"}:
        raise ValueError("invalid peripheral snapshot fields")
    if not isinstance(value["samples"], list) or len(value["samples"]) > 32:
        raise ValueError("peripheral sample bound exceeded")
    health = dict(value["health"])
    health["state"] = DeviceHealthState(health["state"])
    samples = []
    for raw in value["samples"]:
        data = dict(raw)
        if not isinstance(data["values"], list) or len(data["values"]) > 4096:
            raise ValueError("peripheral scalar bound exceeded")
        data["values"] = tuple(DataField(**field) for field in data["values"])
        if data.get("mcu_wheel") is not None:
            mcu = dict(data["mcu_wheel"])
            for name in ("left_window_host_ns", "right_window_host_ns"):
                if mcu.get(name) is not None:
                    mcu[name] = tuple(mcu[name])
            data["mcu_wheel"] = McuWheelMeasurement(**mcu)
        if data.get("lidar_safety") is not None:
            safety = dict(data["lidar_safety"])
            safety["policy"] = LidarCoveragePolicy(**safety["policy"])
            safety["sectors"] = tuple(LidarSectorEvidence(**item) for item in safety["sectors"])
            data["lidar_safety"] = LidarSafetyEvidence(**safety)
        samples.append(DeviceSample(**data))
    return LiveDeviceSnapshot(TickContext(**value["context"]), DeviceHealth(**health), tuple(samples))


def final_to_wire(final):
    if not isinstance(final, FinalActuation):
        raise TypeError("peripheral drive requires FinalActuation")
    return asdict(final)


def final_from_wire(value):
    data = dict(value)
    data["context"] = TickContext(**data["context"])
    data["safety_decision"] = SafetyDecision(data["safety_decision"])
    if data.get("wheel_servo") is not None:
        target = dict(data["wheel_servo"])
        validity = dict(target["motion_validity"])
        validity["source_context"] = TickContext(**validity["source_context"])
        validity["localization_requirement"] = LocalizationRequirement(**validity["localization_requirement"])
        target["motion_validity"] = MotionValidity(**validity)
        if target.get("mcu_permit") is not None:
            target["mcu_permit"] = McuActuatorPermit(**target["mcu_permit"])
        data["wheel_servo"] = WheelServoTarget(**target)
    return FinalActuation(**data)
