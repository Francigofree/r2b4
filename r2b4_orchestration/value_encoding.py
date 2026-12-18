"""Pure immutable value encoding shared by config snapshots and capture.

No file/container, execution, or hardware authority is imported.
"""
from __future__ import annotations
import math
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from enum import Enum

class CaptureEncodingError(RuntimeError):
    """A capture value violates the serialization/integrity contract."""


def encode_value(value: object, *, compact_data_fields: bool = False) -> object:
    """Encode typed V3 values without making serialization runtime authority."""

    return _encode_value(value, compact_data_fields)


def _encode_value(value: object, compact_data_fields: bool) -> object:
    if isinstance(value, Enum):
        return value.value
    if value is None or isinstance(value, (str, int, bool)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise CaptureEncodingError("capture values must be finite")
        return value
    if is_dataclass(value) and not isinstance(value, type):
        encoded = {
            "__type__": type(value).__name__,
            **{
                field.name: _encode_value(getattr(value, field.name), compact_data_fields)
                for field in fields(value)
                if not _legacy_absent_field(value, field.name)
            },
        }
        return _encoded_data_field(encoded) if compact_data_fields else encoded
    if isinstance(value, Mapping):
        encoded = {str(key): _encode_value(item, compact_data_fields) for key, item in value.items()}
        return _encoded_data_field(encoded) if compact_data_fields else encoded
    if isinstance(value, frozenset):
        if not all(isinstance(item, str) for item in value):
            raise CaptureEncodingError(
                "capture frozenset values must contain strings"
            )
        return [_encode_value(item, compact_data_fields) for item in sorted(value)]
    if isinstance(value, (tuple, list)):
        return [_encode_value(item, compact_data_fields) for item in value]
    raise CaptureEncodingError(f"cannot serialize capture value {type(value).__name__}")


def _legacy_absent_field(value: object, name: str) -> bool:
    if name == "stage_order" and type(value).__name__ == "TickTrace":
        return getattr(value, name) is None
    if name == "local_state_monotonic_ns" and getattr(value, name) is None:
        return type(value).__name__ == "RobotEstimate"
    if name == "external_odometry" and getattr(value, name) is None:
        return type(value).__name__ == "PoseFilterStateCheckpoint"
    if name == "local_provider" and getattr(value, name) == "native":
        return type(value).__name__ == "NativeStateEstimatorConfig"
    if name in ('mcu_feedback', 'mcu_samples') and not getattr(value, name):
        return type(value).__name__ in ('AdmittedFrame', 'AdmissionStateCheckpoint')
    if type(value).__name__ == 'McuWheelMeasurement' and name in (
            'left_window_host_ns', 'right_window_host_ns'):
        return getattr(value, name) is None
    # Preserve historical duty encodings only for these additive optional
    # fields. Nondefault servo/validity data is always persisted and compared.
    if name not in ("motion_validity", "wheel_servo", "servo_control", "motion_revoked", "mcu_wheel", "arm_zero", "require_mcu_feedback", "maximum_feedback_age_ns", "mcu_capture_us", "mcu_identity", "mcu_permit", "lidar_safety", "directional_policy"):
        return False
    optional = {
        "ConstrainedMotion": ("motion_validity",),
        "WheelVelocitySetpoint": ("motion_validity",),
        "ActuatorRequest": ("wheel_servo",),
        "FinalActuation": ("wheel_servo",),
        "NativeControlCompositionConfig": ("servo_control",),
        "DeviceSample": ("mcu_wheel", "lidar_safety"),
        "Observation": ("mcu_wheel", "lidar_safety"),
        "LidarSafetyConfig": ("directional_policy",),
        "NativeLidarPortConfig": ("directional_policy",),
        "EncoderAnchor": ("mcu_capture_us", "mcu_identity"),
        "WheelServoTarget": ("mcu_permit",),
    }
    if name in optional.get(type(value).__name__, ()) and getattr(value, name) is None:
        return True
    if type(value).__name__=='WheelServoConfig' and name=='maximum_feedback_age_ns' and getattr(value,name)==100_000_000:
        return True
    return (getattr(value,name) is False and (type(value).__name__,name) in (
        ('ActuatorRequest','motion_revoked'),('WheelServoTarget','arm_zero'),('WheelServoConfig','require_mcu_feedback')))


def _encoded_data_field(value: dict[str, object]) -> dict[str, object]:
    # Exactly the existing on-disk DataField shape, fused into encoding so the
    # observation consumer need not walk and copy the completed graph again.
    if (len(value) == 3 and value.get("__type__") == "DataField"
            and isinstance(value.get("key"), str) and "value" in value):
        return {"$df": [value["key"], value["value"]]}
    return value


