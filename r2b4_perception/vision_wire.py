"""Compact camera metadata projection shared by service and legacy adapter."""
from __future__ import annotations

from .picamera2_camera import CameraEdgeSnapshot


def _wire_camera(edge: CameraEdgeSnapshot) -> tuple[object, ...]:
    status = edge.status
    frame = edge.frame
    status_wire = (
        status.running,
        status.frame_sequence,
        status.frame_age_ns,
        status.last_error,
        status.camera_model,
        status.completion_lag_ns,
    )
    frame_wire = None
    if frame is not None:
        frame_wire = (
            frame.sequence,
            frame.sensor_timestamp_ns,
            frame.measurement_monotonic_ns,
            frame.completed_monotonic_ns,
            frame.exposure_time_ns,
            frame.frame_duration_ns,
            frame.width,
            frame.height,
            frame.pixel_format,
            frame.stride_bytes,
            frame.frame_size_bytes,
            frame.focus_state,
            frame.lens_position,
            frame.calibration_state,
            frame.calibration_id,
            frame.rectified_K,
            frame.rectification_duration_ns,
            frame.owner_generation,
        )
    return status_wire, frame_wire


