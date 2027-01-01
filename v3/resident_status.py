"""Compact passive resident status projection and sidecar-owned file output."""

from __future__ import annotations

import json
import os
import stat
import threading
import time
from collections.abc import Mapping
from pathlib import Path

from v3.contracts import AcquisitionFrame, MissionIntent, NavigationPlan, RobotEstimate, WorldSnapshot
from v3.engine import TickResult

RESIDENT_PROCESS_STATUS_SCHEMA = "R2B4_V3_RESIDENT_PROCESS_STATUS_V1"
HOST_STATUS_MAX_AGE_NS = 500_000_000


def navigation_is_holding(status: Mapping[str, object]) -> bool:
    """An existing mission awaits native guidance; this grants no motion."""
    navigation = status.get("navigation")
    return (status.get("safety_decision") == "STOP" and status.get("safety_reason") == "ACTUATION_REVOKED"
            and isinstance(navigation, Mapping) and navigation.get("status") == "IDLE"
            and navigation.get("reason") in {
                "NAV2_PENDING", "NAV2_UNAVAILABLE", "NAV2_STALE", "NAV2_SENSOR_STALE",
                "NAV2_LOCALIZATION_HOLD", "NAV2_SUPERSEDED", "NAV2_EXPLORE_NEXT_GOAL",
                "NAV2_SUCCESS_UNCONFIRMED", "NAV2_EXPLORE_GOAL_UNAVAILABLE"})


def stop_is_acknowledged(status: Mapping[str, object]) -> bool:
    """Negative output acknowledgement; freshness and process identity are caller-owned."""
    mission = status.get("mission")
    return (status.get("safety_decision") == "STOP" and status.get("fault_layer") is None
            and status.get("enabled") is False
            and status.get("left_output") == 0 and status.get("right_output") == 0
            and isinstance(mission, Mapping) and mission.get("mode") == "STOP"
            and mission.get("lifecycle") in {"IDLE", "CANCELLED"})


def status_is_fresh(status: Mapping[str, object], *, observed_ns: int | None = None,
                    max_age_ns: int = HOST_STATUS_MAX_AGE_NS) -> bool:
    """One host observation-age rule; runtime safety remains independent."""
    stamp = status.get("monotonic_ns")
    if not isinstance(stamp, int) or isinstance(stamp, bool):
        return False
    now = time.monotonic_ns() if observed_ns is None else observed_ns
    return 0 <= now - stamp < max_age_ns


def _atomic_private_json(path: Path, payload: Mapping[str, object], mode: int, *, durable: bool = True) -> None:
    parent = path.parent
    parent.mkdir(parents=True, exist_ok=True)
    if parent.is_symlink() or not parent.is_dir():
        raise ValueError("status parent must be a regular directory")
    rendered = (json.dumps(dict(payload), sort_keys=True) + "\n").encode("utf-8")
    temporary = parent / (
        f".{path.name}.tmp.{os.getpid()}.{threading.get_ident()}.{time.monotonic_ns()}"
    )
    descriptor: int | None = None
    try:
        descriptor = os.open(
            temporary,
            os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_CLOEXEC", 0),
            mode,
        )
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("temporary status target must be a regular file")
        view = memoryview(rendered)
        while view:
            written = os.write(descriptor, view)
            if written <= 0:
                raise OSError("status write made no progress")
            view = view[written:]
        if durable:
            os.fsync(descriptor)
        os.close(descriptor)
        descriptor = None
        os.replace(temporary, path)
    finally:
        if descriptor is not None:
            os.close(descriptor)
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def _layer(result: TickResult, name: str) -> object | None:
    for record in result.trace.layers:
        if record.layer == name:
            return record.output
    return None


def _tick_status(
    result: TickResult,
    ready_for_active: bool = False,
) -> dict[str, object]:
    if type(ready_for_active) is not bool:
        raise TypeError("ready_for_active must be bool")
    acquisition = _layer(result, "L1")
    estimate = _layer(result, "L3")
    world = _layer(result, "L4")
    mission = _layer(result, "L5")
    navigation = _layer(result, "L6")
    health: list[dict[str, object]] = []
    if isinstance(acquisition, AcquisitionFrame):
        health = [
            {
                "device_id": item.device_id,
                "state": item.state.value,
                "reason": item.reason,
            }
            for item in acquisition.io_health
        ]
    estimate_payload: dict[str, object] | None = None
    if isinstance(estimate, RobotEstimate):
        from v3.capture_encoding import encode_value
        estimate_payload = {
            "local_pose": encode_value(estimate.local_pose),
            "global_pose": encode_value(estimate.global_pose),
            "map_to_odom": encode_value(estimate.map_to_odom),
            "localization_quality": encode_value(estimate.localization_quality),
            "transform_revision": estimate.transform_revision,
            "local_state_monotonic_ns": estimate.local_state_monotonic_ns,
            "frame_id": estimate.frame_id,
            "x_m": estimate.x_m,
            "y_m": estimate.y_m,
            "yaw_rad": estimate.yaw_rad,
            "v_mps": estimate.v_mps,
            "omega_rad_s": estimate.omega_rad_s,
        }

    world_payload: dict[str, object] | None = None
    if isinstance(world, WorldSnapshot):
        person_tracks = [
            {
                "track_id": track.track_id,
                "x_m": track.x_m,
                "y_m": track.y_m,
                "radius_m": track.radius_m,
                "vx_mps": track.vx_mps,
                "vy_mps": track.vy_mps,
                "confidence": track.confidence,
                "measurement_monotonic_ns": track.measurement_monotonic_ns,
                "prediction_valid_until_ns": track.prediction_valid_until_ns,
                "estimate_status": track.estimate_status.value,
            }
            for track in world.obstacle_tracks
            if track.track_id.startswith("person-")
        ]
        world_payload = {
            "frame_id": world.frame_id,
            "map_revision": world.map_revision,
            "freshness_ns": world.freshness_ns,
            "obstacle_track_count": len(world.obstacle_tracks),
            "person_tracks": person_tracks,
            "local_costmap": (
                None
                if world.local_costmap is None
                else {
                    "frame_id": world.local_costmap.frame_id,
                    "revision": world.local_costmap.revision,
                    "source_sequence": world.local_costmap.source_sequence,
                    # Freshness belongs to the original L4 scan, not status
                    # publication. Export only its compact lineage, no cells.
                    "measurement_monotonic_ns": (
                        world.context.monotonic_ns - world.local_costmap.freshness_ns
                    ),
                    "occupied_cell_count": len(world.local_costmap.occupied_cells),
                    "freshness_ns": world.local_costmap.freshness_ns,
                    "radius_m": world.local_costmap.radius_m,
                    "resolution_m": world.local_costmap.resolution_m,
                }
            ),
        }

    mission_payload: dict[str, object] | None = None
    if isinstance(mission, MissionIntent):
        mission_payload = {
            "mission_id": mission.mission_id,
            "mode": mission.mode.value,
            "lifecycle": mission.lifecycle.value,
            "stop_reason": mission.stop_reason,
            "target_track_id": mission.target_track_id,
            "constraints": {
                "max_v_mps": mission.constraints.max_v_mps,
                "max_omega_rad_s": mission.constraints.max_omega_rad_s,
            },
            "target_pose": (
                None
                if mission.target_pose is None
                else {
                    "x_m": mission.target_pose.x_m,
                    "y_m": mission.target_pose.y_m,
                    "yaw_rad": mission.target_pose.yaw_rad,
                }
            ),
        }

    navigation_payload: dict[str, object] | None = None
    if isinstance(navigation, NavigationPlan):
        validity = navigation.motion_validity
        navigation_payload = {
            "mission_id": navigation.mission_id,
            "status": navigation.status.value,
            "reason": navigation.reason,
            "progress": navigation.progress,
            "route_waypoint_count": len(navigation.route),
            "trajectory_candidate_count": len(navigation.trajectory_candidates),
            "goal_selection_reason": navigation.goal_selection_reason,
            "goal_selected_ns": navigation.goal_selected_ns,
            "motion_validity": (
                None if validity is None else {
                    "source_context": {
                        "tick_id": validity.source_context.tick_id,
                        "monotonic_ns": validity.source_context.monotonic_ns,
                    },
                    "valid_until_ns": validity.valid_until_ns,
                    "frame_id": validity.frame_id,
                    "scope": validity.scope,
                    "geometry_revision": validity.geometry_revision,
                    "geometry_captured_ns": validity.geometry_captured_ns,
                    "localization_requirement": {
                        "local_translation": validity.localization_requirement.local_translation,
                        "heading": validity.localization_requirement.heading,
                        "global_position": validity.localization_requirement.global_position,
                    },
                }
            ),
            "local_goal": (
                None
                if navigation.local_goal is None
                else {
                    "x_m": navigation.local_goal.x_m,
                    "y_m": navigation.local_goal.y_m,
                    "yaw_rad": navigation.local_goal.yaw_rad,
                }
            ),
        }

    final = result.final_actuation
    from v3.capture_encoding import encode_value
    mcu = ([] if not isinstance(acquisition, AcquisitionFrame) else
           [sample.mcu_wheel for sample in acquisition.samples if sample.mcu_wheel is not None])
    return {
        "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
        "state": "RUNNING",
        "tick_id": result.trace.context.tick_id,
        "monotonic_ns": result.trace.context.monotonic_ns,
        "fault_layer": result.trace.fault_layer,
        "safety_decision": final.safety_decision.value,
        "safety_reason": final.reason,
        "enabled": final.enabled,
        "left_output": final.left_output,
        "right_output": final.right_output,
        "wheel_servo": encode_value(final.wheel_servo),
        "mcu_feedback": encode_value(mcu[0]) if len(mcu) == 1 else None,
        "ready_for_active": ready_for_active,
        "source_health": health,
        "estimate": estimate_payload,
        "world": world_payload,
        "mission": mission_payload,
        "navigation": navigation_payload,
    }


def runtime_evidence(status, now):
    """Qualify the current owner without granting positive motion admission."""
    stamp = status.get("monotonic_ns") if isinstance(status, Mapping) else None
    if type(stamp) is not int or not 0 <= now - stamp < 500_000_000:
        raise RuntimeError("LIFE_STATUS_STALE")
    if status.get("state") != "RUNNING" or status.get("fault_layer"):
        raise RuntimeError("LIFE_RUNTIME_FAULT")
    decision, reason = status.get("safety_decision"), status.get("safety_reason")
    generation = ((status.get("estimate") or {}).get("localization_quality") or {}).get("generation")
    return {"monotonic_ns": stamp, "safety_decision": decision, "safety_reason": reason,
            "generation": generation}

def require_ready(status, now):
    evidence = runtime_evidence(status, now)
    decision, reason = evidence["safety_decision"], evidence["safety_reason"]
    if decision != "ALLOW" and not (decision == "STOP" and reason == "NOT_ACTIVE"):
        raise RuntimeError("LIFE_SAFETY_STOP:" + str(reason))
    return evidence

def navigation_readiness(status):
    """Consume the same localization capability contract as canonical Nav2 admission."""
    from r2b4_motion.contracts import LocalizationQuality, LocalizationRequirement, QualityState
    estimate = status.get("estimate") or {}
    fields = dict(estimate.get("localization_quality") or {})
    try:
        fields.pop("__type__", None)
        for key in ("local_translation", "heading", "global_position"):
            fields[key] = QualityState(fields[key])
        quality = LocalizationQuality(**fields)
        ready = (quality.supports(LocalizationRequirement(True, True, True))
                 and estimate.get("map_to_odom") is not None
                 and (estimate.get("local_pose") or estimate).get("frame_id") == "R2B4_ODOM_LOCAL")
    except (KeyError, TypeError, ValueError):
        ready = False
    return {"ready": ready, "reason": None if ready else "NAV2_LOCALIZATION_HOLD"}


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
