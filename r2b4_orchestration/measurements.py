"""Invocation-owned, non-motion observations of the existing native producer."""
from __future__ import annotations

import math
import threading
import time
import uuid

from r2b4_hardware.peripheral_client import NativePeripheralClient, PRODUCER_MAX_AGE_NS
from r2b4_motion.contracts import DeviceHealthState


def measurement_snapshot(client, observed_ns):
    # The collector publishes one complete immutable snapshot dictionary.
    snapshots = tuple(client._latest.values())
    rows = []
    for snapshot in snapshots:
        for sample in snapshot.samples or (None,):
            measured = None if sample is None else sample.captured_monotonic_ns
            fresh = measured is not None and 0 <= observed_ns - measured <= PRODUCER_MAX_AGE_NS
            state = ("FAILED" if client.failed or client.closed else
                     "FAILED" if snapshot.health.state is DeviceHealthState.FAILED else
                     "NO_DATA" if sample is None else "STALE" if not fresh else
                     "DEGRADED" if snapshot.health.state is not DeviceHealthState.OK else "FRESH")
            row = {"device_id": snapshot.health.device_id, "kind": None if sample is None else sample.kind,
                   "sequence": None if sample is None else sample.sequence,
                   "measurement_time_ns": measured, "publication_time_ns": snapshot.context.monotonic_ns,
                   "state": state, "valid": state == "FRESH",
                   "reason": client.failure_reason or snapshot.health.reason}
            if sample is not None and sample.kind == "local_odometry":
                values = {field.key: field.value for field in sample.values}
                pose = {key: values.get(key) for key in ("x_m", "y_m", "yaw_rad", "v_mps", "omega_rad_s")}
                qualified = (all(type(v) in (float, int) and math.isfinite(v) for v in pose.values())
                    and values.get("frame_id") == "R2B4_ODOM_LOCAL"
                    and values.get("child_frame_id") == "base_link"
                    and values.get("odometry_generation") is not None)
                row.update(frame_id=values.get("frame_id"), generation=values.get("odometry_generation"),
                           estimate_time_ns=values.get("estimate_monotonic_ns"),
                           pose=pose if qualified else None)
                if not qualified:
                    row.update(valid=False, state="DEGRADED" if state == "FRESH" else state,
                               reason=row["reason"] or "POSE_UNQUALIFIED")
            rows.append(row)
    return {"schema": "R2B4_MEASUREMENTS_V1", "generation": client.generation,
            "config_id": client.config_id, "observation_time_ns": observed_ns,
            "state": "FAILED" if client.failed or client.closed else "AVAILABLE" if rows else "NO_DATA",
            "reason": client.failure_reason, "devices": rows}


class MeasurementInterfaceAdapter:
    name = "measurements"
    read_capability_names = frozenset()
    capability_names = frozenset({"measurements.open", "measurements.snapshot", "measurements.close"})

    def __init__(self, root, *, client_factory=NativePeripheralClient, environment="live"):
        self.root, self.client_factory = root, client_factory
        self.environment = environment
        self._lock = threading.Lock()
        self._sessions = {}

    @property
    def active(self):
        with self._lock:
            return bool(self._sessions)

    def capabilities(self):
        return {name: {"kind": "action", "supported": True, "available": True, "ready": True,
                       "owner": "native-measurements", "environment": self.environment, "description": "Non-motion, own-demand measurement session"}
                for name in self.capability_names}

    def read(self, resource):
        raise KeyError(resource)

    def execute(self, action, **parameters):
        return self.call(action, parameters)

    def call(self, action, parameters, invocation_id=None):
        if action not in self.capability_names:
            raise KeyError(action)
        owner = invocation_id or "public"
        if action == "measurements.open":
            if parameters:
                raise ValueError("measurement open accepts no parameters")
            handle = uuid.uuid4().hex
            with self._lock:
                if len(self._sessions) >= 8:
                    raise RuntimeError("MEASUREMENT_SESSION_CAPACITY")
                self._sessions[handle] = (owner, None)
            client = None
            try:
                client = self.client_factory(self.root, motion=False)
                with self._lock:
                    if handle not in self._sessions:
                        raise RuntimeError("MEASUREMENT_SESSION_REVOKED")
                    self._sessions[handle] = owner, client
                return {"handle": handle, "generation": client.generation, "config_id": client.config_id}
            except BaseException:
                with self._lock:
                    self._sessions.pop(handle, None)
                if client is not None:
                    client.close()
                raise
        if set(parameters) != {"handle"} or not isinstance(parameters["handle"], str):
            raise ValueError("measurement operation requires its handle")
        handle = parameters["handle"]
        with self._lock:
            session = self._sessions.get(handle)
            if session is None or session[0] != owner or session[1] is None:
                raise RuntimeError("MEASUREMENT_SESSION_UNAVAILABLE")
            client = session[1]
            if action == "measurements.close":
                self._sessions.pop(handle)
        if action == "measurements.close":
            client.close()
            return {"status": "CLOSED", "handle": handle}
        return {**measurement_snapshot(client, time.monotonic_ns()), "environment": self.environment}

    def close_invocation(self, invocation_id=None):
        owner = invocation_id or "public"
        with self._lock:
            clients = []
            for handle, (key, client) in tuple(self._sessions.items()):
                if key == owner:
                    self._sessions.pop(handle)
                    if client is not None:
                        clients.append(client)
        for client in clients:
            client.close()

    def close(self):
        with self._lock:
            owners = {key for key, _ in self._sessions.values()}
        for owner in owners:
            self.close_invocation(owner)


from collections.abc import Mapping

def measurement_evidence(snapshot, now, after_ns):
    """Keep original native provenance; a fresh envelope cannot renew old data."""
    if (not isinstance(snapshot, Mapping) or snapshot.get("schema") != "R2B4_MEASUREMENTS_V1"
            or snapshot.get("state") != "AVAILABLE" or not snapshot.get("generation")
            or not snapshot.get("config_id")):
        raise RuntimeError("LIFE_SENSOR_EVIDENCE_UNAVAILABLE")
    rows = []
    for row in snapshot.get("devices", ()):
        if not isinstance(row, Mapping):
            continue
        stamp = row.get("measurement_time_ns") if isinstance(row, Mapping) else None
        if (row.get("valid") is True and row.get("state") == "FRESH"
                and type(stamp) is int and after_ns <= stamp <= now
                and now - stamp < 500_000_000 and type(row.get("sequence")) is int):
            rows.append({key: row.get(key) for key in (
                "device_id", "kind", "sequence", "measurement_time_ns", "generation")})
    if not rows:
        raise RuntimeError("LIFE_SENSOR_DATA_STALE_OR_INVALID")
    return {"generation": snapshot["generation"], "config_id": snapshot["config_id"],
            "devices": rows[:32]}


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
