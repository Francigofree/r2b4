"""Invocation-owned observations of the existing generic object tracker."""
import threading
import uuid


class ObjectObservationAdapter:
    capability_names = frozenset({"objects.open", "objects.snapshot", "objects.close"})

    def __init__(self, client_factory, consume):
        self.client_factory, self.consume = client_factory, consume
        self._lock = threading.Lock()
        self._sessions = {}

    @property
    def active(self):
        with self._lock:
            return bool(self._sessions)

    def descriptors(self):
        return {name: {"kind": "action", "supported": True, "available": True, "ready": True,
                       "owner": "object-observation"} for name in self.capability_names}

    def call(self, action, parameters, invocation_id=None):
        owner = invocation_id or "public"
        if action == "objects.open":
            if parameters:
                raise ValueError("objects.open accepts no parameters")
            with self._lock:
                if len(self._sessions) >= 8:
                    raise RuntimeError("OBJECT_SESSION_CAPACITY")
                handle = uuid.uuid4().hex
                self._sessions[handle] = owner, self.client_factory()
            return {"handle": handle}
        if set(parameters) != {"handle"} or not isinstance(parameters["handle"], str):
            raise ValueError("object operation requires its handle")
        with self._lock:
            handle = parameters["handle"]
            entry = self._sessions.get(handle)
            if entry is None or entry[0] != owner:
                raise RuntimeError("OBJECT_SESSION_REVOKED")
            client = entry[1]
            if action == "objects.close":
                del self._sessions[handle]
        if action == "objects.close":
            client.close()
            return {"status": "CLOSED", "cleanup": getattr(client, "cleanup_state", {"state": "CLOSED"})}
        if action != "objects.snapshot":
            raise KeyError(action)
        state = client.snapshot()
        with self._lock:
            if handle not in self._sessions:
                raise RuntimeError("OBJECT_SESSION_REVOKED")
        self.consume(state)
        return state

    def close_invocation(self, invocation_id):
        with self._lock:
            clients = [self._sessions.pop(key)[1] for key, entry in tuple(self._sessions.items())
                       if entry[0] == invocation_id]
        self._close_clients(clients)

    def close(self):
        with self._lock:
            clients = [entry[1] for entry in self._sessions.values()]
            self._sessions.clear()
        self._close_clients(clients)

    @staticmethod
    def _close_clients(clients):
        error = None
        for client in clients:
            try:
                client.close()
            except Exception as exc:
                error = error or exc
        if error is not None:
            raise error


from collections.abc import Mapping

def visual_objects(snapshot, now):
    """Original tracker image evidence, independent of physical range knowledge."""
    tracker, vision = (snapshot.get(key) for key in ("tracker_generation", "vision_generation"))
    if any(not isinstance(value, str) or not 0 < len(value) <= 64 for value in (tracker, vision)):
        return []
    result = []
    for obj in snapshot.get("objects", ())[:16]:
        stamp, label, identifier = (obj.get(key) for key in ("image_measurement_ns", "label", "object_id"))
        confidence = obj.get("confidence")
        if (type(stamp) is not int or not 0 <= now-stamp < 500_000_000
                or not isinstance(label, str) or not 0 < len(label) <= 64 or label == "person"
                or not isinstance(identifier, str) or not identifier.endswith(":"+tracker)
                or type(confidence) not in (int, float) or not .45 <= confidence <= 1):
            continue
        result.append(dict(track_id=identifier, label=label, image_measurement_ns=stamp,
            confidence=confidence, tracker_generation=tracker, vision_generation=vision,
            range_known=(obj.get("range_status") == "FRESH"
                         and type(obj.get("range_scan_ns")) is int
                         and 0 <= now-obj["range_scan_ns"] < 500_000_000
                         and type(obj.get("range_valid_until_ns")) is int
                         and now < obj["range_valid_until_ns"])))
    return result


def qualify_scene(snapshot, now, *, error=None, world_revision=None):
    state = snapshot if isinstance(snapshot, Mapping) else {}
    stamp = state.get("observed_monotonic_ns")
    ready = bool(state.get("running") and state.get("vision_generation") and state.get("odometry_epoch")
                 and type(stamp) is int and 0 <= now-stamp < 500_000_000)
    failure = error or state.get("error")
    objects = [obj for obj in state.get("objects", ())
        if isinstance(obj, Mapping) and isinstance(obj.get("object_id"), str)
        and obj.get("range_status") == "FRESH"
        and type(obj.get("range_scan_ns")) is int and 0 <= now-obj["range_scan_ns"] < 500_000_000
        and type(obj.get("range_valid_until_ns")) is int and now < obj["range_valid_until_ns"]]
    environment = {"state": "DEGRADED" if failure else "OBSERVING" if ready else "STARTING",
        "error": str(failure)[:256] if failure else None,
        "vision_generation": state.get("vision_generation"),
        "tracker_generation": state.get("tracker_generation"),
        "odometry_epoch": state.get("odometry_epoch"),
        "observed_monotonic_ns": state.get("observed_monotonic_ns"),
        "fresh_object_ids": [obj["object_id"] for obj in objects[:32]],
        "world_revision": world_revision}
    return state, environment, objects, ready and not failure


def observation_available(environment, now):
    stamp = environment.get("observed_monotonic_ns")
    return (environment.get("state") == "OBSERVING" and type(stamp) is int
            and 0 <= now-stamp < 500_000_000)


def inspection_evidence(state, environment, objects, activity, now, *, home=False, visit_target=None):
    image_ns = (state.get("processed_image") or {}).get("measurement_ns")
    new_objects = [obj for obj in objects
        if type(obj.get("image_measurement_ns")) is int
        and activity["selected_ns"] <= obj["image_measurement_ns"] <= now
        and now-obj["image_measurement_ns"] < 500_000_000
        and activity["selected_ns"] <= obj["range_scan_ns"]]
    if new_objects or (type(image_ns) is int and activity["selected_ns"] <= image_ns <= now
                       and now-image_ns < 500_000_000):
        target = activity.get("target_evidence") or {}
        source_matches = all(state.get(key) == target.get(key) for key in
                             ("vision_generation", "tracker_generation", "odometry_epoch"))
        if target.get("kind") == "last_known":
            source_matches = bool(visit_target and visit_target.get("landmark_id") == target.get("landmark_id")
                and all(state.get(key) == visit_target.get(key) for key in
                        ("vision_generation", "tracker_generation", "odometry_epoch")))
        observed_id = (visit_target or {}).get("track_id", target.get("track_id"))
        evidence = {**environment,
            "activity_id": activity["activity_id"],
            "image_measurement_ns": image_ns,
            "target_observed": any(obj.get("object_id") == observed_id
                and (not home or obj.get("label") == target.get("label")) for obj in new_objects)
                and (not home or source_matches),
            "matched_target": visit_target,
            "objects": [{k: obj.get(k) for k in ("object_id", "label", "range_scan_ns", "image_measurement_ns")}
                        for obj in new_objects[:16]]}
        return evidence
    return None


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
