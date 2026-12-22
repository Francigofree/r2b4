"""Remember stationary objects from qualified map observations, in PublicWorld.

This is semantic last-known knowledge, never a geometric map or motion authority.
Transient tracker association is bounded; durable facts use the existing store.
"""
from collections import OrderedDict
from hashlib import sha256
import json
from math import dist

from .world_model import ValidityScope


class ObjectMemory:
    STABLE_NS = 1_000_000_000
    STABLE_RADIUS_M = .25
    MATCH_RADIUS_M = .5

    def __init__(self, world):
        self.world = world
        self.tracks = OrderedDict()

    @staticmethod
    def _scope(scope):
        return scope.frame_id, scope.map_id, scope.map_revision

    def _landmarks(self, scope):
        return [fact.value for fact in self.world.snapshot().facts.values()
                if fact.domain == "object_landmark" and fact.observation.validity_scope is not None
                and self._scope(fact.observation.validity_scope) == self._scope(scope)]

    def _write(self, observation, state, status, point):
        source, scope = observation.value, observation.validity_scope
        value = dict(state["landmark"], label=source["label"], state=status,
            frame_id=scope.frame_id, x_m=point[0], y_m=point[1],
            track_id=source["track_id"], track_epoch=observation.clock_epoch,
            range_scan_ns=source["range_scan_ns"], image_measurement_ns=source["image_measurement_ns"],
            motion_authority=False)
        event = self.world.observe(value["landmark_id"], "location", value,
            domain="object_landmark", measurement_time_ns=observation.measurement_time_ns,
            confidence=observation.confidence, source="object_memory", lineage=observation.lineage,
            validity_scope=ValidityScope(frame_id=scope.frame_id, map_id=scope.map_id,
                                         map_revision=scope.map_revision))
        if event.accepted:
            state["landmark"] = value
        return event

    def observe(self, observation):
        scope, value = observation.validity_scope, observation.value
        if (observation.domain != "object_position" or scope is None
                or scope.frame_id != "R2B4_BOOT_ROBOT_MAP" or scope.map_id is None
                or scope.map_revision is None):
            return None
        track, label, scan = value["track_id"], value["label"], value["range_scan_ns"]
        point = float(value["x_m"]), float(value["y_m"])
        key = self._scope(scope), track, observation.clock_epoch
        state = self.tracks.get(key)
        if state is None:
            owned = [item for item in self._landmarks(scope)
                     if item.get("track_epoch") == observation.clock_epoch and item.get("track_id") == track]
            state = dict(first_scan=scan, last_scan=-1, anchor=point, point=point,
                         label=label, landmark=owned[0] if len(owned) == 1 else None)
            self.tracks[key] = state
            while len(self.tracks) > 32:
                self.tracks.popitem(last=False)
        self.tracks.move_to_end(key)
        if scan <= state["last_scan"]:
            return None
        state["last_scan"], state["point"] = scan, point
        landmark = state["landmark"]
        if (dist(point, state["anchor"]) > self.STABLE_RADIUS_M or landmark is not None
                and landmark["state"] == "STATIONARY"
                and dist(point, (landmark["x_m"], landmark["y_m"])) > self.STABLE_RADIUS_M):
            state["anchor"], state["first_scan"] = point, scan
            return None if landmark is None else self._write(observation, state, "MOVING", point)
        if scan-state["first_scan"] < self.STABLE_NS:
            return None
        if landmark is None:
            candidates = [item for item in self._landmarks(scope) if item["label"] == label
                          and dist(point, (item["x_m"], item["y_m"])) <= self.MATCH_RADIUS_M]
            if len(candidates) > 1:
                return None  # Association ambiguity is not physical re-identification.
            if candidates:
                candidate = candidates[0]
                if any(other_key != key and other_key[0] == key[0] and other["label"] == label
                       and 0 <= scan-other["last_scan"] <= self.STABLE_NS
                       and dist(other["point"], (candidate["x_m"], candidate["y_m"])) <= self.MATCH_RADIUS_M
                       for other_key, other in self.tracks.items()):
                    return None
                landmark = candidate
            else:
                identity = key, state["first_scan"]
                digest = sha256(json.dumps(identity, separators=(",", ":")).encode()).hexdigest()[:16]
                landmark = {"landmark_id": "object_landmark:"+digest}
            state["landmark"] = landmark
        return self._write(observation, state, "STATIONARY", point)
