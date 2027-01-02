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
    MAX_GAP_NS = 2_500_000_000

    def __init__(self, world):
        self.world = world
        self.tracks = OrderedDict()

    @staticmethod
    def _scope(scope):
        saved = scope.frame_id, scope.map_id, scope.map_revision
        return saved if scope.map_revision is not None else (*saved, scope.runtime_pid)

    def _landmarks(self, scope):
        return [fact.value for fact in self.world.snapshot().facts.values()
                if fact.domain == "object_landmark" and fact.observation.validity_scope is not None
                and self._scope(fact.observation.validity_scope) == self._scope(scope)]

    @staticmethod
    def _track_source(value):
        return (value.get("tracker_generation"), value.get("vision_generation"), value.get("odometry_epoch"))

    def stationary_track(self, target, now):
        """Expose the existing stability evidence without inventing a landmark."""
        state = self.tracks.get((target.get("track_id"), self.world.clock_epoch))
        return bool(state and state["samples"] >= 3
                    and state.get("source") == self._track_source(target)
                    and state["last_scan"]-state["first_scan"] >= self.STABLE_NS
                    and 0 <= now-state["last_scan"] < self.MAX_GAP_NS)

    def visit_target(self, target):
        """Resolve a visit through our existing unique landmark association.

        Turning the camera away may replace a track ID. The landmark owner,
        rather than a second nearest-neighbour matcher in Brain, binds it back.
        """
        navigation = target.get("navigation_target") or {}
        if not navigation.get("entity_id"):
            return None
        landmark = self.world.read(navigation["entity_id"], "location")
        if (landmark.observation is None or landmark.freshness != "FRESH" or landmark.conflicts
                or landmark.value.get("state") != "STATIONARY"
                or landmark.value.get("label") != target.get("label")
                or landmark.observation.validity_scope is None
                or landmark.observation.validity_scope.to_jsonable() != navigation.get("validity_scope")
                or dist((landmark.value["x_m"], landmark.value["y_m"]),
                        (navigation["x_m"], navigation["y_m"])) > .6):
            return None
        if landmark.value.get("track_epoch") != self.world.clock_epoch:
            return None  # Last-known coordinates alone cannot prove re-recognition.
        track = landmark.value.get("track_id")
        fact = self.world.read("object:" + str(track), "location")
        if (fact.observation is None or fact.freshness != "FRESH" or fact.conflicts
                or fact.observation.validity_scope is None
                or any(fact.value.get(k) != landmark.value.get(k) for k in
                       ("label", "tracker_generation", "vision_generation", "odometry_epoch"))):
            return None
        return {"entity_id": fact.entity_id, "track_id": track, "label": fact.value["label"],
                "landmark_id": navigation["entity_id"],
                **{k: fact.to_jsonable()["value"].get(k) for k in ("tracker_generation", "vision_generation", "odometry_epoch")},
                "location": {**{k: fact.value.get(k) for k in ("frame_id", "x_m", "y_m")},
                    "measurement_time_ns": fact.observation.measurement_time_ns,
                    "validity_scope": fact.observation.validity_scope.to_jsonable()}}

    def inspection_location(self, target, matched, entity_id):
        """Qualify the new association and its current World location."""
        fact = self.world.read(matched["entity_id"] if matched else entity_id, "location")
        expected = matched if target.get("landmark_id") else target
        keys = ("label", "tracker_generation", "vision_generation", "odometry_epoch")
        if not matched:
            keys = ("track_id", *keys)
        if (fact.observation is None or fact.freshness != "FRESH" or fact.conflicts or expected is None
                or any(fact.value.get(key) != expected.get(key) for key in keys)
                or fact.observation.validity_scope is None):
            raise RuntimeError("HOME_OBJECT_LOCATION_UNPROVEN")
        return (matched["location"] if matched else
            {**{key: fact.value.get(key) for key in ("frame_id", "x_m", "y_m")},
             "measurement_time_ns": fact.observation.measurement_time_ns,
             "validity_scope": fact.observation.validity_scope.to_jsonable()})

    def _write(self, observation, state, status, point):
        source, scope = observation.value, observation.validity_scope
        value = dict(state["landmark"], label=source["label"], state=status,
            frame_id=scope.frame_id, x_m=point[0], y_m=point[1],
            track_id=source["track_id"], track_epoch=observation.clock_epoch,
            tracker_generation=source["tracker_generation"], vision_generation=source["vision_generation"],
            odometry_epoch=source["odometry_epoch"], association="UNIQUE",
            range_scan_ns=source["range_scan_ns"], image_measurement_ns=source["image_measurement_ns"],
            motion_authority=False)
        run_map = scope.map_revision is None
        if run_map:
            value.update(navigation_scope="RUN_MAP", tracker_generation=source["tracker_generation"],
                vision_generation=source["vision_generation"], odometry_epoch=source["odometry_epoch"])
        event = self.world.observe(value["landmark_id"], "location", value,
            domain="object_landmark", measurement_time_ns=observation.measurement_time_ns,
            measurement_utc_ns=observation.measurement_utc_ns,
            confidence=observation.confidence, source="object_memory", lineage=observation.lineage,
            validity_scope=ValidityScope(frame_id=scope.frame_id, map_id=scope.map_id,
                                         map_revision=scope.map_revision,
                                         runtime_pid=scope.runtime_pid if run_map else None))
        if event.accepted:
            state["landmark"] = value
            for other in self.tracks.values():
                if other is not state and (other.get("landmark") or {}).get("landmark_id") == value["landmark_id"]:
                    other["landmark"] = None
                    other["first_scan"] = other["last_scan"]
        return event

    def _association(self, observation, status, candidates):
        """Keep uncertainty in World without modifying a remembered object's place."""
        return self.world.observe("object:"+observation.value["track_id"], "association",
            {"status": status, "candidate_ids": [item["landmark_id"] for item in candidates][:16],
             "label": observation.value["label"], "motion_authority": False},
            domain="observation", measurement_time_ns=observation.measurement_time_ns,
            measurement_utc_ns=observation.measurement_utc_ns,
            confidence=observation.confidence, source="object_memory", lineage=observation.lineage,
            validity_scope=observation.validity_scope)

    def observe(self, observation):
        scope, value = observation.validity_scope, observation.value
        if observation.domain != "object_position" or scope is None:
            return None
        mapped = (scope.frame_id == "R2B4_BOOT_ROBOT_MAP" and scope.map_id is not None
                  and (scope.map_revision is not None or scope.runtime_pid is not None))
        track, label, scan = value["track_id"], value["label"], value["range_scan_ns"]
        point = float(value["x_m"]), float(value["y_m"])
        # Stability is a tracker/odometry property. A brief global localization
        # HOLD must not discard fresh independent object range evidence. Only
        # the final map projection may create or update durable coordinates.
        tracking_point = tuple(value.get("tracking_position_odom_m", point))
        key = track, observation.clock_epoch
        state = self.tracks.get(key)
        if state is None or state.get("source") != self._track_source(value):
            owned = [item for item in self._landmarks(scope) if mapped
                     if item.get("track_epoch") == observation.clock_epoch and item.get("track_id") == track
                     and self._track_source(item) == self._track_source(value)
                     and (scope.map_revision is not None or item.get("odometry_epoch") == value.get("odometry_epoch"))]
            state = dict(first_scan=scan, last_scan=-1, samples=0, anchor=tracking_point, point=point,
                         scope=self._scope(scope),
                         label=label, source=self._track_source(value), landmark=owned[0] if len(owned) == 1 else None)
            self.tracks[key] = state
            while len(self.tracks) > 32:
                self.tracks.popitem(last=False)
        self.tracks.move_to_end(key)
        if scan <= state["last_scan"]:
            return None
        if state["last_scan"] >= 0 and scan-state["last_scan"] > self.MAX_GAP_NS:
            state["first_scan"], state["anchor"] = scan, tracking_point
            state["samples"] = 0
        state["last_scan"], state["point"] = scan, point
        state["samples"] += 1
        if mapped and state["landmark"] is not None and state["scope"] != self._scope(scope):
            state["landmark"] = None
        landmark = state["landmark"]
        if (dist(tracking_point, state["anchor"]) > self.STABLE_RADIUS_M or mapped and landmark is not None
                and landmark.get("state") == "STATIONARY"
                and dist(point, (landmark["x_m"], landmark["y_m"])) > self.STABLE_RADIUS_M):
            state["anchor"], state["first_scan"] = tracking_point, scan
            state["samples"] = 1
            return None if landmark is None or not mapped else self._write(observation, state, "MOVING", point)
        if not mapped or scan-state["first_scan"] < self.STABLE_NS or state["samples"] < 3:
            return None
        state["scope"] = self._scope(scope)
        if landmark is None:
            known = [item for item in self._landmarks(scope) if item["label"] == label
                     and (scope.map_revision is not None or item.get("odometry_epoch") == value.get("odometry_epoch"))]
            # Simultaneously observed distinct tracks cannot own the same instance.
            # A class label alone cannot distinguish a moved chair from a new chair.
            def claimed(item):
                return any(other_key != key and other["scope"] == state["scope"]
                    and other.get("source") == state["source"]
                    and 0 <= scan-other["last_scan"] <= 200_000_000
                    and (other.get("landmark") or {}).get("landmark_id") == item["landmark_id"]
                    and dist(other["point"], point) > self.STABLE_RADIUS_M
                    for other_key, other in self.tracks.items())
            available = [item for item in known if not claimed(item)]
            candidates = [item for item in available
                          if dist(point, (item["x_m"], item["y_m"])) <= self.MATCH_RADIUS_M]
            close = [item for item in candidates
                     if dist(point, (item["x_m"], item["y_m"])) <= self.STABLE_RADIUS_M]
            if len(close) == 1 and len(candidates) == 1:
                if any(other_key != key and other.get("source") == state["source"]
                       and 0 <= scan-other["last_scan"] <= 200_000_000
                       and (other.get("landmark") or {}).get("landmark_id") == close[0]["landmark_id"]
                       for other_key, other in self.tracks.items()):
                    return self._association(observation, "AMBIGUOUS", close)
                landmark = close[0]
            elif available:
                return self._association(observation, "AMBIGUOUS" if candidates else "UNRESOLVED", candidates or available)
            else:
                identity = self._scope(scope), key, state["first_scan"], {
                    k: observation.to_jsonable()["value"].get(k)
                    for k in ("tracker_generation", "vision_generation", "odometry_epoch")}
                digest = sha256(json.dumps(identity, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:16]
                landmark = {"landmark_id": "object_landmark:"+digest}
            state["landmark"] = landmark
        return self._write(observation, state, "STATIONARY", point)


import math

def _home_attempted(attempts, obj, landmark, now):
    matching = [old for old in attempts if old.get("landmark_id") == landmark["entity_id"] or old.get("target") in
        {obj["entity_id"], landmark["entity_id"]} or
        (not old.get("landmark_id") and old.get("label") == obj.get("label")
         and old.get("scope") == home_object_scope(obj)
         and math.hypot(old["x_m"]-obj["x_m"], old["y_m"]-obj["y_m"]) <= .5)]
    if not matching:
        return False
    # Keep successful visits once per run. A failed place gets at most one
    # retry, after cooldown AND a new canonical positive observation. Merely
    # querying remembered coordinates cannot renew the failed evidence.
    if (len(matching) >= 2 or any(old.get("landmark_id") != landmark["entity_id"]
                                  or old.get("status") not in {"UNCONFIRMED", "BLOCKED", "SKIPPED"}
                                  or type(old.get("time_ns")) is not int for old in matching)):
        return True
    failed_ns = max(old["time_ns"] for old in matching)
    return (now-failed_ns < 30_000_000_000 or obj.get("kind") != "live"
            or any(type(landmark.get(key)) is not int
                   or not failed_ns < landmark[key] <= now
                   or now-landmark[key] >= 500_000_000
                   for key in ("image_measurement_ns", "range_scan_ns")))

def home_object_scope(obj):
    import json
    return json.dumps(obj.get("odometry_epoch"), sort_keys=True, separators=(",", ":"))


def visit_target_changed(target, memory):
    """Revalidate admitted map knowledge without requiring camera visibility."""
    navigation = target.get("navigation_target") or {}
    scope = navigation.get("validity_scope") or {}
    context = memory.get("object_context") or {}
    persistent = context.get("persistent_map") or {}
    if (persistent and (persistent.get("map_id") != scope.get("map_id")
            or persistent.get("map_revision") != scope.get("map_revision")
            or persistent.get("mode") != ("mapping" if scope.get("runtime_pid") is not None else "localization"))
            or scope.get("runtime_pid") is not None and context and (
                context.get("runtime_pid") != scope["runtime_pid"]
                or context.get("clock_epoch") != navigation.get("clock_epoch")
                or persistent and persistent.get("odometry_epoch") != navigation.get("odometry_epoch"))):
        return "TARGET_KNOWLEDGE_CHANGED"
    if context and (not context.get("current") or not context.get("complete")):
        return "TARGET_CONTEXT_UNAVAILABLE"
    current = next((row for row in memory.get("object_landmarks", ())
                    if row["entity_id"] == navigation.get("entity_id")), None)
    if current is None:
        return "TARGET_CONTEXT_UNAVAILABLE"
    if (current.get("validity_scope") != navigation.get("validity_scope")
            or ((navigation.get("validity_scope") or {}).get("map_revision") is None
                and current.get("odometry_epoch") != navigation.get("odometry_epoch"))):
        return "TARGET_KNOWLEDGE_CHANGED"
    if math.hypot(current["x_m"]-navigation["x_m"], current["y_m"]-navigation["y_m"]) > .6:
        return "OBJECT_LOCATION_CHANGED"
    return None


def visit_candidates(memory, env, now, requested_target=None):
    stamp = env.get("observed_monotonic_ns")
    seeing = (env.get("state") == "OBSERVING" and type(stamp) is int and 0 <= now-stamp < 500_000_000)
    attempts = memory.get("home_attempts", ())
    if len(attempts) >= 16:
        return []  # Bounded ledger capacity cannot silently re-enable a visit.
    candidates = []
    for landmark in memory.get("object_landmarks", ()):
        # Match optional live evidence to this canonical instance, including
        # source generations. Reused track IDs after reboot cannot suppress a
        # remembered target or attach an unrelated observation to it.
        live = [obj for obj in memory.get("objects", ()) if seeing and obj.get("kind") == "live"
                and landmark.get("track_epoch") == (memory.get("object_context") or {}).get("clock_epoch")
                and obj.get("stationary") and obj.get("track_id") in env.get("fresh_object_ids", ())
                and all(obj.get(key) == landmark.get(key) for key in
                    ("track_id", "label", "tracker_generation", "vision_generation", "odometry_epoch"))]
        recalled = next((obj for obj in memory.get("objects", ())
                         if obj.get("kind") == "last_known" and obj["entity_id"] == landmark["entity_id"]), None)
        obj = live[0] if len(live) == 1 else recalled
        if obj is None:
            continue
        if _home_attempted(attempts, obj, landmark, now):
            continue
        if requested_target not in (None, obj["entity_id"], landmark["entity_id"]):
            continue
        candidates.append(dict(obj, landmark_id=landmark["entity_id"], navigation_target={key: landmark.get(key)
            for key in ("entity_id", "x_m", "y_m", "validity_scope", "odometry_epoch", "clock_epoch")}))
    return candidates


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
