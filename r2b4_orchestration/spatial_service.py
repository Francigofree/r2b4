"""Persistent spatial indexes derived from completed public robot evidence.

The host service groups existing Public World facts into places, located entities
and explicit topology relations. It acquires no sensors, invents no coordinates,
and has no execution port. Durable knowledge remains useful for naming and task
planning after a restart; current coordinates still require source revalidation.
"""
from __future__ import annotations

import json
import math
import hashlib
import threading
import time
from collections import OrderedDict
from collections.abc import Mapping
from dataclasses import dataclass, replace

from .spatial_coverage import SpatialCoverage
from .world_model import (KnowledgeState, PublicWorldModel, WorldFact, WorldLocation,
                          ValidityScope, retention_class, _text)


SPATIAL_SCHEMA = "R2B4_GLOBAL_SPATIAL_MODEL_V1"
SPATIAL_STATE_SCHEMA = "R2B4_GLOBAL_SPATIAL_MODEL_STATE_V1"
_SPATIAL_DOMAINS = frozenset({"room_topology", "object_position", "person_position",
                              "object_identity", "object_landmark", "person_identity", "map"})
_CONTEXT_MAX_AGE_NS = 500_000_000


@dataclass(frozen=True, slots=True)
class SpatialQuery:
    entity_id: str | None = None
    kind: str = "entities"
    limit: int = 32
    require_current: bool = False

    def __post_init__(self):
        if self.entity_id is not None and (not isinstance(self.entity_id, str)
                or not self.entity_id.strip() or len(self.entity_id) > 256):
            raise ValueError("spatial entity_id must be a bounded nonempty string")
        if self.kind not in {"entities", "relations", "coverage"}:
            raise ValueError("invalid spatial query kind")
        if type(self.limit) is not int or not 1 <= self.limit <= 64:
            raise ValueError("spatial query limit must be in 1..64")
        if type(self.require_current) is not bool:
            raise ValueError("require_current must be boolean")

    def to_jsonable(self):
        return {name: getattr(self, name) for name in self.__dataclass_fields__}

    @classmethod
    def from_jsonable(cls, value):
        if not isinstance(value, Mapping) or set(value) - set(cls.__dataclass_fields__):
            raise ValueError("invalid spatial query")
        return cls(**value)


@dataclass(frozen=True, slots=True)
class SpatialEntity:
    entity_id: str
    kind: str
    facts: tuple[WorldFact, ...]

    def to_jsonable(self):
        return {"entity_id": self.entity_id, "kind": self.kind,
                "facts": [fact.to_jsonable() for fact in self.facts]}


@dataclass(frozen=True, slots=True)
class SpatialRelation:
    entity_id: str
    target_entity_id: str
    relation: str
    evidence: WorldFact

    def to_jsonable(self):
        return {"entity_id": self.entity_id, "target_entity_id": self.target_entity_id,
                "relation": self.relation, "evidence": self.evidence.to_jsonable()}


@dataclass(frozen=True, slots=True)
class SpatialQueryResult:
    revision: int
    observation_time_ns: int
    clock_epoch: str
    query: SpatialQuery
    entities: tuple[SpatialEntity, ...] = ()
    relations: tuple[SpatialRelation, ...] = ()
    truncated: bool = False
    facts_evicted: int = 0
    coverage: tuple[SpatialCoverage, ...] = ()

    def to_jsonable(self):
        return {"schema": SPATIAL_SCHEMA, "revision": self.revision,
                "observation_time_ns": self.observation_time_ns, "clock_epoch": self.clock_epoch,
                "query": self.query.to_jsonable(), "entities": [item.to_jsonable() for item in self.entities],
                "relations": [item.to_jsonable() for item in self.relations],
                "truncated": self.truncated, "facts_evicted": self.facts_evicted,
                "coverage": [item.to_jsonable() for item in self.coverage]}

    @classmethod
    def from_jsonable(cls, value):
        if not isinstance(value, Mapping) or value.get("schema") != SPATIAL_SCHEMA:
            raise ValueError("invalid spatial query result")
        query = SpatialQuery.from_jsonable(value.get("query"))
        entities, relations = value.get("entities", []), value.get("relations", [])
        coverage = value.get("coverage", [])
        if (not isinstance(entities, (list, tuple)) or not isinstance(relations, (list, tuple))
                or len(entities) > query.limit or len(relations) > query.limit
                or query.kind == "entities" and relations or query.kind == "relations" and entities
                or query.kind == "coverage" and (entities or relations)):
            raise ValueError("spatial result exceeds query capacity")
        if (not isinstance(coverage, (list, tuple)) or len(coverage) > query.limit
                or query.kind != "coverage" and coverage):
            raise ValueError("spatial history result exceeds query capacity")
        for item in entities:
            if not isinstance(item, Mapping) or not isinstance(item.get("facts"), (list, tuple)) or len(item["facts"]) > 128:
                raise ValueError("invalid spatial entity evidence")
        return cls(value["revision"], value["observation_time_ns"], value["clock_epoch"], query,
                   tuple(SpatialEntity(item["entity_id"], item["kind"],
                                       tuple(WorldFact.from_jsonable(fact) for fact in item["facts"])) for item in entities),
                   tuple(SpatialRelation(item["entity_id"], item["target_entity_id"], item["relation"],
                                         WorldFact.from_jsonable(item["evidence"])) for item in relations),
                   value.get("truncated", False), value.get("facts_evicted", 0),
                   tuple(SpatialCoverage.from_jsonable(item) for item in coverage))


class SpatialService:
    """A bounded derived index; PublicWorldModel remains the fact authority."""

    def __init__(self, world: PublicWorldModel, *, clock_ns=time.monotonic_ns,
                 max_facts: int = 128, max_bytes: int = 192 * 1024):
        if type(max_facts) is not int or not 1 <= max_facts <= 128 or type(max_bytes) is not int or max_bytes < 1024:
            raise ValueError("invalid spatial storage bound")
        self.world, self.clock_ns = world, clock_ns
        self.max_facts, self.max_bytes = max_facts, max_bytes
        self._lock = threading.RLock()
        self._facts = OrderedDict()
        self._sizes = {}
        self._bytes = self._revision = self._facts_evicted = 0
        self._retention_limits = {"knowledge": {"max_facts": min(max_facts, 64), "max_bytes": min(max_bytes, 112 * 1024)},
                                  "transient": {"max_facts": min(max_facts, 64), "max_bytes": min(max_bytes, 80 * 1024)}}
        self._retention_evicted = {"knowledge": 0, "transient": 0}
        self._retention_rejected = {"knowledge": 0, "transient": 0}
        self._source_revision = -1
        self._source_fact_revisions = {}
        self._context = None
        self._person_state = None
        self._object_state = None
        self._continuity = 0
        self._context_boundary_ns = None
        self._global_context_boundary_ns = None
        self._retired_runtimes = set()
        self._coverage = OrderedDict()

    def close(self):
        pass

    def _remember_coverage(self, fact):
        value, observation = fact.value, fact.observation
        if not isinstance(value, Mapping) or value.get("kind") != "visited_area":
            return
        qualified = self._qualified(self._facts[(fact.entity_id, fact.attribute)], self.clock_ns())
        scope = observation.validity_scope
        if (qualified.freshness != "FRESH" or qualified.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY}
                or scope is None or scope.runtime_pid is None):
            return
        generation = value.get("localization_generation")
        visit = value.get("pose_reference_time_ns")
        if type(generation) is not int or type(visit) is not int or visit < 0:
            return
        map_id = self._coverage_map_id(scope, generation, observation.clock_epoch)
        persistent = self._context.get("persistent_map") if self._context else None
        if persistent and persistent["localized"] and scope.frame_id == "R2B4_BOOT_ROBOT_MAP":
            map_id = persistent["map_id"]
        item = SpatialCoverage(map_id, fact.entity_id, scope.frame_id, observation.clock_epoch,
            scope.runtime_pid, generation, scope.map_revision, observation.sequence, observation.revision,
            visit, observation.measurement_time_ns, observation.confidence, observation.source,
            observation.lineage)
        previous = self._coverage.get((map_id, fact.entity_id))
        if previous is not None:
            if item.last_observation_ns <= previous.last_observation_ns:
                return
            item = replace(item, last_attempt_ns=previous.last_attempt_ns,
                           attempt_outcome=previous.attempt_outcome, cooldown_until_ns=previous.cooldown_until_ns,
                           last_attempt_behavior_id=previous.last_attempt_behavior_id,
                           last_attempt_command_id=previous.last_attempt_command_id)
        self._coverage[(map_id, fact.entity_id)] = item
        self._coverage.move_to_end((map_id, fact.entity_id))
        self._bound_coverage()

    @staticmethod
    def _coverage_map_id(scope, generation, epoch):
        if scope.map_id is not None and scope.frame_id == "R2B4_BOOT_ROBOT_MAP":
            return scope.map_id
        # PIDs and localization generations can repeat after a reboot. Their
        # originating clock epoch and frame are part of this gauge identity.
        gauge = hashlib.sha256(json.dumps([epoch, scope.frame_id], separators=(",", ":")).encode()).hexdigest()
        return f"runtime:{scope.runtime_pid}:generation:{generation}:gauge:{gauge}"

    def _bound_coverage(self):
        sizes = {key: len(json.dumps(item.to_jsonable(), separators=(",", ":")).encode())
                 for key, item in self._coverage.items()}
        total = sum(sizes.values())
        while len(self._coverage) > 128 or total > 128 * 1024:
            key, _ = self._coverage.popitem(last=False)
            total -= sizes[key]

    def completed_behavior(self, state):
        """Record strategy outcomes from completed host evidence, never commands."""
        result = dict(state.result)
        target = result.get("strategic_target_entity_id")
        if state.name != "strategic_explore" or not isinstance(target, str):
            return
        with self._lock:
            candidates = [entry for key, entry in self._facts.items() if key[0] == target
                          and entry[0].attribute == "location"]
            if not candidates:
                return
            fact = self._qualified(candidates[0], self.clock_ns())
            obs, location = fact.observation, fact.location
            scope = obs.validity_scope
            generation = candidates[0][1]
            if scope is not None and scope.map_id and self._context:
                generation = self._context["localization_generation"]
                scope = replace(scope, runtime_pid=self._context["runtime_pid"])
            if (scope is None or scope.runtime_pid is None or location is None or generation is None
                    or fact.freshness != "FRESH"):
                return
            map_id = self._coverage_map_id(scope, generation, obs.clock_epoch)
            key = (map_id, target)
            previous = self._coverage.get(key)
            stamp = state.measurement_time_ns
            outcome = str(result.get("strategic_target_outcome") or state.lifecycle.value)
            if outcome not in {"ACTIVE", "COMPLETED", "FAILED", "CANCELLED"} or type(stamp) is not int:
                return
            attempt = result.get("strategic_target_started_ns", stamp)
            if type(attempt) is not int or attempt < 0:
                return
            if (previous is not None and previous.last_attempt_ns == attempt
                    and previous.attempt_outcome == outcome):
                return
            visit = stamp if outcome == "COMPLETED" else previous.last_visit_ns if previous else None
            self._coverage[key] = SpatialCoverage(map_id, target, location.frame_id, obs.clock_epoch,
                scope.runtime_pid, generation, scope.map_revision, obs.sequence, obs.revision,
                visit, obs.measurement_time_ns, obs.confidence, obs.source, obs.lineage,
                attempt, outcome, stamp + 30_000_000_000 if outcome == "FAILED" else None,
                state.behavior_id, state.command_id)
            self._coverage.move_to_end(key)
            self._bound_coverage()
            self._revision += 1

    @property
    def revision(self):
        with self._lock:
            return self._revision

    @property
    def persistent_map(self):
        with self._lock:
            value = self._context.get("persistent_map") if self._context else None
            return dict(value) if value is not None else None

    def context_snapshot(self):
        """Completed localization provenance, retaining its original status time."""
        with self._lock:
            if self._context is None:
                return None
            context = dict(self._context)
            context["frame_ids"] = list(context["frame_ids"])
            for name in ("local_pose", "global_pose", "persistent_map"):
                if isinstance(context.get(name), Mapping):
                    context[name] = dict(context[name])
            return context

    def qualify_run_origin(self, origin):
        """Qualify a runtime-bound local or SLAM-frame GoalOrigin.

        A running mapping session is allowed. A global origin requires its
        localized SLAM identity; it is never a restartable saved-map place.
        """
        import math
        context = self.context_snapshot() or {}
        stamp = context.get("status_time_ns")
        global_origin = origin.frame_id == "R2B4_BOOT_ROBOT_MAP"
        pose = context.get("global_pose" if global_origin else "local_pose") or {}
        if (type(stamp) is not int or not 0 <= self.clock_ns()-stamp < _CONTEXT_MAX_AGE_NS
                or context.get("local_geometry_usable") is not True
                or context.get("runtime_pid") != origin.runtime_pid
                or context.get("localization_generation") != origin.localization_generation
                or origin.frame_id not in {"R2B4_ODOM_LOCAL", "R2B4_BOOT_ROBOT_MAP"}
                or pose.get("frame_id") != origin.frame_id
                or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
                       for k in ("x_m", "y_m", "yaw_rad"))):
            raise RuntimeError("HOME_ORIGIN_CONTEXT_UNQUALIFIED")
        persistent = context.get("persistent_map")
        if global_origin and (not persistent or persistent.get("localized") is not True
                or persistent.get("map_id") != origin.map_id
                or persistent.get("map_revision") != origin.map_revision
                or persistent.get("bridge_generation") != origin.slam_generation):
            raise RuntimeError("HOME_ORIGIN_MAP_CONTEXT_UNQUALIFIED")
        return {"scope": "RUN_MAP" if global_origin else "RUN_ODOMETRY", "clock_epoch": context["clock_epoch"],
                "runtime_pid": context["runtime_pid"], "localization_generation": context["localization_generation"],
                "frame_id": origin.frame_id, "persistent_map": persistent,
                "context_time_ns": stamp, "motion_authority": False}

    def _retention_status(self):
        result = {group: {**limits, "fact_count": 0, "bytes_used": 0,
                          "facts_evicted": self._retention_evicted[group],
                          "observations_rejected": self._retention_rejected[group]}
                  for group, limits in self._retention_limits.items()}
        for key, entry in self._facts.items():
            pool = result[retention_class(entry[0].domain)]
            pool["fact_count"] += 1
            pool["bytes_used"] += self._sizes[key]
        for pool in result.values():
            pool["saturated"] = pool["fact_count"] >= pool["max_facts"] or pool["bytes_used"] >= pool["max_bytes"]
        return result

    def completed_status(self, status: Mapping[str, object], *, runtime_pid: object = None,
                         slam_status: Mapping[str, object] | None = None):
        """Track completed L3/L4 context; status time is never a new measurement."""
        now, stamp, tick = self.clock_ns(), status.get("monotonic_ns"), status.get("tick_id")
        if (type(stamp) is not int or not 0 <= now - stamp < _CONTEXT_MAX_AGE_NS
                or type(tick) is not int or tick < 0 or type(runtime_pid) is not int or runtime_pid <= 0):
            return
        estimate, local = status.get("estimate"), status.get("world")
        if not isinstance(estimate, Mapping):
            return
        # Full Nav2 owns geometry and omits the native Python L4 world.
        # Localization context comes from L3; persistent map identity below
        # comes only from the supervised SLAM owner, never a fabricated L4.
        if not isinstance(local, Mapping):
            local = {}
        frames = {item.get("frame_id") for item in (estimate, local,
                  estimate.get("local_pose"), estimate.get("global_pose")) if isinstance(item, Mapping)}
        frames = tuple(sorted(frame for frame in frames if isinstance(frame, str) and 0 < len(frame) <= 256))
        if not frames:
            return
        quality = estimate.get("localization_quality")
        generation = quality.get("generation") if isinstance(quality, Mapping) else None
        if type(generation) is not int or generation < 0:
            generation = None
        map_revision = local.get("map_revision")
        if not (type(map_revision) is int and map_revision >= 0
                or isinstance(map_revision, str) and 0 < len(map_revision) <= 256):
            map_revision = None
        context = {"runtime_pid": runtime_pid, "frame_ids": frames,
                   "localization_generation": generation, "map_revision": map_revision,
                   "status_time_ns": stamp, "tick_id": tick, "clock_epoch": self.world.clock_epoch}
        context["local_geometry_usable"] = (isinstance(quality, Mapping)
            and quality.get("local_translation") == "GOOD" and quality.get("heading") == "GOOD"
            and quality.get("local_pose_continuous") is True and quality.get("pose_discontinuity") is False)
        context["global_position_usable"] = isinstance(quality, Mapping) and quality.get("global_position") == "GOOD"
        context["transform_revision"] = estimate.get("transform_revision")
        context["global_pose"] = dict(estimate["global_pose"]) if isinstance(estimate.get("global_pose"), Mapping) else None
        context["local_pose"] = dict(estimate["local_pose"]) if isinstance(estimate.get("local_pose"), Mapping) else None
        context["persistent_map"] = None
        bridge = slam_status.get("bridge") if isinstance(slam_status, Mapping) else None
        if isinstance(bridge, Mapping):
            observed, started = bridge.get("observed_monotonic_ns"), bridge.get("bridge_generation")
            accepted = quality.get("global_fix_last_accepted_ns") if isinstance(quality, Mapping) else None
            map_id, revision = bridge.get("map_id"), bridge.get("map_revision")
            # Join owned ROS evidence to this runtime's completed odometry and
            # L3 accepted fix. Lifecycle ACTIVE or a restored file is insufficient.
            # The odometry sender is the peripheral owner, not the Motion Core
            # process. L3 already admits the SLAM session/bridge and odom epoch;
            # compare their generation, never these unrelated process IDs.
            if (slam_status.get("running") is True and bridge.get("state") == "ACTIVE"
                    and (not bridge.get("global_localization", {}).get("enabled")
                         or bridge["global_localization"].get("state") == "READY")
                    and bridge.get("pid") == slam_status.get("children", {}).get("bridge")
                    and type(observed) is int and 0 <= now - observed < _CONTEXT_MAX_AGE_NS
                    and type(started) is int and type(accepted) is int and started <= accepted <= stamp
                    and bridge.get("generation") == generation
                    and bridge.get("map_messages", 0) > 0
                    and isinstance(map_id, str) and map_id.startswith("slam:") and len(map_id) == 37
                    and (revision is None or isinstance(revision, str) and len(revision) == 64)):
                context["persistent_map"] = {"map_id": map_id, "map_revision": revision,
                    "mode": bridge.get("slam_mode"), "bridge_generation": started,
                    "odometry_epoch": {"bridge_generation": started,
                        "source_session_id": bridge.get("session_id"),
                        "source_pid": bridge.get("odometry_source_pid"), "odom_generation": generation},
                    "localized": context["local_geometry_usable"] and context["global_position_usable"]}
        with self._lock:
            if runtime_pid in self._retired_runtimes:
                return
            previous = self._context
            if previous is not None:
                if previous["runtime_pid"] == runtime_pid and (stamp < previous["status_time_ns"] or tick < previous["tick_id"]):
                    return
                if previous["runtime_pid"] != runtime_pid:
                    self._retired_runtimes.add(previous["runtime_pid"])
                    # Host memory is bounded independently of process churn.
                    if len(self._retired_runtimes) > 128:
                        self._retired_runtimes.pop()
            identity = (runtime_pid, frames, generation, map_revision, context["persistent_map"])
            old_identity = None if previous is None else (previous["runtime_pid"], previous["frame_ids"],
                                                          previous["localization_generation"], previous["map_revision"], previous["persistent_map"])
            self._context = context
            lost_local_geometry = (previous is not None and previous["local_geometry_usable"]
                                   and not context["local_geometry_usable"])
            lost_global_position = (previous is not None and previous["global_position_usable"]
                                    and not context["global_position_usable"])
            if lost_global_position:
                # Losing global alignment does not invalidate local odometry.
                # A later GOOD status cannot revalidate an earlier global sample.
                self._global_context_boundary_ns = stamp
            if identity != old_identity or lost_local_geometry or lost_global_position:
                self._revision += 1
                if old_identity is None or identity[:3] != old_identity[:3] or lost_local_geometry:
                    self._continuity += 1
                    # A newly published old measurement cannot establish new
                    # frame knowledge after an observed continuity change.
                    if old_identity is not None:
                        self._context_boundary_ns = stamp

    def sync_world(self):
        """Index accepted Public World evidence without renewing its timestamps."""
        snapshot = self.world.snapshot()
        with self._lock:
            if snapshot.revision == self._source_revision:
                return
            self._source_revision = snapshot.revision
            previous_sources = self._source_fact_revisions
            # The World snapshot can contain more facts than this derived
            # index. Retention eviction must not make an unchanged accepted
            # source look new on every unrelated World update. Keep only the
            # current bounded source keys and their authoritative revisions.
            self._source_fact_revisions = {
                key: fact.world_revision for key, fact in snapshot.facts.items()
                if fact.domain in _SPATIAL_DOMAINS and key[0] != "robot"}
            # A cold/loaded snapshot is keyed by entity name. Apply accepted
            # revisions in source order so retention keeps the newest facts.
            for key, fact in sorted(snapshot.facts.items(), key=lambda item: item[1].world_revision):
                if fact.domain not in _SPATIAL_DOMAINS or key[0] == "robot":
                    continue
                if previous_sources.get(key) == fact.world_revision:
                    continue
                previous = self._facts.get(key)
                if previous is not None and previous[0].observation == fact.observation and previous[0].conflicts == fact.conflicts:
                    continue
                binding = None
                scope = fact.observation.validity_scope
                if self._context is not None and scope is not None and scope.runtime_pid == self._context["runtime_pid"]:
                    binding = self._context["localization_generation"]
                if isinstance(fact.value, Mapping) and fact.value.get("kind") == "visited_area":
                    # This completed L3/L4 projection already has an explicit
                    # generation; delayed observations cannot borrow a new one.
                    declared = fact.value.get("localization_generation")
                    binding = declared if type(declared) is int and declared >= 0 else None
                entry = (fact, binding, self._continuity, True)
                size = len(json.dumps(self._entry_json(key, entry), allow_nan=False, separators=(",", ":")).encode()) + 512
                group = retention_class(fact.domain)
                limits = self._retention_limits[group]
                if size > limits["max_bytes"]:
                    self._retention_rejected[group] += 1
                    continue
                own_keys = [candidate for candidate, stored in self._facts.items()
                            if retention_class(stored[0].domain) == group]
                count = len(self._facts) + int(previous is None)
                total = self._bytes - self._sizes.get(key, 0) + size
                own_count = len(own_keys) + int(previous is None)
                own_bytes = sum(self._sizes[candidate] for candidate in own_keys) - self._sizes.get(key, 0) + size
                removed_keys = []
                for candidate in own_keys:
                    if (count <= self.max_facts and total <= self.max_bytes
                            and own_count <= limits["max_facts"] and own_bytes <= limits["max_bytes"]):
                        break
                    if candidate != key:
                        removed_keys.append(candidate)
                        count -= 1
                        own_count -= 1
                        total -= self._sizes[candidate]
                        own_bytes -= self._sizes[candidate]
                if (count > self.max_facts or total > self.max_bytes
                        or own_count > limits["max_facts"] or own_bytes > limits["max_bytes"]):
                    self._retention_rejected[group] += 1
                    continue
                if previous is not None:
                    self._bytes -= self._sizes.pop(key)
                    del self._facts[key]
                for removed in removed_keys:
                    del self._facts[removed]
                    self._bytes -= self._sizes.pop(removed)
                    self._facts_evicted += 1
                    self._retention_evicted[group] += 1
                self._facts[key], self._sizes[key] = entry, size
                self._bytes += size
                self._remember_coverage(fact)
                self._revision += 1

    def completed_person_state(self, person_state):
        """Independent person scope; motion-runtime state cannot renew it."""
        with self._lock:
            self._person_state = person_state

    def completed_object_state(self, object_state):
        with self._lock:
            self._object_state = object_state

    def _qualified(self, entry, now):
        fact, generation, continuity, validated = entry
        observation = fact.observation
        age = now - observation.measurement_time_ns if observation.clock_epoch == self.world.clock_epoch else None
        policy = self.world.policies.get(observation.domain)
        scope = observation.validity_scope
        if scope is not None and scope.map_id is not None:
            context = self._context
            persistent = context.get("persistent_map") if context is not None else None
            if (not persistent or not persistent["localized"]
                    or not 0 <= now - context["status_time_ns"] < _CONTEXT_MAX_AGE_NS
                    or persistent["map_id"] != scope.map_id):
                return replace(fact, state=KnowledgeState.STALE, freshness="MAP_LOCALIZATION_REQUIRED", age_ns=age)
            if fact.domain == "object_landmark" and fact.value.get("navigation_scope") == "RUN_MAP":
                current = self.world.read(fact.entity_id, fact.attribute, now_ns=now)
                if (scope.frame_id != "R2B4_BOOT_ROBOT_MAP" or scope.runtime_pid != context["runtime_pid"]
                        or scope.map_revision is not None or persistent["map_revision"] is not None
                        or persistent["mode"] != "mapping" or not validated
                        or observation.clock_epoch != self.world.clock_epoch
                        or fact.value.get("odometry_epoch") != persistent["odometry_epoch"]
                        or generation != context["localization_generation"] or continuity != self._continuity
                        or self._global_context_boundary_ns is not None
                           and observation.measurement_time_ns <= self._global_context_boundary_ns
                        or current.observation != observation):
                    return replace(fact, state=KnowledgeState.STALE, freshness="RUN_MAP_SCOPE_MISMATCH", age_ns=age)
                if fact.value.get("state") != "STATIONARY":
                    return replace(current, state=KnowledgeState.STALE, freshness="OBJECT_MOVING", age_ns=age)
                return current
            # Fixed places and last-known stationary object knowledge can
            # outlive a session. Live object/person measurements keep their TTL.
            if (fact.domain == "room_topology" and observation.source in {"place_teaching:HUMAN", "place_memory:AUTONOMOUS"}
                    or fact.domain == "object_landmark" and observation.source == "object_memory"):
                current = self.world.read(fact.entity_id, fact.attribute, now_ns=now)
                if (scope.frame_id != "R2B4_BOOT_ROBOT_MAP" or scope.runtime_pid is not None
                        or persistent["mode"] != "localization"
                        or scope.map_revision != persistent["map_revision"]
                        or current.observation != observation):
                    return replace(fact, state=KnowledgeState.STALE, freshness="MAP_REVISION_MISMATCH", age_ns=age)
                if fact.domain == "object_landmark" and fact.value.get("state") != "STATIONARY":
                    return replace(current, state=KnowledgeState.STALE, freshness="OBJECT_MOVING", age_ns=age)
                state = (KnowledgeState.CONFLICTING if current.conflicts else KnowledgeState.KNOWN
                         if observation.confidence >= policy.known_confidence else KnowledgeState.LIKELY)
                return replace(current, state=state, freshness="FRESH", age_ns=age)
        enduring = policy is not None and policy.max_age_ns is None and observation.validity_scope is None
        if age is None and not enduring:
            return replace(fact, state=KnowledgeState.STALE, freshness="CLOCK_MISMATCH", age_ns=None)
        if not validated and not enduring:
            return replace(fact, state=KnowledgeState.STALE, freshness="RESTORED_UNVALIDATED", age_ns=age)
        if policy is None or age is not None and (age < 0 or now < observation.observation_time_ns):
            return replace(fact, state=KnowledgeState.UNKNOWN, freshness="NOT_YET_OBSERVED", age_ns=age)
        if policy.max_age_ns is not None and age > policy.max_age_ns:
            return replace(fact, state=KnowledgeState.STALE, freshness="STALE", age_ns=age)
        if fact.domain == "object_position" and isinstance(fact.value, Mapping) and fact.value.get("tracker_generation"):
            value, state = fact.value, self._object_state
            measured = state.get("observed_monotonic_ns") if isinstance(state, Mapping) else None
            valid = (isinstance(state, Mapping) and state.get("running") is True and not state.get("error")
                and type(measured) is int and 0 <= now-measured < _CONTEXT_MAX_AGE_NS
                and state.get("tracker_generation") == value.get("tracker_generation")
                and state.get("vision_generation") == value.get("vision_generation")
                and state.get("odometry_epoch") == value.get("odometry_epoch")
                and type(value.get("expires_ns")) is int and now < value["expires_ns"])
            if not valid:
                return replace(fact, state=KnowledgeState.STALE, freshness="OBJECT_SOURCE_UNAVAILABLE", age_ns=age)
            return replace(fact, age_ns=age)
        if fact.domain == "person_position" and isinstance(fact.value, Mapping) and fact.value.get("tracker_generation"):
            from .person_identity import _context, _fresh_tracks, _source_values
            try:
                context, stamp, _, tracks = _context(self._person_state, now)
                visible = _fresh_tracks(tracks, stamp, now, 350_000_000, context[0])
                track = visible.get(fact.value.get("target_track_id", fact.value.get("track_id")))
                if (track is None or any(fact.value.get(key) != value
                        for key, value in _source_values(context).items())
                        or observation.measurement_time_ns != track["measurement_monotonic_ns"]
                        or fact.value.get("expires_ns") != track["prediction_valid_until_ns"]):
                    raise ValueError("person source changed")
            except ValueError:
                return replace(fact, state=KnowledgeState.STALE, freshness="PERSON_SOURCE_UNAVAILABLE", age_ns=age)
            current = self.world.read(fact.entity_id, fact.attribute, now_ns=now)
            if current.observation != observation or current.conflicts != fact.conflicts:
                return replace(fact, state=KnowledgeState.STALE, freshness="SOURCE_UNAVAILABLE", age_ns=age)
            return replace(current, age_ns=age)
        scope = observation.validity_scope
        location = fact.location
        coordinates = location is not None and location.x_m is not None
        if coordinates or scope is not None:
            context = self._context
            if context is None or not 0 <= now - context["status_time_ns"] < _CONTEXT_MAX_AGE_NS:
                return replace(fact, state=KnowledgeState.STALE, freshness="CONTEXT_STALE", age_ns=age)
            if coordinates and (generation is None or context["localization_generation"] is None):
                return replace(fact, state=KnowledgeState.STALE,
                               freshness="LOCALIZATION_GENERATION_UNAVAILABLE", age_ns=age)
            if isinstance(fact.value, Mapping) and fact.value.get("kind") == "visited_area":
                if (not coordinates or not context["local_geometry_usable"]
                        or location.frame_id != "R2B4_ODOM_LOCAL" and (
                            not context["global_position_usable"]
                            or fact.value.get("transform_revision") != context["transform_revision"])):
                    return replace(fact, state=KnowledgeState.STALE, freshness="LOCALIZATION_UNUSABLE", age_ns=age)
                if (location.frame_id != "R2B4_ODOM_LOCAL" and self._global_context_boundary_ns is not None
                        and observation.measurement_time_ns <= self._global_context_boundary_ns):
                    return replace(fact, state=KnowledgeState.STALE,
                                   freshness="GLOBAL_REVALIDATION_REQUIRED", age_ns=age)
            if (scope is None or scope.runtime_pid != context["runtime_pid"]
                    or scope.frame_id not in context["frame_ids"]
                    or generation != context["localization_generation"]
                    or continuity != self._continuity
                    or scope.map_revision is not None and scope.map_revision != context["map_revision"]):
                return replace(fact, state=KnowledgeState.STALE, freshness="SCOPE_MISMATCH", age_ns=age)
            if (coordinates and self._context_boundary_ns is not None
                    and observation.measurement_time_ns < self._context_boundary_ns):
                return replace(fact, state=KnowledgeState.STALE,
                               freshness="MEASUREMENT_BEFORE_CONTEXT_CHANGE", age_ns=age)
        current = self.world.read(fact.entity_id, fact.attribute, now_ns=now)
        if current.observation != observation or current.conflicts != fact.conflicts:
            return replace(fact, state=KnowledgeState.STALE, freshness="SOURCE_UNAVAILABLE", age_ns=age)
        state = current.state
        return replace(fact, state=state, freshness=current.freshness, age_ns=age)

    def teach_place(self, *, entity_id, name, request_id):
        """Bind a human-named fixed place to the currently localized saved map."""
        return self._store_place(entity_id=entity_id, name=name, request_id=request_id, source="place_teaching:HUMAN")

    def remember_place(self, *, entity_id, name, request_id):
        """Record an autonomous anchor through the same map/pose owner."""
        return self._store_place(entity_id=entity_id, name=name, request_id=request_id, source="place_memory:AUTONOMOUS")

    def _store_place(self, *, entity_id, name, request_id, source):
        entity_id, name, request_id = (_text(entity_id, "entity_id"), _text(name, "name", 96),
                                       _text(request_id, "request_id"))
        with self._lock:
            now = self.clock_ns()
            context = self._context
            persistent = context.get("persistent_map") if context is not None else None
            if (not persistent or not persistent["localized"] or persistent["mode"] != "localization"
                    or persistent["map_revision"] is None
                    or not 0 <= now - context["status_time_ns"] < _CONTEXT_MAX_AGE_NS):
                raise ValueError("PLACE_TEACHING_REQUIRES_LOCALIZED_SAVED_MAP")
            pose = context.get("global_pose")
            if not isinstance(pose, Mapping) or pose.get("frame_id") != "R2B4_BOOT_ROBOT_MAP":
                raise ValueError("PLACE_TEACHING_GLOBAL_POSE_UNAVAILABLE")
            # A retried human request must not move an already taught place.
            observations = [fact.observation for fact in self.world.snapshot().facts.values()]
            observations.extend(event.observation for event in self.world.history() if event.accepted)
            for observation in observations:
                if (observation is not None and observation.source == source
                        and isinstance(observation.value, Mapping)
                        and observation.value.get("request_id") == request_id):
                    if (observation.entity_id != entity_id or observation.value.get("name") != name
                            or observation.value.get("map_id") != persistent["map_id"]
                            or observation.value.get("map_revision") != persistent["map_revision"]):
                        raise ValueError("PLACE_TEACHING_REQUEST_CONFLICT")
                    return {"status": "TAUGHT", "entity_id": entity_id, "duplicate": True,
                            "map_id": persistent["map_id"], "motion_authority": False}
            value = {"name": name, "request_id": request_id, "map_id": persistent["map_id"],
                     "map_revision": persistent["map_revision"], "frame_id": pose["frame_id"],
                     "x_m": pose["x_m"], "y_m": pose["y_m"], "yaw_rad": pose["yaw_rad"],
                     "motion_authority": False}
            event = self.world.observe(entity_id, "location", value, domain="room_topology",
                measurement_time_ns=context["status_time_ns"], confidence=1, source=source,
                lineage=(f"request:{source}:{request_id}", f"map:{persistent['map_id']}:{persistent['map_revision']}",
                         f"runtime:{context['runtime_pid']}:tick:{context['tick_id']}"),
                validity_scope=ValidityScope(frame_id=pose["frame_id"], map_id=persistent["map_id"],
                                             map_revision=persistent["map_revision"]))
            if not event.accepted:
                raise ValueError("PLACE_TEACHING_REJECTED:" + event.reason)
            self.sync_world()
            return {"status": "TAUGHT", "entity_id": entity_id, **value, "duplicate": False}

    @staticmethod
    def _relations(fact):
        value = fact.value
        if not isinstance(value, Mapping):
            return ()
        relations = []
        location = fact.location
        if location is not None and location.place_id is not None:
            relations.append(SpatialRelation(fact.entity_id, location.place_id, "located_in", fact))
        if fact.domain == "room_topology":
            for attribute in ("connected_to", "neighbors"):
                targets = value.get(attribute, ())
                if isinstance(targets, str):
                    targets = (targets,)
                if isinstance(targets, (list, tuple)):
                    for target in targets[:64]:
                        if isinstance(target, str) and 0 < len(target) <= 256:
                            relations.append(SpatialRelation(fact.entity_id, target, "connected_to", fact))
        return tuple(relations)

    def query(self, query: SpatialQuery):
        if not isinstance(query, SpatialQuery):
            raise TypeError("spatial query must be a SpatialQuery")
        self.sync_world()
        now = self.clock_ns()
        with self._lock:
            if query.kind == "coverage":
                selected = tuple(item for item in self._coverage.values()
                                 if query.entity_id in (None, item.entity_id, item.map_id))
                if query.require_current:
                    selected = ()
                return SpatialQueryResult(self._revision, now, self.world.clock_epoch, query,
                    truncated=len(selected) > query.limit, facts_evicted=self._facts_evicted,
                    coverage=selected[:query.limit])
            grouped, relations = {}, []
            for key in sorted(self._facts):
                if query.entity_id is not None and key[0] != query.entity_id:
                    continue
                fact = self._qualified(self._facts[key], now)
                if query.require_current and (fact.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY} or fact.freshness != "FRESH"):
                    continue
                grouped.setdefault(key[0], []).append(fact)
                relations.extend(self._relations(fact))
            entities = []
            for entity, facts in grouped.items():
                domains = {fact.domain for fact in facts}
                kind = "place" if "room_topology" in domains else "person" if "person_position" in domains or "person_identity" in domains else "object" if domains & {"object_position", "object_identity", "object_landmark"} else "spatial_entity"
                if kind == "spatial_entity" and any(isinstance(fact.value, Mapping)
                        and fact.value.get("kind") == "visited_area" for fact in facts):
                    kind = "geometric_area"
                entities.append(SpatialEntity(entity, kind, tuple(facts)))
            selected = entities if query.kind == "entities" else relations
            return SpatialQueryResult(self._revision, now, self.world.clock_epoch, query,
                                      tuple(entities[:query.limit]) if query.kind == "entities" else (),
                                      tuple(relations[:query.limit]) if query.kind == "relations" else (),
                                      len(selected) > query.limit, self._facts_evicted)

    def snapshot(self):
        self.sync_world()
        with self._lock:
            result = self.query(SpatialQuery(limit=64)).to_jsonable()
            context = self.context_snapshot()
            result.update(active_context=context, fact_count=len(self._facts),
                          source_world_revision=self._source_revision,
                          retention=self._retention_status(),
                          coverage_count=len(self._coverage),
                          motion_authority=False)
            return result

    @staticmethod
    def _entry_json(key, entry):
        fact, generation, continuity, _ = entry
        return {"fact": fact.to_jsonable(), "localization_generation": generation,
                "context_revision": continuity}

    def export_state(self):
        self.sync_world()
        with self._lock:
            return {"schema": SPATIAL_STATE_SCHEMA, "revision": self._revision,
                    "facts_evicted": self._facts_evicted,
                    "retention": self._retention_status(),
                    "coverage": [item.to_jsonable() for item in self._coverage.values()],
                    "facts": [self._entry_json(key, entry) for key, entry in self._facts.items()]}

    def restore(self, value):
        """Restore memory atomically; a saved context never becomes current."""
        if (not isinstance(value, Mapping) or value.get("schema") != SPATIAL_STATE_SCHEMA
                or not isinstance(value.get("facts"), (list, tuple)) or len(value["facts"]) > self.max_facts
                or type(value.get("revision")) is not int or value["revision"] < 0
                or type(value.get("facts_evicted")) is not int or value["facts_evicted"] < 0):
            raise ValueError("invalid spatial state")
        facts, sizes, total = OrderedDict(), {}, 0
        coverage = OrderedDict()
        raw_coverage = value.get("coverage", [])
        if (not isinstance(raw_coverage, (list, tuple)) or len(raw_coverage) > 128
                or len(json.dumps(raw_coverage, separators=(",", ":")).encode()) > 128 * 1024):
            raise ValueError("saved spatial history exceeded its bound")
        for raw in raw_coverage:
            item = SpatialCoverage.from_jsonable(raw)
            key = (item.map_id, item.entity_id)
            if key in coverage:
                raise ValueError("duplicate spatial coverage")
            coverage[key] = item
        raw_retention = value.get("retention", {})
        if not isinstance(raw_retention, Mapping) or set(raw_retention) - set(self._retention_limits):
            raise ValueError("invalid saved spatial retention")
        evicted, rejected = {}, {}
        for group in self._retention_limits:
            raw = raw_retention.get(group, {})
            if not isinstance(raw, Mapping):
                raise ValueError("invalid saved spatial retention")
            evicted[group], rejected[group] = raw.get("facts_evicted", 0), raw.get("observations_rejected", 0)
            if any(type(counter) is not int or counter < 0 for counter in (evicted[group], rejected[group])):
                raise ValueError("invalid saved spatial retention counters")
        for item in value["facts"]:
            fact = WorldFact.from_jsonable(item["fact"])
            generation = item.get("localization_generation")
            continuity = item.get("context_revision", 0)
            if generation is not None and (type(generation) is not int or generation < 0):
                raise ValueError("invalid saved spatial generation")
            if type(continuity) is not int or continuity < 0:
                raise ValueError("invalid saved spatial context revision")
            key = (fact.entity_id, fact.attribute)
            if fact.domain not in _SPATIAL_DOMAINS or fact.observation is None or key in facts:
                raise ValueError("invalid saved spatial evidence")
            entry = (fact, generation, continuity, False)
            size = len(json.dumps(self._entry_json(key, entry), allow_nan=False, separators=(",", ":")).encode()) + 512
            total += size
            if total > self.max_bytes:
                raise ValueError("saved spatial evidence exceeded its bound")
            facts[key], sizes[key] = entry, size
        with self._lock:
            self._facts, self._sizes, self._bytes = facts, sizes, total
            self._coverage = coverage
            self._revision, self._facts_evicted = value["revision"], value["facts_evicted"]
            self._retention_evicted, self._retention_rejected = evicted, rejected
            self._source_revision, self._context = -1, None
            self._source_fact_revisions = {}
            self._continuity = 0
            self._context_boundary_ns = None
            self._global_context_boundary_ns = None
            self._retired_runtimes.clear()


__all__ = ["SpatialService", "SpatialQuery", "SpatialQueryResult", "SpatialEntity", "SpatialRelation"]


def spatial_opportunities(spatial, context, now):
    """Close a small decision input from the spatial owner's qualified view."""
    result = {"places": [], "objects": [], "object_landmarks": [],
              "revision": spatial.get("revision"), "qualified": False}
    if not spatial.get("truncated"):
        for entity in spatial.get("entities", ()):
            for fact in entity.get("facts", ()):
                value = fact.get("value") or {}
                if (fact.get("domain") == "object_landmark" and fact.get("source") == "object_memory"
                        and fact.get("freshness") == "FRESH" and fact.get("state") in {"KNOWN", "LIKELY"}
                        and not fact.get("conflicts") and value.get("state") == "STATIONARY"):
                    result["object_landmarks"].append(dict(value, entity_id=entity["entity_id"],
                        clock_epoch=fact.get("clock_epoch"),
                        validity_scope=fact.get("validity_scope"), measurement_time_ns=fact.get("measurement_time_ns")))
    context = context or {}
    persistent, pose = context.get("persistent_map") or {}, context.get("global_pose") or {}
    stamp = context.get("status_time_ns")
    current_map = (type(stamp) is int and 0 <= now-stamp < 500_000_000
                   and persistent.get("localized") is True
                   and pose.get("frame_id") == "R2B4_BOOT_ROBOT_MAP"
                   and all(type(pose.get(k)) in (int, float) and math.isfinite(pose[k]) for k in ("x_m", "y_m")))
    result["object_context"] = dict(runtime_pid=context.get("runtime_pid"), clock_epoch=spatial.get("clock_epoch"),
        persistent_map=persistent, current=current_map, complete=not spatial.get("truncated", False))
    local = context.get("local_pose") or {}
    if (not spatial.get("truncated") and type(stamp) is int and 0 <= now-stamp < 500_000_000
            and context.get("local_geometry_usable") is True and local.get("frame_id") == "R2B4_ODOM_LOCAL"
            and all(type(local.get(k)) in (int, float) and math.isfinite(local[k]) for k in ("x_m", "y_m"))):
        for entity in spatial.get("entities", ()):
            for fact in entity.get("facts", ()):
                value = fact.get("value") or {}
                point = value.get("tracking_position_odom_m")
                if (fact.get("domain") != "object_position" or fact.get("freshness") != "FRESH"
                        or fact.get("state") not in {"KNOWN", "LIKELY"} or fact.get("conflicts") or value.get("label") == "person"
                        or not value.get("tracker_generation") or not value.get("vision_generation")
                        or (value.get("odometry_epoch") or {}).get("odom_generation") != context.get("localization_generation")
                        or not isinstance(point, (list, tuple)) or len(point) != 2
                        or any(type(v) not in (int, float) or not math.isfinite(v) for v in point)
                        or type(value.get("expires_ns")) is not int or now >= value["expires_ns"]):
                    continue
                result["objects"].append(dict(entity_id=entity["entity_id"], kind="live", label=value.get("label"),
                    track_id=value.get("track_id"), tracker_generation=value["tracker_generation"],
                    vision_generation=value["vision_generation"], odometry_epoch=value["odometry_epoch"],
                    world_revision=fact.get("world_revision"), measurement_time_ns=fact.get("measurement_time_ns"),
                    x_m=point[0], y_m=point[1], distance_m=math.hypot(point[0]-local["x_m"], point[1]-local["y_m"]),
                    map_id=None, map_revision=None))
    # These landmarks already passed SpatialService's map/session/continuity
    # qualification. A camera track is optional evidence, never their identity.
    # Keep the saved-place `qualified` flag restricted to localization mode.
    if current_map and not spatial.get("truncated"):
        for value in result["object_landmarks"]:
            scope = value.get("validity_scope") or {}
            run_map = value.get("navigation_scope") == "RUN_MAP"
            if (scope.get("frame_id") != "R2B4_BOOT_ROBOT_MAP"
                    or scope.get("map_id") != persistent.get("map_id")
                    or scope.get("map_revision") != persistent.get("map_revision")
                    or persistent.get("mode") != ("mapping" if run_map else "localization")
                    or run_map and (scope.get("runtime_pid") != context.get("runtime_pid")
                        or value.get("clock_epoch") != spatial.get("clock_epoch")
                        or value.get("odometry_epoch") != persistent.get("odometry_epoch"))
                    or not run_map and (scope.get("map_revision") is None or scope.get("runtime_pid") is not None)):
                continue
            result["objects"].append(dict(value, kind="last_known",
                distance_m=math.hypot(value["x_m"]-pose["x_m"], value["y_m"]-pose["y_m"]),
                map_id=scope["map_id"], map_revision=scope["map_revision"]))
    if (spatial.get("truncated") or persistent.get("localized") is not True
            or persistent.get("mode") != "localization" or type(stamp) is not int
            or not 0 <= now-stamp < 500_000_000
            or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k]) for k in ("x_m", "y_m"))):
        return result
    result["qualified"] = True
    for entity in spatial.get("entities", ()):
        for fact in entity.get("facts", ()):
            scope, value = fact.get("validity_scope") or {}, fact.get("value") or {}
            if (fact.get("freshness") != "FRESH" or fact.get("state") != "KNOWN" or fact.get("conflicts")
                    or scope.get("map_id") != persistent.get("map_id")
                    or scope.get("map_revision") != persistent.get("map_revision")
                    or scope.get("frame_id") != "R2B4_BOOT_ROBOT_MAP"
                    or any(type(value.get(k)) not in (int, float) or not math.isfinite(value[k]) for k in ("x_m", "y_m"))):
                continue
            domain = fact.get("domain")
            if domain == "room_topology" and fact.get("source") in {"place_teaching:HUMAN", "place_memory:AUTONOMOUS"}:
                bucket = "places"
            else:
                continue
            result[bucket].append({"entity_id": entity["entity_id"], "label": value.get("label"),
                "kind": "last_known" if domain == "object_landmark" else "place",
                "track_id": value.get("track_id"), "world_revision": fact.get("world_revision"),
                "measurement_time_ns": fact.get("measurement_time_ns"),
                "x_m": value["x_m"], "y_m": value["y_m"],
                "distance_m": math.hypot(value["x_m"]-pose["x_m"], value["y_m"]-pose["y_m"]),
                "map_id": scope["map_id"], "map_revision": scope["map_revision"]})
    return result


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
