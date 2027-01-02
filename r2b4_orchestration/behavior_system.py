"""Small host behavior lifecycle above the public RobotInterface.

Local geometry, target tracking, recovery, safety and motor realization remain
V3 responsibilities. Programs are ordinary trusted Python with an injected
public interface, rather than a behavior DSL or a second motion controller.
Each host step observes one completed status snapshot; there is no polling loop
or scheduler here. The resident host caller supplies the cadence.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from enum import Enum
from types import MappingProxyType
from typing import Protocol

from r2b4_orchestration.world_model import KnowledgeState, WorldQuery, WorldQueryResult
from r2b4_orchestration.spatial_service import SpatialQuery, SpatialQueryResult
from v3.resident_status import navigation_is_holding


BEHAVIOR_SCHEMA = "R2B4_BEHAVIOR_STATE_V1"
BEHAVIOR_EVENT_SCHEMA = "R2B4_BEHAVIOR_EVENT_V1"


class RobotOperations(Protocol):
    def capabilities(self) -> Mapping[str, object]: ...
    def read(self, resource: str) -> object: ...
    def query(self, query: WorldQuery) -> WorldQueryResult: ...
    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult: ...
    def execute(self, action: str, **parameters: object) -> object: ...
    def stop(self) -> object: ...


class BehaviorLifecycle(str, Enum):
    IDLE = "IDLE"
    STARTING = "STARTING"
    ACTIVE = "ACTIVE"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"
    CANCELLED = "CANCELLED"


_RUNNING = frozenset({BehaviorLifecycle.STARTING, BehaviorLifecycle.ACTIVE})


def _parameters(raw: Mapping[str, object] | None) -> dict[str, object]:
    if raw is not None and not isinstance(raw, Mapping):
        raise ValueError("behavior parameters must be a bounded object")
    result = {}
    for key, value in (raw or {}).items():
        if not isinstance(key, str) or not key or len(key) > 96:
            raise ValueError("behavior parameter keys must be bounded strings")
        if isinstance(value, (tuple, list)):
            if len(value) > 32 or any(not isinstance(item, str) or len(item) > 256 for item in value):
                raise ValueError("behavior parameter sequences must contain bounded strings")
            value = tuple(value)
        elif isinstance(value, str):
            if len(value) > 256:
                raise ValueError("behavior string parameters must be bounded")
        elif isinstance(value, (int, float)) and not isinstance(value, bool):
            try:
                finite = math.isfinite(value)
            except OverflowError:
                finite = False
            if not finite:
                raise ValueError("behavior numeric parameters must be finite")
        elif value is not None and not isinstance(value, bool):
            raise ValueError("behavior parameters must be semantic scalars or string sequences")
        result[key] = value
        if len(result) > 64:
            raise ValueError("behavior parameter count exceeded its bound")
    return result


@dataclass(frozen=True, slots=True)
class BehaviorSnapshot:
    behavior_id: str | None = None
    name: str | None = None
    lifecycle: BehaviorLifecycle = BehaviorLifecycle.IDLE
    reason: str | None = None
    command_id: str | None = None
    mission_id: str | None = None
    started_ns: int | None = None
    deadline_ns: int | None = None
    measurement_time_ns: int | None = None
    observation_time_ns: int | None = None
    revision: int = 0
    parameters: tuple[tuple[str, object], ...] = ()
    goal_id: str | None = None
    subtask_id: str | None = None
    decision_id: str | None = None
    completion_on_duration: bool = False
    result: tuple[tuple[str, object], ...] = ()
    execution_started_ns: int | None = None
    requested_duration_ns: int | None = None

    def to_jsonable(self) -> dict[str, object]:
        return {
            "schema": BEHAVIOR_SCHEMA,
            "behavior_id": self.behavior_id,
            "name": self.name,
            "lifecycle": self.lifecycle.value,
            "reason": self.reason,
            "command_id": self.command_id,
            "mission_id": self.mission_id,
            "started_ns": self.started_ns,
            "deadline_ns": self.deadline_ns,
            "measurement_time_ns": self.measurement_time_ns,
            "observation_time_ns": self.observation_time_ns,
            "updated_ns": self.observation_time_ns,
            "revision": self.revision,
            "parameters": {key: list(value) if isinstance(value, tuple) else value
                           for key, value in self.parameters},
            "goal_id": self.goal_id,
            "subtask_id": self.subtask_id,
            "decision_id": self.decision_id,
            "completion_on_duration": self.completion_on_duration,
            "result": {key: list(value) if isinstance(value, tuple) else value
                       for key, value in self.result},
            "execution_started_ns": self.execution_started_ns,
            "requested_duration_ns": self.requested_duration_ns,
            "confidence": 1.0,
            "source": "host.behavior_system",
            "lineage": {"behavior_id": self.behavior_id, "command_id": self.command_id,
                        "mission_id": self.mission_id, "revision": self.revision,
                        "goal_id": self.goal_id, "subtask_id": self.subtask_id,
                        "decision_id": self.decision_id},
        }


@dataclass(frozen=True, slots=True)
class BehaviorWorldQueryReference:
    """Join an intent to its completed public input without copying fact values."""

    query: WorldQuery
    world_revision: int
    observation_time_ns: int
    clock_epoch: str
    fact_revisions: tuple[tuple[str, str, int], ...]
    event_sequences: tuple[int, ...]

    def to_jsonable(self) -> dict[str, object]:
        return {"query": self.query.to_jsonable(), "world_revision": self.world_revision,
                "observation_time_ns": self.observation_time_ns, "clock_epoch": self.clock_epoch,
                "fact_revisions": [list(item) for item in self.fact_revisions],
                "event_sequences": list(self.event_sequences)}


@dataclass(frozen=True, slots=True)
class BehaviorEvent:
    sequence: int
    kind: str
    state: BehaviorSnapshot
    action: str | None = None
    action_parameters: tuple[tuple[str, object], ...] = ()
    world_revision: int | None = None
    clock_epoch: str | None = None
    world_queries: tuple[BehaviorWorldQueryReference, ...] = ()
    action_command_id: str | None = None
    action_mission_id: str | None = None
    action_error: str | None = None

    def to_jsonable(self) -> dict[str, object]:
        return {"sequence": self.sequence, "kind": self.kind, **self.state.to_jsonable(),
                "action": self.action, "action_parameters": dict(self.action_parameters),
                "world_revision": self.world_revision, "clock_epoch": self.clock_epoch,
                "world_queries": [query.to_jsonable() for query in self.world_queries],
                "action_command_id": self.action_command_id,
                "action_mission_id": self.action_mission_id,
                "action_error": self.action_error,
                "schema": BEHAVIOR_EVENT_SCHEMA}


@dataclass(frozen=True, slots=True)
class BehaviorUpdate:
    """One program step's observable result, optionally a new public action."""

    lifecycle: BehaviorLifecycle
    reason: str | None = None
    command_id: str | None = None
    result: tuple[tuple[str, object], ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.lifecycle, BehaviorLifecycle) or self.lifecycle is BehaviorLifecycle.IDLE:
            raise ValueError("program update requires a canonical non-idle lifecycle")
        if self.command_id is not None and (not isinstance(self.command_id, str) or not self.command_id):
            raise ValueError("program command identity must be nonempty")
        raw = self.result if isinstance(self.result, Mapping) else dict(self.result)
        object.__setattr__(self, "result", tuple(sorted(_parameters(raw).items())))


class BehaviorProgram(Protocol):
    """Trusted programs must keep each callback bounded and use this port only."""

    def start(self, robot: RobotOperations, parameters: Mapping[str, object]) -> object: ...
    def step(self, robot: RobotOperations, state: BehaviorSnapshot,
             status: Mapping[str, object]) -> BehaviorUpdate | None: ...


class _MissionProgram:
    def __init__(self, action: str, mode: str) -> None:
        self.action, self.mode = action, mode

    def start(self, robot: RobotOperations, parameters: Mapping[str, object]) -> object:
        return robot.execute(self.action, **parameters)

    def step(self, robot: RobotOperations, state: BehaviorSnapshot,
             status: Mapping[str, object]) -> BehaviorUpdate | None:
        mission = status.get("mission")
        navigation = status.get("navigation")
        if not isinstance(mission, Mapping) or mission.get("mission_id") != state.mission_id:
            if state.lifecycle is BehaviorLifecycle.ACTIVE:
                return BehaviorUpdate(BehaviorLifecycle.CANCELLED, "MISSION_PREEMPTED")
            return None
        if mission.get("mode") != self.mode:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "MISSION_MODE_MISMATCH")
        lifecycle = mission.get("lifecycle")
        if lifecycle in {"COMPLETED", "FAILED", "CANCELLED"}:
            return BehaviorUpdate(BehaviorLifecycle(lifecycle), str(mission.get("stop_reason") or lifecycle))
        if not isinstance(navigation, Mapping) or navigation.get("mission_id") != state.mission_id:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "NAVIGATION_IDENTITY_MISMATCH")
        nav_status, reason = navigation.get("status"), navigation.get("reason")
        if nav_status == "COMPLETE":
            return BehaviorUpdate(BehaviorLifecycle.COMPLETED, "MISSION_COMPLETED")
        if nav_status == "NO_PATH":
            return BehaviorUpdate(BehaviorLifecycle.FAILED, str(reason or "NO_PATH"))
        safety = status.get("safety_decision")
        if safety not in {"ALLOW", "STOP"}:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "SAFETY_STATUS_UNAVAILABLE")
        geometry_hold = nav_status == "INVALIDATED" and reason in {
            "PERSON_TARGET_NOT_AVAILABLE", "WORLD_STALE", "LOCAL_COSTMAP_STALE",
        }
        # A nonterminal L6 hold deliberately revokes actuation. Keep its
        # command alive so fresh guidance can resume; L12 still owns permission.
        # A safety STOP revokes physical motion, not the live mission. Fresh
        # sensor evidence may resume it; the absolute session budget remains.
        held_actuation = (navigation_is_holding(status)
                          or status.get("safety_reason") == "ACTUATION_REVOKED" and geometry_hold)
        if safety == "STOP" and status.get("safety_reason") != "NOT_ACTIVE" and not held_actuation:
            return BehaviorUpdate(BehaviorLifecycle.ACTIVE,
                                  "SAFETY_HOLD:" + str(status.get("safety_reason") or "STOP"))
        # L6 revokes guidance while waiting for fresh geometry, preserving the
        # mission identity. Do not turn that recoverable hold into a host STOP
        # that kills its command heartbeat before L6 can resume.
        if nav_status == "INVALIDATED" and not geometry_hold:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, str(reason or "NAVIGATION_INVALIDATED"))
        return BehaviorUpdate(BehaviorLifecycle.ACTIVE, str(reason or nav_status or "MISSION_ACCEPTED"))


class _OriginNavigation(_MissionProgram):
    """Finite native navigation to a Brain-owned, runtime-bound full pose."""

    def __init__(self, clock_ns=time.monotonic_ns):
        super().__init__("v3.command.navigate", "NAVIGATE")
        self.clock_ns = clock_ns

    def start(self, robot, parameters):
        from .goal_origin import GoalOrigin
        params = dict(parameters)
        origin = {key.removeprefix("origin_"): params.pop(key) for key in tuple(params) if key.startswith("origin_")}
        self.origin = GoalOrigin.from_jsonable(origin)
        if set(params) - {"session_owner_pid", "session_watchdog_s"}:
            raise ValueError("unknown origin navigation parameters")
        return robot.execute(self.action, **self.origin.navigation_parameters(robot, self.clock_ns), **params)

    def step(self, robot, state, status):
        try:
            self.origin.validate_scope(robot, self.clock_ns)
        except (ValueError, RuntimeError, OSError) as exc:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "GOAL_ORIGIN_INVALIDATED:" + str(exc)[:160])
        update = super().step(robot, state, status)
        native_arrival = (update is not None and update.lifecycle is BehaviorLifecycle.ACTIVE
                          and update.reason == "NAV2_SUCCESS_UNCONFIRMED"
                          and self.origin.frame_id == "R2B4_BOOT_ROBOT_MAP"
                          and (status.get("navigation") or {}).get("status") == "IDLE"
                          and (status.get("mission") or {}).get("lifecycle") == "ACTIVE")
        if update is None or update.lifecycle is not BehaviorLifecycle.COMPLETED and not native_arrival:
            return update
        estimate = status.get("estimate") or {}
        quality = estimate.get("localization_quality") or {}
        pose = estimate.get("local_pose" if self.origin.frame_id == "R2B4_ODOM_LOCAL" else "global_pose") or {}
        stamp = status.get("monotonic_ns")
        if (type(stamp) is not int or not 0 <= self.clock_ns()-stamp < 500_000_000
                or state.started_ns is None or stamp < state.started_ns
                or quality.get("generation") != self.origin.localization_generation
                or quality.get("global_position" if self.origin.frame_id == "R2B4_BOOT_ROBOT_MAP"
                               else "local_translation") not in {"GOOD", "DEGRADED"}
                or pose.get("frame_id") != self.origin.frame_id
                or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
                       for k in ("x_m", "y_m", "yaw_rad"))):
            if native_arrival:
                return update  # Wait for qualified evidence within the original deadline.
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "GOAL_ORIGIN_ARRIVAL_POSE_UNPROVEN")
        if native_arrival:
            fix = quality.get("global_fix_last_accepted_ns")
            if (quality.get("global_position") != "GOOD" or type(fix) is not int
                    or not state.started_ns <= fix <= stamp
                    or not 0 <= self.clock_ns()-fix < 500_000_000):
                return update  # GOOD alone permits older fixes than arrival evidence.
        distance = math.hypot(pose["x_m"]-self.origin.x_m, pose["y_m"]-self.origin.y_m)
        error = math.atan2(math.sin(pose["yaw_rad"]-self.origin.yaw_rad),
                           math.cos(pose["yaw_rad"]-self.origin.yaw_rad))
        reached = distance <= .2 and abs(error) <= math.radians(15)
        result = tuple(sorted(dict(arrival_verified=reached, distance_m=distance,
            heading_error_rad=error, pose_time_ns=stamp, origin_runtime_pid=self.origin.runtime_pid,
            origin_frame_id=self.origin.frame_id).items()))
        if not reached:
            if native_arrival:
                return update
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "GOAL_ORIGIN_ARRIVAL_TOLERANCE_NOT_MET", result=result)
        # Native Nav2 has already succeeded. L6's generic 8cm / .1rad mission
        # check can remain unconfirmed after a SLAM correction, while this
        # qualified full pose satisfies HOME's existing 20cm / 15deg contract.
        # Keep precise native goal tolerances; close through the owner's STOP.
        return replace(update, lifecycle=BehaviorLifecycle.COMPLETED, reason="MISSION_COMPLETED", result=result)


class _PlaceNavigation(_MissionProgram):
    """Navigate a taught fixed place; SpatialService owns its qualification."""

    domain = "room_topology"
    source = "place_teaching:HUMAN"
    sources = ("place_teaching:HUMAN", "place_memory:AUTONOMOUS")

    def __init__(self):
        super().__init__("v3.command.navigate", "NAVIGATE")
        self.entity_id = self.observation = self.runtime_pid = None

    def _place(self, robot, *, require_current=True):
        context = robot.read("spatial.context")
        if not isinstance(context, Mapping) or context.get("runtime_pid") != self.runtime_pid:
            raise ValueError("PLACE_LOCALIZATION_RUNTIME_MISMATCH")
        facts = [fact for entity in robot.spatial_query(
            SpatialQuery(entity_id=self.entity_id)).entities
            for fact in entity.facts if fact.attribute == "location"
            and fact.domain == self.domain and fact.observation is not None
            and fact.observation.source in (self.sources if self.domain == "room_topology" else (self.source,))]
        if len(facts) != 1:
            raise ValueError("PLACE_LOCATION_UNQUALIFIED")
        fact = facts[0]
        if self.domain == "object_landmark" and fact.value.get("state") == "MOVING":
            # The object owner withdrew this stationary target. Close the
            # attempt through its existing STOP/outcome path, not as a map fault.
            raise _ObjectTargetUnavailable("OBJECT_MOVING")
        scope, location = fact.observation.validity_scope, fact.location
        run_object = self.domain == "object_landmark" and fact.value.get("navigation_scope") == "RUN_MAP"
        if (scope is None or scope.map_id is None
                or (scope.map_revision is None or scope.runtime_pid is not None) and not run_object
                or run_object and (scope.runtime_pid != self.runtime_pid or fact.freshness != "FRESH"
                                   or fact.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY})
                or location is None
                or location.frame_id != "R2B4_BOOT_ROBOT_MAP"
                or location.x_m is None or location.y_m is None):
            raise ValueError("PLACE_MAP_SCOPE_UNAVAILABLE")
        persistent = context.get("persistent_map")
        if (isinstance(persistent, Mapping) and (persistent.get("mode") != ("mapping" if run_object else "localization")
                or persistent.get("map_id") != scope.map_id or persistent.get("map_revision") != scope.map_revision)):
            raise ValueError("PLACE_MAP_CHANGED")
        if require_current and not isinstance(persistent, Mapping):
            raise ValueError("PLACE_LOCALIZATION_UNAVAILABLE")
        if require_current and (fact.freshness != "FRESH"
                or fact.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY}):
            raise ValueError("PLACE_LOCATION_UNQUALIFIED:" + fact.freshness)
        return fact

    def _unchanged(self, fact):
        return fact.observation == self.observation

    def _goal(self, robot, fact, params):
        return fact.location.x_m, fact.location.y_m, fact.location.yaw_rad

    def _frame(self, fact):
        return fact.location.frame_id

    def _initial_outcome(self, robot, fact):
        return None

    def start(self, robot, parameters):
        params = dict(parameters)
        self.entity_id = params.pop("entity_id", None)
        if not isinstance(self.entity_id, str) or not 0 < len(self.entity_id) <= 256:
            raise ValueError("navigate_place requires entity_id")
        runtime = robot.read("operator.status")
        self.runtime_pid = runtime.get("runtime_pid")
        if (runtime.get("runtime_running") is not True or type(self.runtime_pid) is not int
                or self.runtime_pid <= 0):
            raise ValueError("PLACE_RUNTIME_UNAVAILABLE")
        fact = self._place(robot)
        self.observation = fact.observation
        x, y, yaw = self._goal(robot, fact, params)
        if set(params) - {"max_v_mps", "max_omega_rad_s", "session_owner_pid", "session_watchdog_s"}:
            raise ValueError("unknown remembered navigation parameters")
        already_reached = self._initial_outcome(robot, fact)
        if already_reached is not None:
            return already_reached
        if yaw is not None:
            params["yaw_rad"] = yaw
        return robot.execute(self.action, **params, x_m=x, y_m=y,
            frame_id=self._frame(fact), expected_runtime_pid=self.runtime_pid, capture=False,
            capture_mode=runtime.get("capture_mode"), capture_hz=runtime.get("capture_hz"))

    def step(self, robot, state, status):
        try:
            fact = self._place(robot, require_current=False)
            if fact.conflicts or not self._unchanged(fact):
                raise ValueError("place or runtime changed")
        except _ObjectTargetUnavailable:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "OBJECT_TARGET_UNAVAILABLE")
        except (ValueError, RuntimeError, OSError) as exc:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PLACE_LOCALIZATION_INVALIDATED:" + str(exc)[:160])
        update = super().step(robot, state, status)
        if fact.freshness != "FRESH" or fact.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY}:
            # Temporary L3 quality loss is the existing native navigation HOLD.
            # Keep its original command/deadline; only freshly requalified
            # localization may resume or prove arrival. No new goal is sent.
            if update is not None and update.lifecycle in {BehaviorLifecycle.ACTIVE, BehaviorLifecycle.COMPLETED}:
                update = BehaviorUpdate(BehaviorLifecycle.ACTIVE, "PLACE_LOCALIZATION_HOLD")
        if update is not None:
            scope = self.observation.validity_scope
            update = replace(update, result=tuple(sorted({"entity_id": self.entity_id,
                "map_id": scope.map_id, "map_revision": scope.map_revision}.items())))
        return update


class _ObjectTargetUnavailable(ValueError):
    pass


class _ObjectNavigation(_PlaceNavigation):
    """Approach current tracked objects or stationary knowledge with native Nav2."""
    domain = "object_landmark"
    source = "object_memory"

    def __init__(self, clock_ns=time.monotonic_ns):
        super().__init__()
        self.clock_ns = clock_ns

    def start(self, robot, parameters):
        try:
            return super().start(robot, parameters)
        except _ObjectTargetUnavailable:
            # A target may expire after preparation, before any command exists.
            # The behavior owner still closes this ordinary attempt with STOP.
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "OBJECT_TARGET_UNAVAILABLE")

    def _place(self, robot, *, require_current=True):
        if not self.entity_id.startswith("object:"):
            return super()._place(robot, require_current=require_current)
        context = robot.read("spatial.context") or {}
        facts = [fact for entity in robot.spatial_query(SpatialQuery(entity_id=self.entity_id)).entities
                 for fact in entity.facts if fact.attribute == "location" and fact.domain == "object_position"]
        if len(facts) != 1:
            raise _ObjectTargetUnavailable("OBJECT_LOCATION_UNQUALIFIED")
        fact = facts[0]
        value, pose = fact.value, context.get("local_pose") or {}
        point, epoch = value.get("tracking_position_odom_m"), value.get("odometry_epoch") or {}
        stamp = context.get("status_time_ns")
        if (context.get("runtime_pid") != self.runtime_pid or type(stamp) is not int
                or not 0 <= self.clock_ns()-stamp < 500_000_000
                or context.get("local_geometry_usable") is not True
                or epoch.get("odom_generation") != context.get("localization_generation")
                or pose.get("frame_id") != "R2B4_ODOM_LOCAL"
                or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k]) for k in ("x_m", "y_m"))
                or not isinstance(point, (list, tuple)) or len(point) != 2
                or any(type(x) not in (int, float) or not math.isfinite(x) for x in point)
                or not value.get("tracker_generation") or value.get("label") == "person"
                or fact.conflicts or fact.freshness != "FRESH"
                or fact.state not in {KnowledgeState.KNOWN, KnowledgeState.LIKELY}):
            raise _ObjectTargetUnavailable("OBJECT_SOURCE_UNAVAILABLE")
        return fact

    def _unchanged(self, fact):
        old, new = self.observation, fact.observation
        if old.domain == "object_position":
            return (all(new.value.get(k) == old.value.get(k) for k in
                        ("track_id", "label", "tracker_generation", "vision_generation", "odometry_epoch"))
                    and math.dist(new.value["tracking_position_odom_m"], old.value["tracking_position_odom_m"]) <= (.6 if self.verify_arrival else .25))
        return (new.validity_scope == old.validity_scope and new.value.get("state") == "STATIONARY"
                and (old.value.get("navigation_scope") != "RUN_MAP"
                     or new.value.get("odometry_epoch") == old.value.get("odometry_epoch"))
                and math.hypot(new.value["x_m"]-old.value["x_m"],
                               new.value["y_m"]-old.value["y_m"]) <= (.6 if self.verify_arrival else .25))

    def _goal(self, robot, fact, params):
        standoff = params.pop("standoff_m", 1.)
        self.verify_arrival = params.pop("verify_arrival", False)
        if type(self.verify_arrival) is not bool:
            raise ValueError("verify_arrival must be bool")
        self.standoff_m = standoff
        if type(standoff) not in (int, float) or not math.isfinite(standoff) or not .75 <= standoff <= 2.:
            raise ValueError("standoff_m must be in .75..2 metres")
        live = fact.domain == "object_position"
        if not live and fact.value.get("state") != "STATIONARY":
            raise ValueError("OBJECT_MOVING")
        pose = robot.read("spatial.context")["local_pose" if live else "global_pose"]
        x, y = fact.value["tracking_position_odom_m"] if live else (fact.location.x_m, fact.location.y_m)
        dx, dy = x-pose["x_m"], y-pose["y_m"]
        distance = math.hypot(dx, dy)
        if distance < .05:
            raise ValueError("OBJECT_BEARING_UNAVAILABLE")
        ratio = (distance-standoff)/distance
        return pose["x_m"]+dx*ratio, pose["y_m"]+dy*ratio, math.atan2(dy, dx)

    def _frame(self, fact):
        return "R2B4_ODOM_LOCAL" if fact.domain == "object_position" else super()._frame(fact)

    def _view_result(self, robot, fact, status, after_ns=0):
        live = fact.domain == "object_position"
        context = robot.read("spatial.context") or {}
        estimate = status.get("estimate") or {}
        pose = estimate.get("local_pose" if live else "global_pose") or {}
        stamp = status.get("monotonic_ns")
        if (type(stamp) is not int or not 0 <= self.clock_ns()-stamp < 500_000_000 or stamp < after_ns
                or (estimate.get("localization_quality") or {}).get("generation") != context.get("localization_generation")
                or pose.get("frame_id") != self._frame(fact)
                or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
                       for k in ("x_m", "y_m", "yaw_rad"))):
            return None
        x, y = fact.value["tracking_position_odom_m"] if live else (fact.location.x_m, fact.location.y_m)
        dx, dy = x-pose["x_m"], y-pose["y_m"]
        distance = math.hypot(dx, dy)
        error = math.atan2(math.sin(math.atan2(dy, dx)-pose["yaw_rad"]),
                           math.cos(math.atan2(dy, dx)-pose["yaw_rad"]))
        reached = .7*self.standoff_m <= distance <= 1.6*self.standoff_m and abs(error) <= math.radians(35)
        return dict(entity_id=self.entity_id, arrival_verified=reached, distance_m=distance,
                    heading_error_rad=error, pose_time_ns=stamp)

    def _initial_outcome(self, robot, fact):
        if not self.verify_arrival:
            return None
        from v3.resident_status import stop_is_acknowledged
        status = robot.read("v3.status")
        result = self._view_result(robot, fact, status)
        if stop_is_acknowledged(status) and result and result["arrival_verified"]:
            return BehaviorUpdate(BehaviorLifecycle.COMPLETED, "OBJECT_VIEW_ALREADY_REACHED", result=result)
        return None

    def step(self, robot, state, status):
        update = super().step(robot, state, status)
        if (update is not None and update.lifecycle in {BehaviorLifecycle.ACTIVE, BehaviorLifecycle.COMPLETED}
                and update.reason != "PLACE_LOCALIZATION_HOLD" and self.verify_arrival):
            fact = self._place(robot)
            result = self._view_result(robot, fact, status, state.started_ns or 0)
            if result is None and update.lifecycle is BehaviorLifecycle.COMPLETED:
                return BehaviorUpdate(BehaviorLifecycle.FAILED, "OBJECT_ARRIVAL_POSE_UNPROVEN")
            if result and result["arrival_verified"]:
                update = BehaviorUpdate(BehaviorLifecycle.COMPLETED, "OBJECT_VIEW_REACHED", result=result)
            elif update.lifecycle is BehaviorLifecycle.COMPLETED:
                return BehaviorUpdate(BehaviorLifecycle.FAILED, "OBJECT_ARRIVAL_TOLERANCE_NOT_MET", result=result or {})
        if update is not None and update.result:
            update = replace(update, result=tuple(sorted(dict(update.result,
                label=self.observation.value["label"],
                target=("FRESH_TRACKED_LOCATION" if self.observation.domain == "object_position"
                        else "LAST_KNOWN_STATIONARY_LOCATION"),
                object_measurement_ns=self.observation.measurement_time_ns).items())))
        return update


class _PersonApproach(_MissionProgram):
    """One fixed, source-bound person viewpoint through the existing Nav2 owner.

    No chasing or reacquisition: moving/lost/changed targets stop this attempt.
    The modest outer margin keeps the nominal one metre personal space.
    """
    def __init__(self, clock_ns):
        super().__init__("v3.command.navigate", "NAVIGATE")
        self.clock_ns = clock_ns

    def start(self, robot, parameters):
        from .person_interaction import reference, view, at_conversation_distance
        params = dict(parameters)
        track_id = params.pop("target_track_id")
        state = robot.read("person.state")
        try:
            self.target = reference(track_id, state, self.clock_ns())
        except ValueError:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_TARGET_LOST")
        self.initial = view(self.target, state, self.clock_ns())
        if self.initial is None or self.initial["distance_m"] < 1.0:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_PERSONAL_SPACE")
        if at_conversation_distance(self.initial):
            return BehaviorUpdate(BehaviorLifecycle.COMPLETED, "PERSON_VIEW_ALREADY_REACHED",
                result={**self.initial, **self.target, "arrival_verified": True})
        pose = state["robot_pose"]
        dx, dy = self.initial["x_m"]-pose["x_m"], self.initial["y_m"]-pose["y_m"]
        distance = self.initial["distance_m"]
        ratio = max(0., (distance-1.15)/distance)
        return robot.execute(self.action, x_m=pose["x_m"]+dx*ratio, y_m=pose["y_m"]+dy*ratio,
            yaw_rad=math.atan2(dy, dx), frame_id="R2B4_ODOM_LOCAL", **params)

    def step(self, robot, state, status):
        from .person_interaction import view, at_conversation_distance, retained_target
        person = robot.read("person.state")
        estimate = status.get("estimate") or {}
        pose = estimate.get("local_pose") or {}
        if ((estimate.get("localization_quality") or {}).get("generation") != self.target["odometry_generation"]
                or pose.get("frame_id") != "R2B4_ODOM_LOCAL"):
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_SOURCE_CHANGED")
        # Native pose can be newer than the last camera completion. Both use
        # the same qualified odometry epoch; do not test arrival with an old
        # robot pose merely because Nav2 completed between two images.
        current = view(self.target, {**person, "robot_pose": {**pose, "measurement_ns": status["monotonic_ns"]}}, self.clock_ns())
        if current is None:
            retained = retained_target(self.target, person, self.clock_ns())
            if retained is not None:
                if math.hypot(retained["x_m"]-self.initial["x_m"], retained["y_m"]-self.initial["y_m"]) > .30:
                    return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_TARGET_MOVED")
                distance = math.hypot(retained["x_m"]-pose["x_m"], retained["y_m"]-pose["y_m"])
                if distance < 1.0:
                    return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_PERSONAL_SPACE")
                update = super().step(robot, state, status)
                if update and update.lifecycle in {BehaviorLifecycle.ACTIVE, BehaviorLifecycle.COMPLETED}:
                    return BehaviorUpdate(BehaviorLifecycle.ACTIVE, "PERSON_TRACK_RETAINED")
                return update
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_TARGET_LOST")
        if current["distance_m"] < 1.0:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_PERSONAL_SPACE")
        if math.hypot(current["x_m"]-self.initial["x_m"], current["y_m"]-self.initial["y_m"]) > .30:
            return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_TARGET_MOVED")
        update = super().step(robot, state, status)
        if update and update.lifecycle in {BehaviorLifecycle.ACTIVE, BehaviorLifecycle.COMPLETED}:
            if at_conversation_distance(current):
                return BehaviorUpdate(BehaviorLifecycle.COMPLETED, "PERSON_VIEW_REACHED",
                    result={**current, **self.target, "arrival_verified": True})
            if update.lifecycle is BehaviorLifecycle.COMPLETED:
                return BehaviorUpdate(BehaviorLifecycle.FAILED, "PERSON_ARRIVAL_UNCONFIRMED")
        return update


class _ProgramPort:
    """Revoked programs cannot submit a later action through their injected port."""

    def __init__(self, owner: BehaviorSystem, generation: int) -> None:
        self._owner, self._generation = owner, generation

    def _check(self) -> RobotOperations:
        with self._owner._lock:
            if (self._owner._generation != self._generation
                    or self._owner._state.lifecycle not in _RUNNING):
                raise RuntimeError("behavior has been revoked")
        return self._owner._robot

    def capabilities(self) -> Mapping[str, object]:
        return self._check().capabilities()

    def read(self, resource: str) -> object:
        result = self._check().read(resource)
        if resource == "world.snapshot" and isinstance(result, Mapping):
            with self._owner._lock:
                if self._owner._generation == self._generation:
                    revision, epoch = result.get("revision"), result.get("clock_epoch")
                    self._owner._world_revision = revision if type(revision) is int else None
                    self._owner._world_epoch = epoch if isinstance(epoch, str) else None
        return result

    def query(self, query: WorldQuery) -> WorldQueryResult:
        if not isinstance(query, WorldQuery):
            raise ValueError("behavior requires a typed public world query")
        result = self._check().query(query)
        if not isinstance(result, WorldQueryResult) or result.query != query:
            raise ValueError("behavior requires the completed typed public world query result")
        reference = BehaviorWorldQueryReference(
            result.query, result.revision, result.observation_time_ns, result.clock_epoch,
            tuple((fact.entity_id, fact.attribute, fact.world_revision) for fact in result.facts),
            tuple(event.event_sequence for event in result.events),
        )
        with self._owner._lock:
            if (self._owner._generation != self._generation
                    or self._owner._state.lifecycle not in _RUNNING):
                raise RuntimeError("behavior has been revoked")
            if len(self._owner._world_queries) >= 8:
                raise ValueError("behavior callback exceeded its public world query bound")
            self._owner._world_revision = result.revision
            self._owner._world_epoch = result.clock_epoch
            self._owner._world_queries.append(reference)
        return result

    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult:
        if not isinstance(query, SpatialQuery):
            raise ValueError("behavior requires a typed spatial query")
        result = self._check().spatial_query(query)
        if not isinstance(result, SpatialQueryResult) or result.query != query:
            raise ValueError("behavior requires the completed typed spatial query result")
        self._check()  # A revoked callback cannot use a late query result.
        return result

    def execute(self, action: str, **parameters: object) -> object:
        validation = action == "person.validate_target"
        if action not in {"v3.command.navigate", "v3.command.move_relative", "v3.command.turn_by",
                          "v3.command.explore", "v3.command.follow_person", "v3.command.face_person",
                          "v3.command.stop", "vision.observe", "person.validate_target"}:
            raise ValueError("behavior requires a public robot navigation or observation action")
        robot = self._check()
        evidence_parameters = parameters
        if validation:
            # This host action admits existing semantic evidence; it cannot
            # teach a name or submit motion. Keep its event evidence scalar.
            text_fields = {"target_entity_id", "binding_session_id", "tracker_generation",
                           "vision_generation", "target_track_id"}
            integer_fields = {"odometry_bridge_generation", "odometry_source_session_id", "odometry_source_pid",
                              "odometry_generation"}
            target = parameters.get("target")
            if (set(parameters) != {"target"} or not isinstance(target, Mapping)
                    or set(target) != text_fields | integer_fields):
                raise ValueError("person validation requires a bounded source-specific target")
            target = dict(target)
            if (any(not isinstance(target[key], str) or not 0 < len(target[key]) <= 256 for key in text_fields)
                    or any(type(target[key]) is not int or target[key] < 0 for key in integer_fields)):
                raise ValueError("person validation target fields are invalid")
            parameters = {"target": target}
            evidence_parameters = {"target." + key: value for key, value in target.items()}
        evidence = {}
        for key, value in evidence_parameters.items():
            if key in {"deadline", "cancel_event"}:
                continue
            if not isinstance(key, str) or len(key) > 96:
                raise ValueError("behavior action parameter names must be bounded strings")
            if value is not None and not isinstance(value, (str, int, float, bool)):
                raise ValueError("behavior action evidence must contain bounded scalar parameters")
            if isinstance(value, str) and len(value) > 256:
                raise ValueError("behavior action string parameter exceeded its bound")
            if isinstance(value, float) and not math.isfinite(value):
                raise ValueError("behavior action numbers must be finite")
            evidence[key] = value
        if len(evidence) > 32:
            raise ValueError("behavior action parameter count exceeded its bound")
        with self._owner._lock:
            if self._owner._generation != self._generation:
                raise RuntimeError("behavior has been revoked")
            event = self._owner._record("BEHAVIOR_INTENT", action=action,
                                        action_parameters=tuple(sorted(evidence.items())))
        self._owner._emit(event)
        try:
            result = self._check().execute(action, **parameters)
            if validation:
                self._check()  # Revoked callbacks cannot consume a late validation result.
        except Exception as exc:
            with self._owner._lock:
                completed = self._owner._record(
                    "BEHAVIOR_ACTION_FAILED", action=action,
                    action_parameters=event.action_parameters, state=event.state, intent=event,
                    action_error=type(exc).__name__,
                )
            self._owner._emit(completed)
            raise
        command_id = (result.get("command_id") if isinstance(result, Mapping)
                      else getattr(result, "command_id", None))
        command_id = command_id if isinstance(command_id, str) and command_id else None
        with self._owner._lock:
            completed = self._owner._record(
                "BEHAVIOR_ACTION_RESULT", action=action,
                action_parameters=event.action_parameters, state=event.state, intent=event,
                action_command_id=command_id,
                action_mission_id=f"mission-{command_id}" if command_id else None,
            )
        self._owner._emit(completed)
        return result

    def stop(self) -> object:
        return self._check().stop()


class BehaviorSystem:
    """One active host behavior; command liveness remains the ingress owner's job.

    Start can wait on canonical OperatorController readiness outside our lock.
    The resident caller serializes starts and delivers STOP after a concurrent
    revocation; a late return can never reactivate the cancelled lifecycle.
    Evidence sinks are passive and their failure cannot prevent revocation.
    """

    def __init__(self, robot: RobotOperations, *, clock_ns: Callable[[], int] = time.monotonic_ns,
                 event_sink: Callable[[BehaviorEvent], None] | None = None,
                 history_limit: int = 128, status_max_age_ns: int = 500_000_000,
                 start_timeout_ns: int = 5_000_000_000) -> None:
        if any(type(value) is not int or value <= 0 for value in
               (history_limit, status_max_age_ns, start_timeout_ns)):
            raise ValueError("behavior history and status/start bounds must be positive integers")
        self._robot, self._clock_ns, self._event_sink = robot, clock_ns, event_sink
        self._history: deque[BehaviorEvent] = deque(maxlen=history_limit)
        self._status_max_age_ns, self._start_timeout_ns = status_max_age_ns, start_timeout_ns
        self._lock = threading.RLock()
        now = self._clock_ns()
        self._state = BehaviorSnapshot(measurement_time_ns=now, observation_time_ns=now)
        self._generation = self._sequence = 0
        self._completion: tuple[BehaviorSnapshot, BehaviorSnapshot] | None = None
        self._stopping = 0
        self._world_revision = self._world_epoch = None
        self._world_queries: list[BehaviorWorldQueryReference] = []
        self._program: BehaviorProgram | None = None
        self._factories: dict[str, Callable[[], BehaviorProgram]] = {
            "room_cruise": lambda: _MissionProgram("v3.command.explore", "EXPLORE"),
            "follow_person": lambda: _MissionProgram("v3.command.follow_person", "FOLLOW_PERSON"),
            "face_person": lambda: _MissionProgram("v3.command.face_person", "FACE_PERSON"),
            "navigate_place": _PlaceNavigation,
            "navigate_object": lambda: _ObjectNavigation(self._clock_ns),
            "return_to_origin": lambda: _OriginNavigation(self._clock_ns),
            "approach_person": lambda: _PersonApproach(self._clock_ns),
        }

    @property
    def names(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(sorted(self._factories))

    @property
    def active(self) -> bool:
        return self.snapshot().lifecycle in _RUNNING

    def register(self, name: str, factory: Callable[[], BehaviorProgram]) -> None:
        """Add a trusted bounded program without changing V3 or loading source."""
        if not isinstance(name, str) or not name.isidentifier() or not callable(factory):
            raise ValueError("behavior registration requires a name and program factory")
        with self._lock:
            if name in self._factories:
                raise ValueError(f"behavior already registered: {name}")
            self._factories[name] = factory

    def snapshot(self) -> BehaviorSnapshot:
        with self._lock:
            if self._completion is not None and self._state is self._completion[1]:
                # Completion has revoked the old program, but its canonical
                # STOP is still in flight. Polling clients must not dispatch
                # the next activity before that stop has completed.
                return self._completion[0]
            return self._state

    def history(self) -> tuple[BehaviorEvent, ...]:
        with self._lock:
            return tuple(self._history)

    def start(self, name: str, parameters: Mapping[str, object] | None = None,
              *, max_duration_s: float = 300.0, completion_on_duration: bool = False,
              lineage: Mapping[str, object] | None = None,
              cancel_event: threading.Event | None = None) -> BehaviorSnapshot:
        name = name.removeprefix("behavior.") if isinstance(name, str) else ""
        if (not isinstance(max_duration_s, (float, int)) or isinstance(max_duration_s, bool)
                or not math.isfinite(max_duration_s) or not 0 < max_duration_s <= 3600):
            raise ValueError("max_duration_s must be finite and in (0, 3600]")
        if type(completion_on_duration) is not bool:
            raise ValueError("completion_on_duration must be a boolean")
        if name in {"navigate_place", "navigate_object", "approach_person"} and completion_on_duration:
            raise ValueError(name + " completes only on arrival")
        if lineage is not None and not isinstance(lineage, Mapping):
            raise ValueError("behavior lineage must be a bounded object")
        identity = dict(lineage or {})
        if (set(identity) - {"goal_id", "subtask_id", "decision_id"}
                or any(not isinstance(value, str) or not value or len(value) > 256
                       for value in identity.values())):
            raise ValueError("behavior lineage requires bounded goal/subtask/decision identities")
        params = _parameters(parameters)
        watchdog_s = params.get("session_watchdog_s")
        if watchdog_s is not None:
            if (not isinstance(watchdog_s, (float, int)) or isinstance(watchdog_s, bool)
                    or not math.isfinite(watchdog_s) or watchdog_s <= 0):
                raise ValueError("session_watchdog_s must be finite and positive")
            if watchdog_s < max_duration_s:
                completion_on_duration = False
            max_duration_s = min(max_duration_s, watchdog_s)
        with self._lock:
            # The owning Brain can revoke admission before this behavior has
            # installed STARTING. Check under the same lock as that install so
            # either admission observes cancellation or revoke sees the state.
            if cancel_event is not None and cancel_event.is_set():
                return self.snapshot()
            if name not in self._factories:
                raise ValueError(f"unknown behavior: {name}")
            if self._state.lifecycle in _RUNNING or self._stopping:
                raise RuntimeError("active behavior must be explicitly preempted")
            now = self._clock_ns()
            requested_duration_ns = int(max_duration_s * 1e9)
            admission_ns = requested_duration_ns
            if completion_on_duration and watchdog_s is not None:
                # The CLI already reserves watchdog time for admission. Keep
                # it separate from the requested interval of execution.
                admission_ns = max(0, int(watchdog_s * 1e9)-requested_duration_ns)
                if admission_ns == 0:
                    admission_ns = requested_duration_ns
            self._generation += 1
            generation = self._generation
            self._world_revision = self._world_epoch = None
            self._world_queries.clear()
            factory = self._factories[name]
            self._program = None
            self._state = BehaviorSnapshot(
                behavior_id=f"behavior-{generation}-{now}", name=name,
                lifecycle=BehaviorLifecycle.STARTING, reason="ACTION_STARTING",
                started_ns=now, deadline_ns=now + admission_ns,
                requested_duration_ns=requested_duration_ns,
                measurement_time_ns=now, observation_time_ns=now, revision=self._state.revision + 1,
                parameters=tuple(sorted(params.items())),
                completion_on_duration=completion_on_duration, **identity,
            )
            event = self._record("BEHAVIOR_STARTING")
        self._emit(event)
        try:
            program = factory()
            with self._lock:
                if generation != self._generation or self._state.lifecycle not in _RUNNING:
                    return self.snapshot()
                self._program = program
            handle = program.start(_ProgramPort(self, generation), MappingProxyType(params))
            if isinstance(handle, BehaviorUpdate):
                if handle.lifecycle in _RUNNING:
                    raise ValueError("start without an action identity must be terminal")
                return self._finish(handle.lifecycle, handle.reason, generation=generation,
                                    stop=handle.lifecycle is not BehaviorLifecycle.CANCELLED,
                                    result=handle.result)
            command_id = handle.get("command_id") if isinstance(handle, Mapping) else getattr(handle, "command_id", None)
            if not isinstance(command_id, str) or not command_id:
                raise ValueError("behavior action returned no canonical command identity")
        except Exception as exc:
            try:
                detail = str(exc)
            except Exception:
                detail = "UNPRINTABLE_REASON"
            # Operator startup failures carry a compact root-cause code. Keep
            # it at this adapter boundary too, before Brain classifies retries.
            code = getattr(exc, "reason_code", None)
            prefix = code + ":" if isinstance(code, str) and code else ""
            reason = ("ACTION_START_FAILED:" + prefix + type(exc).__name__ + ":" + detail)[:1024]
            return self._finish(BehaviorLifecycle.FAILED, reason,
                                generation=generation, stop=True)
        with self._lock:
            if generation != self._generation or self._state.lifecycle not in _RUNNING:
                return self.snapshot()
            self._state = replace(self._state, command_id=command_id, mission_id=f"mission-{command_id}",
                                  measurement_time_ns=self._clock_ns(), observation_time_ns=self._clock_ns(),
                                  revision=self._state.revision + 1)
            event = self._record("BEHAVIOR_ACTION_ACCEPTED")
        self._emit(event)
        return self.snapshot()

    def step(self, now_ns: int | None = None) -> BehaviorSnapshot:
        now = self._clock_ns() if now_ns is None else now_ns
        with self._lock:
            if self._stopping:
                return self.snapshot()
            state, generation, program = self._state, self._generation, self._program
        if state.lifecycle not in _RUNNING:
            return state
        watchdog_s = dict(state.parameters).get("session_watchdog_s")
        session_deadline_ns = (None if watchdog_s is None else
                               state.started_ns + int(watchdog_s * 1e9))
        if session_deadline_ns is not None and now >= session_deadline_ns:
            return self._finish(BehaviorLifecycle.FAILED, "DURATION_LIMIT", generation=generation, stop=True)
        duration_reached = now >= state.deadline_ns
        if duration_reached and not state.completion_on_duration:
            return self._finish(BehaviorLifecycle.FAILED, "DURATION_LIMIT", generation=generation, stop=True)
        # start() may still be waiting for the public execution boundary.
        if state.command_id is None:
            if duration_reached:
                return self._finish(BehaviorLifecycle.FAILED, "DURATION_LIMIT", generation=generation, stop=True)
            return state
        observation_valid = False
        try:
            status = self._robot.read("v3.status")
            if not isinstance(status, Mapping):
                raise ValueError("status is not a snapshot")
            # A producer can complete a newer tick while this read is in flight.
            # Compare its measurement to the completed read's observation time,
            # not the earlier step entry. Explicit time remains deterministic
            # for callers supplying an offline observation boundary.
            if now_ns is None:
                now = self._clock_ns()
                duration_reached = now >= state.deadline_ns
                if session_deadline_ns is not None and now >= session_deadline_ns:
                    return self._finish(BehaviorLifecycle.FAILED, "DURATION_LIMIT",
                                        generation=generation, stop=True)
            stamp = status.get("monotonic_ns")
            if type(stamp) is not int or not 0 <= now - stamp < self._status_max_age_ns:
                if duration_reached:
                    return self._finish(BehaviorLifecycle.FAILED, "REQUESTED_EXECUTION_UNPROVEN",
                                        generation=generation, stop=True)
                # Observation loss does not cancel an already issued finite
                # command. Keep its original deadline and measurement evidence.
                return state
            observation_valid = True
            mission = status.get("mission")
            matching = isinstance(mission, Mapping) and mission.get("mission_id") == state.mission_id
            if matching and (status.get("fault_layer") or status.get("state") != "RUNNING"
                             or status.get("safety_decision") == "FAULT"):
                return self._finish(BehaviorLifecycle.FAILED, "RUNTIME_FAULT", generation=generation, stop=True)
            with self._lock:
                if generation != self._generation or self._state.lifecycle not in _RUNNING:
                    return self.snapshot()
                self._world_queries.clear()
            update = program.step(_ProgramPort(self, generation), state, status)
        except Exception as exc:
            if not observation_valid and not duration_reached:
                return state
            return self._finish(BehaviorLifecycle.FAILED, "STATUS_ERROR:" + type(exc).__name__,
                                generation=generation, stop=True)
        if update is None:
            if duration_reached:
                return self._finish(BehaviorLifecycle.FAILED, "MISSION_NOT_ACKNOWLEDGED",
                                    generation=generation, stop=True)
            if now - state.observation_time_ns >= self._start_timeout_ns:
                return self._finish(BehaviorLifecycle.FAILED, "MISSION_NOT_ACKNOWLEDGED", generation=generation, stop=True)
            return state
        if update.lifecycle not in _RUNNING:
            # Replacing mission identity belongs to the newer public caller.
            return self._finish(update.lifecycle, update.reason, generation=generation,
                                stop=update.lifecycle is not BehaviorLifecycle.CANCELLED,
                                measurement_ns=stamp, result=update.result)
        execution_started_ns = state.execution_started_ns
        deadline_ns = state.deadline_ns
        if state.completion_on_duration and execution_started_ns is None:
            navigation = status.get("navigation")
            meaningful = (isinstance(navigation, Mapping)
                          and navigation.get("mission_id") == state.mission_id
                          and (navigation.get("status") == "ACTIVE"
                               or state.name == "follow_person"
                               and navigation.get("reason") == "PERSON_DISTANCE_HOLD"))
            meaningful = meaningful and (state.name != "room_cruise" or status.get("safety_decision") == "ALLOW")
            if meaningful and update.lifecycle is BehaviorLifecycle.ACTIVE and not duration_reached:
                execution_started_ns = stamp
                deadline_ns = stamp + state.requested_duration_ns
                if session_deadline_ns is not None:
                    deadline_ns = min(deadline_ns, session_deadline_ns)
                duration_reached = now >= deadline_ns
        if duration_reached:
            navigation = status.get("navigation")
            execution_unproven = (update.lifecycle is not BehaviorLifecycle.ACTIVE or execution_started_ns is None
                    or state.name == "room_cruise" and (not isinstance(navigation, Mapping)
                        or navigation.get("status") != "ACTIVE" or status.get("safety_decision") != "ALLOW")
                    or state.name == "face_person" and (not isinstance(navigation, Mapping)
                        or navigation.get("status") != "ACTIVE")
                    or state.name == "follow_person" and isinstance(navigation, Mapping)
                    and navigation.get("reason") == "PERSON_TARGET_NOT_AVAILABLE")
            if execution_unproven:
                return self._finish(BehaviorLifecycle.FAILED, "REQUESTED_EXECUTION_UNPROVEN",
                                    generation=generation, stop=True)
            # Wall time can cross the deadline while this completed native
            # sample still precedes it. Keep the same mission until a source
            # sample actually reaches the boundary; never manufacture a later
            # measurement time. Stale data, HOLD and the session watchdog still
            # terminate above, rather than awaiting renewed motion permission.
            if stamp >= deadline_ns:
                return self._finish(BehaviorLifecycle.COMPLETED, "REQUESTED_DURATION_REACHED",
                                    generation=generation, stop=True, measurement_ns=stamp,
                                    result=update.result or state.result)
        with self._lock:
            if generation != self._generation or self._state.lifecycle not in _RUNNING:
                return self.snapshot()
            command_id = update.command_id or self._state.command_id
            result = update.result or self._state.result
            changed = (update.lifecycle, update.reason, command_id, result, execution_started_ns) != (
                self._state.lifecycle, self._state.reason, self._state.command_id,
                self._state.result, self._state.execution_started_ns)
            if not changed and stamp == self._state.measurement_time_ns:
                return self._state
            self._state = replace(self._state, lifecycle=update.lifecycle, reason=update.reason,
                                  command_id=command_id, mission_id=f"mission-{command_id}",
                                  measurement_time_ns=stamp, observation_time_ns=now,
                                  revision=self._state.revision + 1, result=result,
                                  execution_started_ns=execution_started_ns, deadline_ns=deadline_ns)
            event = self._record("BEHAVIOR_OBSERVED") if changed else None
        if event is not None:
            self._emit(event)
        return self.snapshot()

    def revoke(self, reason: str = "STOP") -> BehaviorSnapshot:
        """Invalidate the program before the caller delivers canonical STOP."""
        return self._finish(BehaviorLifecycle.CANCELLED, reason, stop=False)

    def cancel(self, reason: str = "USER_CANCELLED") -> BehaviorSnapshot:
        return self._finish(BehaviorLifecycle.CANCELLED, reason, stop=True)

    def _finish(self, lifecycle: BehaviorLifecycle, reason: str | None, *,
                generation: int | None = None, stop: bool,
                measurement_ns: int | None = None,
                result: tuple[tuple[str, object], ...] | None = None) -> BehaviorSnapshot:
        with self._lock:
            if (generation is not None and generation != self._generation
                    or self._state.lifecycle not in _RUNNING and not (
                        self._completion is not None and self._state is self._completion[1])):
                return self.snapshot()
            self._generation += 1
            now = self._clock_ns()
            previous = self._state
            self._state = replace(self._state, lifecycle=lifecycle, reason=reason,
                                  measurement_time_ns=now if measurement_ns is None else measurement_ns,
                                  observation_time_ns=now, revision=self._state.revision + 1,
                                  result=self._state.result if result is None else result)
            completed = self._state if stop and lifecycle in {BehaviorLifecycle.COMPLETED, BehaviorLifecycle.FAILED} else None
            if completed is not None:
                self._completion = (previous, completed)
            if stop:
                self._stopping += 1
            context = BehaviorEvent(0, "BEHAVIOR_" + lifecycle.value, self._state,
                                    world_revision=self._world_revision, clock_epoch=self._world_epoch,
                                    world_queries=tuple(self._world_queries)) if completed is not None else None
            event = None if completed is not None else self._record("BEHAVIOR_" + lifecycle.value)
        # A passive sink cannot delay the canonical stop owned by this call.
        try:
            if stop:
                self._robot.stop()
        except Exception as exc:
            if completed is not None:
                with self._lock:
                    failed = replace(completed, lifecycle=BehaviorLifecycle.FAILED,
                                     reason="CANONICAL_STOP_FAILED:" + type(exc).__name__,
                                     observation_time_ns=self._clock_ns(), revision=completed.revision + 1)
                    if self._state is completed:
                        self._state = failed
                    event = self._record("BEHAVIOR_FAILED", state=failed, intent=context)
            raise
        finally:
            with self._lock:
                if stop:
                    self._stopping -= 1
                if completed is not None:
                    # A concurrent explicit cancellation wins over a late
                    # successful stop; neither state nor evidence resurrects it.
                    if event is None and self._state is completed:
                        event = self._record("BEHAVIOR_" + completed.lifecycle.value, state=completed, intent=context)
                    if self._completion is not None and self._completion[1] is completed:
                        self._completion = None
            if event is not None:
                self._emit(event)
        return self.snapshot()

    def _record(self, kind: str, *, action: str | None = None,
                action_parameters: tuple[tuple[str, object], ...] = (),
                state: BehaviorSnapshot | None = None, action_command_id: str | None = None,
                action_mission_id: str | None = None, action_error: str | None = None,
                intent: BehaviorEvent | None = None) -> BehaviorEvent:
        self._sequence += 1
        event = BehaviorEvent(self._sequence, kind, self._state if state is None else state,
                              action, action_parameters,
                              self._world_revision if intent is None else intent.world_revision,
                              self._world_epoch if intent is None else intent.clock_epoch,
                              tuple(self._world_queries) if intent is None else intent.world_queries,
                              action_command_id, action_mission_id, action_error)
        self._history.append(event)
        return event

    def _emit(self, event: BehaviorEvent) -> None:
        if self._event_sink is not None:
            try:
                self._event_sink(event)
            except Exception:
                pass


__all__ = ["BEHAVIOR_SCHEMA", "BehaviorEvent", "BehaviorLifecycle", "BehaviorProgram",
           "BehaviorSnapshot", "BehaviorSystem", "BehaviorUpdate", "BehaviorWorldQueryReference",
           "RobotOperations"]


def completed_activity_evidence(state, activity, *, home=False, status=None):
    """Interpret only this owner's terminal receipt for the admitted activity."""
    if (state.behavior_id != activity.get("behavior_id")
            or state.lifecycle is not BehaviorLifecycle.COMPLETED):
        raise RuntimeError("LIFE_BEHAVIOR_COMPLETION_UNPROVEN")
    if activity["skill"] in {"room_cruise", "follow_person"}:
        if (state.reason != "REQUESTED_DURATION_REACHED" or state.execution_started_ns is None
                or state.measurement_time_ns-state.execution_started_ns < int(activity["parameters"]["duration_s"]*1e9)):
            raise RuntimeError("LIFE_BEHAVIOR_COMPLETION_UNPROVEN")
    elif activity["skill"] == "approach_person":
        from v3.resident_status import stop_is_acknowledged
        if (dict(state.result).get("arrival_verified") is not True
                or dict(state.result).get("target_track_id") != activity["target"]
                or not stop_is_acknowledged(status)):
            raise RuntimeError("PERSON_APPROACH_STOP_UNPROVEN")
    elif activity["skill"] in {"go_to_place", "approach_object"}:
        if dict(state.result).get("entity_id") != activity["parameters"]["entity_id"]:
            raise RuntimeError("LIFE_NAVIGATION_TARGET_UNPROVEN")
        if home and dict(state.result).get("arrival_verified") is not True:
            raise RuntimeError("HOME_OBJECT_ARRIVAL_UNPROVEN")
    elif activity["skill"] == "search_person" and state.reason != "PERSON_FOUND":
        raise RuntimeError("LIFE_PERSON_SEARCH_UNPROVEN")
    elif activity["skill"] == "return_to_origin" and dict(state.result).get("arrival_verified") is not True:
        raise RuntimeError("HOME_RETURN_ARRIVAL_UNPROVEN")
    evidence = {"behavior_id": state.behavior_id, "mission_id": state.mission_id,
                "execution_started_ns": state.execution_started_ns,
                "measurement_time_ns": state.measurement_time_ns, "reason": state.reason}
    if state.result:
        evidence["result"] = dict(state.result)
    return evidence


def blocked_activity_evidence(state, activity, status, now):
    from v3.resident_status import stop_is_acknowledged, require_ready
    allowed = {"room_cruise": {"REQUESTED_EXECUTION_UNPROVEN"},
               "search_person": {"SEARCH_VIEWS_EXHAUSTED"},
               "go_to_place": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT"},
               "approach_object": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT",
                                   "OBJECT_TARGET_UNAVAILABLE", "OBJECT_ARRIVAL_TOLERANCE_NOT_MET"},
               "approach_person": {"PERSON_TARGET_LOST", "PERSON_TARGET_MOVED", "PERSON_PERSONAL_SPACE",
                                   "PERSON_SOURCE_CHANGED", "PERSON_ARRIVAL_UNCONFIRMED", "NO_PATH", "NAV2_FAILED", "DURATION_LIMIT"}}
    if (state.behavior_id != activity.get("behavior_id") or state.lifecycle is not BehaviorLifecycle.FAILED
            or state.reason not in allowed.get(activity["skill"], ())
            or state.started_ns is None or state.started_ns < activity["selected_ns"]):
        raise RuntimeError("LIFE_BLOCKED_OUTCOME_UNPROVEN")
    if activity["skill"] == "room_cruise" and (not state.completion_on_duration
            or type(state.requested_duration_ns) is not int or state.requested_duration_ns <= 0
            or state.requested_duration_ns != int(activity["parameters"]["duration_s"]*1e9)
            or type(state.deadline_ns) is not int or state.measurement_time_ns < state.deadline_ns
            or state.execution_started_ns is not None
                and state.measurement_time_ns < state.execution_started_ns + state.requested_duration_ns):
        raise RuntimeError("LIFE_BLOCKED_OUTCOME_UNPROVEN")
    if (activity["skill"] in {"go_to_place", "approach_object"}
            and dict(state.parameters).get("entity_id") != activity["parameters"].get("entity_id")):
        raise RuntimeError("LIFE_BLOCKED_TARGET_UNPROVEN")
    stopped = require_ready(status, now)
    generation = activity["readiness"].get("generation")
    if (not stop_is_acknowledged(status)
            or stopped["monotonic_ns"] < state.measurement_time_ns
            or type(generation) is not int or generation <= 0
            or stopped["generation"] != generation):
        raise RuntimeError("LIFE_BLOCKED_STOP_UNPROVEN")
    return {"behavior_id": state.behavior_id, "mission_id": state.mission_id,
        "execution_started_ns": state.execution_started_ns, "measurement_time_ns": state.measurement_time_ns,
        "reason": state.reason, "stop_evidence": stopped}


def owns_target_tracking(name):
    """The active capability already handles short loss and native prediction."""
    return name in {"follow_person", "approach_person"}


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
