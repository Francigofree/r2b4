"""Project completed, compact subsystem evidence into host semantic knowledge.

This adapter has no execution port: it cannot inject a costmap, localization,
safety state or command. Repeated publications preserve the original evidence.
"""
from __future__ import annotations

import hashlib
import math
from collections.abc import Mapping

from .world_model import PublicWorldModel, ValidityScope


class SemanticProjector:
    def __init__(self, world: PublicWorldModel, *, clock_ns, person_identity=None, object_memory=None):
        self.world = world
        self.clock_ns = clock_ns
        self.person_identity = person_identity
        self.object_memory = object_memory
        self._last_status_identity = None
        self._last_behavior_revision = None
        self._last_geometry_identity = None
        self._object_map_context = None

    def completed_status(self, status: Mapping[str, object], *, runtime_pid: object = None,
                         vision_status: Mapping[str, object] | None = None,
                         persistent_map: Mapping[str, object] | None = None) -> None:
        stamp, tick = status.get("monotonic_ns"), status.get("tick_id")
        now = self.clock_ns()
        if (type(stamp) is not int or not 0 <= stamp <= now
                or type(tick) is not int or tick < 0):
            return
        identity = (runtime_pid, tick, stamp)
        if identity == self._last_status_identity:
            return
        self._last_status_identity = identity
        self._object_map_context = None
        estimate = status.get("estimate")
        if (bound := runtime_pid if type(runtime_pid) is int and runtime_pid > 0 else None):
            if isinstance(estimate, Mapping) and 0 <= now-stamp < 500_000_000:
                quality, transform = estimate.get("localization_quality"), estimate.get("map_to_odom")
                if (isinstance(quality, Mapping) and isinstance(transform, Mapping)
                        and quality.get("global_position") == "GOOD"
                        and quality.get("local_translation") == "GOOD" and quality.get("heading") == "GOOD"
                        and quality.get("local_pose_continuous") is True
                        and quality.get("pose_discontinuity") is False
                        and persistent_map and persistent_map.get("localized") is True
                        and transform.get("frame_id") == "R2B4_BOOT_ROBOT_MAP"
                        and all(type(transform.get(k)) in (int, float) and math.isfinite(transform[k])
                            for k in ("x_m", "y_m", "yaw_rad"))):
                    self._object_map_context = (stamp, bound, persistent_map.get("odometry_epoch"),
                        dict(transform), dict(persistent_map), estimate.get("transform_revision"))
        source = f"v3:{runtime_pid}"
        lineage = (f"runtime:{runtime_pid}", f"tick:{tick}")
        common = dict(measurement_time_ns=stamp, observation_time_ns=now,
                      confidence=1.0, source=source, lineage=lineage, sequence=tick)
        mission = status.get("mission")
        for attribute, value, domain in (
            ("mission", mission, "robot_state"),
            ("health", status.get("source_health"), "health"),
            ("safety", {key: status.get(key) for key in (
                "state", "safety_decision", "safety_reason", "fault_layer", "enabled")}, "robot_state"),
        ):
            self.world.observe("robot", attribute, value, domain=domain, **common)

        bound_runtime = runtime_pid if type(runtime_pid) is int and runtime_pid > 0 else None
        estimate = status.get("estimate")
        if isinstance(estimate, Mapping):
            quality = estimate.get("localization_quality")
            quality = quality if isinstance(quality, Mapping) else {}
            confidence = {"GOOD": 1.0, "DEGRADED": 0.5, "LOST": 0.0}.get(quality.get("global_position"), 0.0)
            # Estimate time is a reference time, not a renewed sensor measurement.
            value = {key: estimate[key] for key in (
                "frame_id", "x_m", "y_m", "yaw_rad", "v_mps", "omega_rad_s",
                "local_pose", "global_pose", "map_to_odom", "localization_quality",
            ) if key in estimate}
            scope = ValidityScope(frame_id=value.get("frame_id"), runtime_pid=bound_runtime)
            self.world.observe("robot", "pose", value, domain="pose", validity_scope=scope,
                               **{**common, "confidence": confidence if bound_runtime else 0.0,
                                  "lineage": (*lineage, "L3:estimate_reference_time")})

        local = status.get("world")
        if isinstance(local, Mapping) and bound_runtime is not None:
            map_id = (persistent_map["map_id"] if persistent_map and persistent_map["localized"]
                      and local.get("frame_id") == "R2B4_BOOT_ROBOT_MAP" else None)
            scope = ValidityScope(frame_id=local.get("frame_id"), runtime_pid=bound_runtime, map_id=map_id)
            if local.get("map_revision") is not None:
                self.world.observe("robot", "map_reference", {
                    "frame_id": local.get("frame_id"), "runtime_pid": bound_runtime,
                    "map_revision": local["map_revision"],
                    "map_id": map_id,
                }, domain="map", validity_scope=scope, **common)
            self._geometric_area(estimate, local, bound_runtime, stamp, tick, now)

        if not isinstance(mission, Mapping) or bound_runtime is None:
            return
        mission_id = mission.get("mission_id")
        if not isinstance(mission_id, str) or not mission_id:
            return
        entity = f"mission:{bound_runtime}:{mission_id}"
        if mission.get("lifecycle") in {"COMPLETED", "FAILED", "CANCELLED"}:
            self._outcome(entity, "mission_outcome", {
                key: mission.get(key) for key in ("mission_id", "mode", "lifecycle", "stop_reason")
            }, common)
        navigation = status.get("navigation")
        if (isinstance(navigation, Mapping) and navigation.get("mission_id") == mission_id
                and navigation.get("status") in {"COMPLETE", "NO_PATH", "INVALIDATED"}):
            self._outcome(entity, "navigation_outcome", {
                key: navigation.get(key) for key in ("mission_id", "status", "reason", "progress")
            }, common)

    def completed_person_state(self, person_state):
        """The independent owner supplies identity even without a motion runtime."""
        from .person_identity import _context, _fresh_tracks, _scope, _source_values
        now = self.clock_ns()
        if self.person_identity is not None:
            self.person_identity.completed_person_state(person_state)
        try:
            context, stamp, sequence, tracks = _context(person_state, now)
            visible = _fresh_tracks(tracks, stamp, now, 350_000_000, context[0])
        except ValueError:
            return
        for track in visible.values():
            self.world.observe(f"person:{context[0]}:{track['track_id']}", "location", {
                **_source_values(context), "track_id": track["track_id"],
                "x_m": track["x_m"], "y_m": track["y_m"],
                "expires_ns": track["prediction_valid_until_ns"],
            }, domain="person_position", validity_scope=_scope(context),
                measurement_time_ns=track["measurement_monotonic_ns"], observation_time_ns=now,
                confidence=track["confidence"], source=f"person_tracker:{context[0]}", sequence=sequence,
                lineage=(f"tracker:{context[0]}", f"vision:{context[1]}",
                    f"odometry:{context[2:6]}", f"track:{track['track_id']}"))

    def completed_object_state(self, state):
        """Remember actual object measurements; the camera demand stays upstream.

        An instance id is scoped to its tracker epoch, never a claim of physical
        re-identification after reboot. Missing detections do not mean removal.
        """
        now = self.clock_ns()
        if (not isinstance(state, Mapping) or state.get("running") is not True or state.get("error")
                or state.get("frame_id") != "R2B4_ODOM_LOCAL"):
            return
        generation, vision, epoch = (state.get(k) for k in (
            "tracker_generation", "vision_generation", "odometry_epoch"))
        observed, objects = state.get("observed_monotonic_ns"), state.get("objects")
        if (any(not isinstance(v, str) or not 0 < len(v) <= 64 for v in (generation, vision))
                or type(observed) is not int or not 0 <= now-observed < 500_000_000
                or not isinstance(epoch, Mapping)
                or any(type(epoch.get(k)) is not int or epoch[k] < 0 for k in (
                    "bridge_generation", "source_session_id", "source_pid", "odom_generation"))
                or not isinstance(objects, (tuple, list)) or len(objects) > 16):
            return
        for obj in objects:
            if not isinstance(obj, Mapping):
                continue
            identifier, label = obj.get("object_id"), obj.get("label")
            if label == "person":
                # Person naming/binding already has its own projection over
                # this same tracker; don't create a second anonymous entity.
                continue
            image_ns, range_ns, scan_ns, until = (obj.get(k) for k in (
                "image_measurement_ns", "range_measurement_ns", "range_scan_ns", "range_valid_until_ns"))
            position, confidence = obj.get("position_odom_m"), obj.get("confidence")
            if (not isinstance(identifier, str) or not identifier.endswith(":"+generation)
                    or len(identifier) > 160 or not isinstance(label, str) or not 0 < len(label) <= 64
                    or any(type(v) is not int for v in (image_ns, range_ns, scan_ns, until))
                    or not 0 <= min(range_ns, scan_ns) <= max(range_ns, scan_ns) <= observed <= now < until
                    or image_ns < range_ns or now-min(range_ns, scan_ns) > 500_000_000
                    or obj.get("range_status") != "FRESH"
                    or not isinstance(position, (tuple, list)) or len(position) != 2
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in position)
                    or type(confidence) not in (int, float) or not .45 <= confidence <= 1):
                continue
            entity = "object:"+identifier
            previous = self.world.read(entity, "location").observation
            # One scan remains one piece of range evidence even if several
            # camera frames used it. Polling cannot relocalize an old sample.
            if (previous is not None and previous.clock_epoch == self.world.clock_epoch
                    and previous.value.get("range_scan_ns", -1) >= scan_ns):
                continue
            frame, x, y = "R2B4_ODOM_LOCAL", *position
            scope = ValidityScope(frame_id=frame)
            context = self._object_map_context
            map_values = {}
            if (context is not None and 0 <= now-context[0] < 500_000_000
                    and dict(epoch) == context[2]):
                _, pid, _, transform, persistent, revision = context
                c, s = math.cos(transform["yaw_rad"]), math.sin(transform["yaw_rad"])
                x, y = transform["x_m"]+c*x-s*y, transform["y_m"]+s*x+c*y
                frame = "R2B4_BOOT_ROBOT_MAP"
                scope = ValidityScope(frame_id=frame, runtime_pid=pid,
                    map_id=persistent["map_id"], map_revision=persistent.get("map_revision"))
                map_values = dict(map_id=persistent["map_id"], transform_revision=revision,
                    transform_reference_ns=context[0])
            value = dict(label=label, track_id=identifier, tracker_generation=generation,
                vision_generation=vision, odometry_epoch=dict(epoch), frame_id=frame,
                x_m=x, y_m=y, range_scan_ns=scan_ns, image_measurement_ns=range_ns,
                tracking_position_odom_m=list(position),
                expires_ns=until, motion_authority=False, **map_values)
            event = self.world.observe(entity, "location", value, domain="object_position",
                measurement_time_ns=min(range_ns, scan_ns), observation_time_ns=now,
                confidence=confidence, source="object_tracker:"+generation, sequence=scan_ns,
                validity_scope=scope, lineage=("tracker:"+generation, "vision:"+vision,
                    f"scan:{scan_ns}", f"image:{range_ns}", f"odometry:{dict(epoch)}"))
            if event.accepted and self.object_memory is not None:
                self.object_memory.observe(event.observation)

    def _geometric_area(self, estimate, local, runtime_pid, stamp, tick, now):
        """Remember a sampled area, without inferring a room or free space.

        L3 contributes a completed pose reference. L4 contributes the original
        scan time/sequence and compact geometry summary. An unchanged scan is
        never renewed by prediction, status polling or costmap maintenance.
        """
        if not isinstance(estimate, Mapping):
            return
        quality, costmap = estimate.get("localization_quality"), local.get("local_costmap")
        if not isinstance(quality, Mapping) or not isinstance(costmap, Mapping):
            return
        generation, transform = quality.get("generation"), estimate.get("transform_revision")
        frame = local.get("frame_id")
        measured, sequence = costmap.get("measurement_monotonic_ns"), costmap.get("source_sequence")
        map_revision, geometry_revision = local.get("map_revision"), costmap.get("revision")
        if (not isinstance(frame, str) or not 0 < len(frame) <= 256 or costmap.get("frame_id") != frame
                or any(type(value) is not int or value < 0 for value in (
                    generation, transform, measured, sequence, map_revision, geometry_revision))
                or not 0 <= measured <= stamp <= now
                or costmap.get("freshness_ns") != stamp - measured
                or quality.get("local_translation") != "GOOD" or quality.get("heading") != "GOOD"
                or quality.get("local_pose_continuous") is not True
                or quality.get("pose_discontinuity") is not False):
            return
        geometry_policy = self.world.policies["lidar_geometry"]
        if geometry_policy.max_age_ns is not None and now - measured > geometry_policy.max_age_ns:
            return
        pose = next((value for value in (estimate, estimate.get("local_pose"), estimate.get("global_pose"))
                     if isinstance(value, Mapping) and value.get("frame_id") == frame), None)
        local_pose = estimate.get("local_pose")
        local_frame = local_pose.get("frame_id") if isinstance(local_pose, Mapping) else "R2B4_ODOM_LOCAL"
        if pose is None or frame != local_frame and quality.get("global_position") != "GOOD":
            return
        coordinates = tuple(pose.get(key) for key in ("x_m", "y_m", "yaw_rad"))
        radius, resolution, occupied = (costmap.get(key) for key in (
            "radius_m", "resolution_m", "occupied_cell_count"))
        if (any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                for value in (*coordinates, radius, resolution)) or radius <= 0 or resolution <= 0
                or type(occupied) is not int or occupied < 0):
            return
        identity = (runtime_pid, frame, generation, measured, sequence)
        if identity == self._last_geometry_identity:
            return
        previous = self._last_geometry_identity
        if previous is not None and identity[:3] == previous[:3] and (
                measured <= previous[3] or sequence <= previous[4]):
            return
        # The identifier is a bounded frame-qualified one-metre area, not a
        # semantic room name or an assertion that the whole cell is traversable.
        x_m, y_m, yaw = coordinates
        cell = (math.floor(x_m), math.floor(y_m))
        frame_token = hashlib.sha256(frame.encode()).hexdigest()[:16]
        entity = f"geometry:{runtime_pid}:{generation}:{frame_token}:{cell[0]}:{cell[1]}"
        if len(entity) > 256:
            return
        previous = self.world.read(entity, "location").observation
        if (previous is not None and previous.clock_epoch == self.world.clock_epoch
                and measured <= previous.measurement_time_ns):
            return
        self.world.observe(entity, "location", {
            "kind": "visited_area", "x_m": x_m, "y_m": y_m, "yaw_rad": yaw,
            "frame_id": frame, "runtime_pid": runtime_pid,
            "localization_generation": generation, "transform_revision": transform,
            "pose_reference_time_ns": stamp, "pose_reference_tick": tick,
            "area_cell": list(cell), "area_resolution_m": 1.0,
            "geometry": {"measurement_time_ns": measured, "source_sequence": sequence,
                         "revision": geometry_revision, "radius_m": radius,
                         "resolution_m": resolution, "occupied_cell_count": occupied},
            "motion_authority": False,
        }, domain="map", measurement_time_ns=measured, observation_time_ns=now,
            confidence=0.5, source=f"v3:{runtime_pid}:L3/L4",
            sequence=sequence, revision=geometry_revision,
            validity_scope=ValidityScope(frame_id=frame, runtime_pid=runtime_pid, map_revision=map_revision),
            lineage=(f"runtime:{runtime_pid}", f"tick:{tick}", "L3:estimate_reference_time",
                     f"L3:generation:{generation}", f"L3:transform:{transform}",
                     f"L4:map:{map_revision}", f"L4:costmap:{geometry_revision}",
                     f"L4:source_sequence:{sequence}"))
        self._last_geometry_identity = identity

    def _outcome(self, entity: str, domain: str, value: dict, common: dict) -> None:
        previous = self.world.read(entity, domain)
        if previous.observation is not None and previous.value == value:
            return
        self.world.observe(entity, domain, value, domain=domain, **common)

    def completed_behavior(self, snapshot) -> None:
        if snapshot.revision == self._last_behavior_revision:
            return
        self.world.observe("robot", "behavior", snapshot.to_jsonable(), domain="behavior_state",
                           measurement_time_ns=snapshot.measurement_time_ns,
                           observation_time_ns=snapshot.observation_time_ns, confidence=1.0,
                           source="behavior_system", revision=snapshot.revision,
                           lineage=(f"behavior:{snapshot.behavior_id or 'IDLE'}", f"revision:{snapshot.revision}"))
        self._last_behavior_revision = snapshot.revision

    def completed_goal(self, event) -> None:
        """Remember terminal executive truth, never command acceptance as success."""
        goal = event.state
        if event.kind == "GOAL_RESTORED" or goal.lifecycle.value not in {"COMPLETED", "FAILED", "CANCELLED", "INTERRUPTED"}:
            return
        value = {"goal_id": goal.goal_id, "text": goal.text, "source": goal.source,
                 "lifecycle": goal.lifecycle.value, "reason": goal.reason,
                 "created_ns": goal.created_ns, "updated_ns": goal.updated_ns,
                 "step_index": goal.step_index, "step_count": len(goal.steps),
                 "subtask_id": goal.subtask_id, "decision_id": goal.decision_id,
                 "behavior_id": goal.behavior_id, "command_id": goal.command_id,
                 "mission_id": goal.mission_id, "target": dict(goal.target), "result": dict(goal.result)}
        lineage = [f"goal:{goal.goal_id}", f"subtask:{goal.subtask_id}",
                   f"decision:{goal.decision_id}"]
        for name in ("behavior_id", "command_id", "mission_id"):
            identity = getattr(goal, name)
            if identity is not None:
                lineage.append(f"{name}:{identity}")
        if goal.world_target is not None:
            fact = goal.world_target
            value["world_target"] = {"entity_id": fact.entity_id, "world_revision": fact.world_revision,
                "clock_epoch": fact.observation.clock_epoch,
                "measurement_time_ns": fact.observation.measurement_time_ns,
                "validity_scope": fact.observation.validity_scope.to_jsonable()}
        self.world.observe(f"goal:{goal.goal_id}", "outcome", value, domain="task_outcome",
                           measurement_time_ns=event.measurement_time_ns, observation_time_ns=self.clock_ns(),
                           confidence=1.0, source=f"brain:{event.producer_id}", sequence=event.sequence,
                           revision=goal.revision, lineage=lineage)
