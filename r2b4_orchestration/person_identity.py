"""Explicit human identity teaching above independent completed person tracks.

The durable name and the current track association have different lifetimes.
This adapter neither recognizes faces nor assigns the speaker to a detection.
Lost tracks, expired evidence and owner/session changes require new teaching.
"""
from __future__ import annotations

import math
import re
import uuid
from collections import OrderedDict
from collections.abc import Mapping
from dataclasses import dataclass
from r2b4_perception.contracts import MAX_FOLLOW_TARGET_AGE_NS

from .world_model import KnowledgeState, PublicWorldModel, ValidityScope, WorldQuery


_FRAMES = {"R2B4_BOOT_ROBOT_MAP", "R2B4_ODOM_LOCAL"}
_CURRENT = {KnowledgeState.KNOWN, KnowledgeState.LIKELY}
_ODOMETRY_FIELDS = ("odometry_bridge_generation", "odometry_source_session_id", "odometry_source_pid",
                    "odometry_generation")
_BINDING_FIELDS = ("binding_session_id", "tracker_generation", "vision_generation", *_ODOMETRY_FIELDS,
                   "target_track_id")
PERSON_STATE_MAX_AGE_NS = 1_000_000_000
PERSON_OBSERVATION_MAX_AGE_NS = 350_000_000


def _text(value, field, limit=256):
    if not isinstance(value, str) or not value.strip() or len(value) > limit:
        raise ValueError(f"{field} must be a bounded nonempty string")
    return value.strip()


@dataclass(frozen=True, slots=True)
class PersonTeaching:
    name: str
    request_id: str
    source: str = "HUMAN"
    aliases: tuple[str, ...] = ()
    target_track_id: str | None = None
    entity_id: str | None = None

    def __post_init__(self):
        object.__setattr__(self, "name", _text(self.name, "name", 96))
        object.__setattr__(self, "request_id", _text(self.request_id, "request_id"))
        if self.source != "HUMAN":
            raise ValueError("PERSON_TEACHING_REQUIRES_HUMAN_SOURCE")
        if not isinstance(self.aliases, (tuple, list)) or len(self.aliases) > 8:
            raise ValueError("aliases must contain at most eight names")
        object.__setattr__(self, "aliases", tuple(dict.fromkeys(
            _text(alias, "alias", 96) for alias in self.aliases)))
        if self.target_track_id is not None:
            track = _text(self.target_track_id, "target_track_id")
            if not track.startswith("person-"):
                raise ValueError("target_track_id must select a canonical person track")
            object.__setattr__(self, "target_track_id", track)
        if self.entity_id is not None:
            entity = _text(self.entity_id, "entity_id")
            if not entity.startswith("person:") or re.fullmatch(r"person:\d+:person-.+", entity):
                raise ValueError("entity_id must denote a stable person, not an anonymous track")
            object.__setattr__(self, "entity_id", entity)


def _context(person_state, now):
    """Qualify the person owner's immutable source scope, independently of motion."""
    if not isinstance(person_state, Mapping) or person_state.get("schema") != "R2B4_PERSON_STATE_V1":
        raise ValueError("PERSON_IDENTITY_CONTEXT_UNAVAILABLE")
    stamp = person_state.get("observed_monotonic_ns")
    if (person_state.get("running") is not True or person_state.get("error")
            or type(stamp) is not int or not 0 <= now-stamp < PERSON_STATE_MAX_AGE_NS):
        raise ValueError("PERSON_OWNER_STALE")
    generation, vision, frame = (person_state.get(key) for key in (
        "tracker_generation", "vision_generation", "frame_id"))
    epoch = person_state.get("odometry_epoch")
    keys = ("bridge_generation", "source_session_id", "source_pid", "odom_generation")
    if (any(not isinstance(value, str) or not 0 < len(value) <= 256 for value in (generation, vision))
            or frame != "R2B4_ODOM_LOCAL" or not isinstance(epoch, Mapping) or set(epoch) != set(keys)
            or any(type(epoch[key]) is not int or not (0 if key == "odom_generation" else 1)
                   <= epoch[key] < 2**(32 if key == "source_pid" else 64) for key in keys)):
        raise ValueError("PERSON_SOURCE_IDENTITY_UNAVAILABLE")
    tracks = person_state.get("tracks")
    if not isinstance(tracks, (list, tuple)) or len(tracks) > 4:
        raise ValueError("PERSON_TRACKS_UNAVAILABLE")
    context = (generation, vision, *(epoch[key] for key in keys), frame)
    sequence = max((t.get("measurement_monotonic_ns", 0) for t in tracks
        if isinstance(t, Mapping) and type(t.get("measurement_monotonic_ns")) is int), default=0)
    return context, stamp, sequence, tracks


def _fresh_tracks(tracks, stamp, now, age_limit, tracker_generation, *, observation_max_age_ns=PERSON_OBSERVATION_MAX_AGE_NS):
    visible = {}
    for track in tracks:
        if not isinstance(track, Mapping):
            continue
        track_id, measured, until, confidence = (track.get(key) for key in (
            "track_id", "measurement_monotonic_ns", "prediction_valid_until_ns", "confidence"))
        if (not isinstance(track_id, str) or not track_id.startswith("person-") or len(track_id) > 256
                or not track_id.endswith(":"+tracker_generation) or track.get("estimate_status") != "OBSERVED"
                or type(measured) is not int or not 0 <= measured <= stamp
                or type(until) is not int or not stamp <= now < until
                or now-measured >= min(age_limit, observation_max_age_ns, 500_000_000)
                or until-measured > MAX_FOLLOW_TARGET_AGE_NS
                or isinstance(confidence, bool) or not isinstance(confidence, (int, float))
                or not math.isfinite(confidence) or not .5 <= confidence <= 1
                or any(isinstance(track.get(key), bool) or not isinstance(track.get(key), (int, float))
                       or not math.isfinite(track[key]) for key in ("x_m", "y_m"))):
            continue
        if track_id in visible:
            raise ValueError("PERSON_TRACK_ID_AMBIGUOUS")
        visible[track_id] = track
    return visible


def _scope(context):
    return ValidityScope(frame_id=context[-1])


def _source_values(context):
    generation, vision, bridge, session, pid, odom, frame = context
    return dict(tracker_generation=generation, vision_generation=vision, frame_id=frame,
        **dict(zip(_ODOMETRY_FIELDS, (bridge, session, pid, odom))))


def qualified_track_reference(target, person_state, *, now, observation_max_age_ns=PERSON_OBSERVATION_MAX_AGE_NS):
    """An anonymous search result remains bound to its original owner epochs."""
    if not isinstance(target, Mapping):
        return None
    try:
        context, stamp, _, tracks = _context(person_state, now)
        visible = _fresh_tracks(tracks, stamp, now, observation_max_age_ns, context[0],
                                observation_max_age_ns=observation_max_age_ns)
    except ValueError:
        return None
    track = visible.get(target.get("target_track_id"))
    if track is None or any(target.get(key) != value for key, value in _source_values(context).items()
            if key != "frame_id"):
        return None
    return track


def qualified_person_target(location, binding, *, person_state, now):
    """Return same-person evidence from current independent tracking and teaching."""
    try:
        context, stamp, _, tracks = _context(person_state, now)
        visible = _fresh_tracks(tracks, stamp, now, 350_000_000, context[0])
    except ValueError:
        return None
    if (location is None or binding is None or location.entity_id != binding.entity_id
            or location.state not in _CURRENT or binding.state not in _CURRENT
            or location.freshness != "FRESH" or binding.freshness != "FRESH"
            or location.conflicts or binding.conflicts
            or location.domain != "person_position" or binding.domain != "person_binding"):
        return None
    value, association = location.value, binding.value
    if not isinstance(value, Mapping) or not isinstance(association, Mapping) or association.get("active") is not True:
        return None
    track = visible.get(value.get("target_track_id"))
    if (track is None or any(value.get(key) != expected for key, expected in _source_values(context).items())
            or not value.get("binding_session_id")
            or any(value.get(field) != association.get(field) for field in _BINDING_FIELDS)
            or type(association.get("expires_ns")) is not int or now >= association["expires_ns"]
            or association["expires_ns"] != min(track["prediction_valid_until_ns"],
                track["measurement_monotonic_ns"]+PERSON_OBSERVATION_MAX_AGE_NS)
            or location.observation.measurement_time_ns != track["measurement_monotonic_ns"]
            or binding.observation.measurement_time_ns != location.observation.measurement_time_ns
            or location.observation.source != "person_identity:HUMAN"
            or binding.observation.source != "person_identity:HUMAN"
            or not location.observation.lineage or not binding.observation.lineage
            or location.observation.validity_scope != _scope(context)
            or binding.observation.validity_scope != location.observation.validity_scope
            or any(value.get(key) != track[key] for key in ("x_m", "y_m"))):
        return None
    return {**{field: value[field] for field in _BINDING_FIELDS},
        "target_entity_id": location.entity_id, "measurement_time_ns": location.observation.measurement_time_ns,
        "expires_ns": association["expires_ns"], "world_revision": location.world_revision,
        "semantic_evidence": True, "follow_target_available": True}


class PersonIdentity:
    """Bounded live associations; Public World owns durable semantic identity."""

    def __init__(self, world: PublicWorldModel, *, clock_ns):
        self.world, self.clock_ns = world, clock_ns
        self.session_id = str(uuid.uuid4())
        self._bindings = {}
        self._requests = OrderedDict()

    @property
    def has_bindings(self):
        return bool(self._bindings)

    def remember_encounter(self, *, target, person_state, run_id, outcome, audio):
        """Store a dated encounter without promoting clothing to personal identity.

        The calling host supplies its owned audio receipt and continuity verdict.
        A familiar name cannot merge two tracks or revive a binding after restart.
        """
        from .person_interaction import name_reply
        now = self.clock_ns()
        track = qualified_track_reference(target, person_state, now=now)
        parsed = {"status": outcome}
        if outcome == "ANSWERED" and track is None:
            parsed = {"status": "TARGET_STALE_FOR_NAME"}
        if outcome == "ANSWERED" and track is not None:
            parsed = name_reply(audio.get("text", ""), multiple=audio.get("multiple_people", True),
                                clothing=audio.get("clothing"))
        entity = "person:encounter:"+uuid.uuid4().hex
        if parsed.get("name"):
            existing = self.resolve(parsed["name"])
            binding = self._bindings.get(existing)
            if existing and (binding is None or binding["target_track_id"] != target["target_track_id"]):
                parsed = {"status": "IDENTITY_UNCERTAIN"}
            else:
                taught = self.teach(PersonTeaching(parsed["name"], run_id+":"+audio["job_id"],
                    target_track_id=target["target_track_id"], entity_id=existing or entity), person_state=person_state)
                entity = taught["entity_id"]
        note = {"run_id": run_id, "target": dict(target), "status": parsed["status"],
                "name": parsed.get("name"), "attribution": parsed.get("attribution"),
                "clothing": audio.get("clothing"), "audio": dict(audio),
                "identity_scope": "HUMAN_DECLARATION_CURRENT_TRACK", "encounter_time_ns": now}
        event = self.world.observe(entity, "encounter", note, domain="task_experience",
            measurement_time_ns=now, confidence=1., source="person_identity:encounter",
            lineage=("run:"+run_id, "track:"+target["target_track_id"]))
        if not event.accepted:
            raise RuntimeError("PERSON_ENCOUNTER_NOT_SAVED:"+event.reason)
        return {**note, "entity_id": entity}

    def resolve(self, name):
        needle = _text(name, "name", 96).casefold()
        matches = []
        for fact in self._identities():
            if (fact.state in _CURRENT and isinstance(fact.value, Mapping)
                    and needle in {str(item).casefold() for item in (
                        fact.value.get("name"), *fact.value.get("aliases", ()))}):
                matches.append(fact.entity_id)
        if len(matches) > 1:
            raise ValueError("PERSON_NAME_AMBIGUOUS")
        return matches[0] if matches else None

    def _identities(self):
        result = self.world.query(WorldQuery(attribute="identity", domain="person_identity", limit=64))
        if result.truncated:
            raise ValueError("PERSON_NAME_INDEX_EXCEEDS_BOUND")
        return result.facts

    @staticmethod
    def _remembered_teaching(fact, request):
        if fact.observation is None or not isinstance(fact.value, Mapping) or "name" not in fact.value:
            raise ValueError("PERSON_TEACHING_RECORD_UNAVAILABLE")
        return {"entity_id": fact.entity_id, "name": fact.value["name"],
                "aliases": list(fact.value.get("aliases", ())), "request_id": request.request_id,
                "identity_taught": True, "duplicate": True, "follow_target_available": False}

    def teach(self, request: PersonTeaching, *, person_state):
        if not isinstance(request, PersonTeaching):
            raise TypeError("person teaching must be a PersonTeaching")
        request_value = {field: getattr(request, field) for field in request.__dataclass_fields__}
        prior = self._requests.get(request.request_id)
        if prior is not None:
            if prior[0] != request:
                raise ValueError("PERSON_TEACHING_REQUEST_CONFLICT")
            # Repeated requests never renew or restore physical evidence.
            try:
                fresh = self.validate_target(prior[1], person_state=person_state)
                return {**prior[1], **fresh, "duplicate": True}
            except ValueError:
                return self._remembered_teaching(self.world.read(prior[1]["entity_id"], "identity"), request)
        # A replayed last teaching request after restart remembers its name;
        # replaying the request itself cannot re-authorize a new physical track.
        for fact in self._identities():
            if isinstance(fact.value, Mapping) and fact.value.get("request_id") == request.request_id:
                if fact.value.get("teaching_request") != request_value:
                    raise ValueError("PERSON_TEACHING_REQUEST_CONFLICT")
                return self._remembered_teaching(fact, request)
        now = self.clock_ns()
        context, stamp, tick, tracks = _context(person_state, now)
        self.completed_person_state(person_state)
        age = self.world.policies["person_position"].max_age_ns or 3_000_000_000
        visible = _fresh_tracks(tracks, stamp, now, age, context[0])
        selected = request.target_track_id
        if selected is None:
            if not visible:
                raise ValueError("PERSON_SELECTION_REQUIRES_FRESH_TRACK")
            if len(visible) > 1:
                raise ValueError("PERSON_SELECTION_REQUIRES_CLARIFICATION")
            selected = next(iter(visible))
        if selected not in visible:
            raise ValueError("PERSON_SELECTED_TRACK_STALE_OR_UNAVAILABLE")
        matched = self.resolve(request.name)
        entity = request.entity_id or matched or f"person:{uuid.uuid4()}"
        if matched is not None and matched != entity:
            raise ValueError("PERSON_NAME_ALREADY_ASSIGNED")
        previous = self.world.read(entity, "identity")
        if previous.observation is None and self.world.read(entity, "location").observation is not None:
            raise ValueError("PERSON_ANONYMOUS_ENTITY_CANNOT_BE_RENAMED")
        aliases = tuple(dict.fromkeys((*request.aliases,
            *(previous.value.get("aliases", ()) if isinstance(previous.value, Mapping) else ()),
            *((previous.value["name"],) if isinstance(previous.value, Mapping)
                and previous.value.get("name") != request.name else ()))))
        if len(aliases) > 8:
            raise ValueError("PERSON_ALIAS_CAPACITY_EXCEEDED")
        for alias in aliases:
            owner = self.resolve(alias)
            if owner is not None and owner != entity:
                raise ValueError("PERSON_ALIAS_ALREADY_ASSIGNED")
        for other, binding in self._bindings.items():
            if other != entity and binding["context"] == context and binding["target_track_id"] == selected:
                raise ValueError("PERSON_TRACK_ALREADY_BOUND")
        if entity not in self._bindings and len(self._bindings) >= 64:
            raise ValueError("PERSON_BINDING_CAPACITY_EXCEEDED")
        track = visible[selected]
        former_location = self.world.read(entity, "location").observation
        live = self._bindings.get(entity)
        repeated_measurement = (former_location is not None
            and former_location.clock_epoch == self.world.clock_epoch
            and track["measurement_monotonic_ns"] <= former_location.measurement_time_ns)
        same_live = (live is not None and live["context"] == context and live["target_track_id"] == selected
                     and now <= live["expires_ns"])
        if repeated_measurement and not same_live:
            raise ValueError("PERSON_BINDING_REQUIRES_NEW_MEASUREMENT")
        previous_value = previous.value if isinstance(previous.value, Mapping) else {}
        taught = self.world.observe(entity, "identity", {
            "name": request.name, "aliases": list(aliases), "taught_by": request.source,
            "request_id": request.request_id, "teaching_time_ns": now,
            "teaching_request": request_value,
            "teaching_measurement_time_ns": track["measurement_monotonic_ns"],
            "teaching_clock_epoch": self.world.clock_epoch,
            "first_teaching_time_ns": previous_value.get("first_teaching_time_ns", now),
            "first_teaching_clock_epoch": previous_value.get("first_teaching_clock_epoch", self.world.clock_epoch),
            "first_teaching_request_id": previous_value.get("first_teaching_request_id", request.request_id),
        }, domain="person_identity", measurement_time_ns=now, confidence=1.0,
            source="person_identity:HUMAN", lineage=(f"human:{request.request_id}",
                f"tracker:{context[0]}", f"vision:{context[1]}", f"track:{selected}"))
        if (not taught.accepted and taught.reason != "DUPLICATE"
                or self.world.read(entity, "identity").conflicts):
            raise ValueError("PERSON_TEACHING_NOT_ACCEPTED:" + taught.reason)
        binding = {"context": context, "target_track_id": selected, "request_id": request.request_id,
                   "measured": track["measurement_monotonic_ns"], "expires_ns": min(
                       track["prediction_valid_until_ns"], track["measurement_monotonic_ns"] +
                       min(age, PERSON_OBSERVATION_MAX_AGE_NS)),
                   "last_tick": tick, "teaching_world_revision": taught.world_revision}
        if repeated_measurement:
            binding = live
        else:
            try:
                self._publish(entity, binding, track, tick, now)
            except ValueError:
                self._bindings[entity] = binding
                self._invalidate_one(entity, "PERSON_BINDING_PUBLICATION_FAILED")
                raise
        self._bindings[entity] = binding
        result = {"entity_id": entity, "name": request.name, "aliases": list(aliases),
                  "request_id": request.request_id, "identity_taught": True, "duplicate": False,
                  **self._target(entity)}
        self._requests[request.request_id] = (request, result)
        while len(self._requests) > 64:
            self._requests.popitem(last=False)
        return result

    def _publish(self, entity, binding, track, tick, now):
        context = binding["context"]
        value = {**_source_values(context), "binding_session_id": self.session_id,
            "target_track_id": binding["target_track_id"], "expires_ns": binding["expires_ns"],
            "teaching_request_id": binding["request_id"],
            "teaching_world_revision": binding["teaching_world_revision"]}
        common = dict(measurement_time_ns=track["measurement_monotonic_ns"], observation_time_ns=now,
            confidence=track["confidence"], source="person_identity:HUMAN", sequence=tick,
            validity_scope=_scope(context), lineage=(f"human:{binding['request_id']}",
                f"tracker:{context[0]}", f"vision:{context[1]}",
                f"odometry:{context[2:6]}", f"track:{binding['target_track_id']}", f"session:{self.session_id}"))
        for attribute, domain, payload in (
                ("person_binding", "person_binding", {**value, "active": True}),
                ("location", "person_position", {**value, "x_m": track["x_m"], "y_m": track["y_m"]})):
            event = self.world.observe(entity, attribute, payload, domain=domain, **common)
            if (not event.accepted and event.reason != "DUPLICATE"
                    or self.world.read(entity, attribute).conflicts):
                raise ValueError("PERSON_BINDING_PUBLICATION_NOT_ACCEPTED:"+event.reason)
        if not self._publication_current(entity, binding):
            raise ValueError("PERSON_BINDING_PUBLICATION_NOT_ACCEPTED:INCOMPLETE")

    def _publication_current(self, entity, binding):
        expected = {**_source_values(binding["context"]), "binding_session_id": self.session_id,
            "target_track_id": binding["target_track_id"], "expires_ns": binding["expires_ns"]}
        for attribute, domain in (("person_binding", "person_binding"), ("location", "person_position")):
            fact = self.world.read(entity, attribute)
            observation, value = fact.observation, fact.value
            if (observation is None or fact.domain != domain or fact.state not in _CURRENT
                    or fact.freshness != "FRESH" or fact.conflicts or not isinstance(value, Mapping)
                    or any(value.get(key) != item for key, item in expected.items())
                    or observation.measurement_time_ns != binding["measured"]
                    or observation.source != "person_identity:HUMAN" or not observation.lineage
                    or observation.validity_scope != _scope(binding["context"])
                    or attribute == "person_binding" and value.get("active") is not True):
                return False
        return True

    def _target(self, entity):
        value = self.world.read(entity, "person_binding").value
        return {**{field: value[field] for field in _BINDING_FIELDS}, "target_entity_id": entity,
                "measurement_time_ns": self._bindings[entity]["measured"],
                "expires_ns": value["expires_ns"], "world_revision": self.world.revision,
                "semantic_evidence": True, "follow_target_available": True}

    def invalidate(self, reason="PERSON_BINDING_UNAVAILABLE"):
        for entity in tuple(self._bindings):
            self._invalidate_one(entity, reason)

    def _invalidate_one(self, entity, reason):
        binding = self._bindings.pop(entity)
        old = self.world.read(entity, "person_binding").observation
        if old is not None:
            self.world.observe(entity, "person_binding", {**dict(old.value), "active": False, "reason": reason},
                domain="person_binding", measurement_time_ns=old.measurement_time_ns,
                observation_time_ns=self.clock_ns(), confidence=0.0, source="person_identity:HUMAN",
                lineage=(*old.lineage, reason), sequence=old.sequence, validity_scope=old.validity_scope)

    def completed_person_state(self, person_state):
        if not self._bindings:
            return
        now = self.clock_ns()
        try:
            context, stamp, sequence, tracks = _context(person_state, now)
            visible = _fresh_tracks(tracks, stamp, now, 350_000_000, context[0])
        except ValueError as exc:
            self.invalidate(str(exc))
            return
        for entity, binding in tuple(self._bindings.items()):
            track = visible.get(binding["target_track_id"])
            if (context != binding["context"] or track is None or now >= binding["expires_ns"]
                    or sequence < binding["last_tick"]
                    or track["measurement_monotonic_ns"] < binding["measured"]
                    or not self._publication_current(entity, binding)):
                self._invalidate_one(entity, "PERSON_BINDING_LOST_OR_CHANGED")
                continue
            measured = track["measurement_monotonic_ns"]
            if measured == binding["measured"]:
                if qualified_person_target(self.world.read(entity, "location"),
                        self.world.read(entity, "person_binding"), person_state=person_state, now=now) is None:
                    self._invalidate_one(entity, "PERSON_BINDING_PUBLICATION_LOST_OR_CHANGED")
                continue
            binding.update(measured=measured, expires_ns=min(track["prediction_valid_until_ns"],
                measured+PERSON_OBSERVATION_MAX_AGE_NS), last_tick=sequence)
            try:
                self._publish(entity, binding, track, sequence, now)
            except ValueError:
                self._invalidate_one(entity, "PERSON_BINDING_PUBLICATION_FAILED")

    def validate_target(self, target, *, person_state):
        if not isinstance(target, Mapping):
            raise ValueError("PERSON_TARGET_MUST_BE_OBJECT")
        entity = target.get("target_entity_id")
        if not isinstance(entity, str):
            raise ValueError("PERSON_TARGET_ENTITY_UNAVAILABLE")
        if entity not in self._bindings or target.get("binding_session_id") != self.session_id:
            raise ValueError("PERSON_TARGET_BINDING_REQUIRES_NEW_TEACHING")
        self.completed_person_state(person_state)
        if entity not in self._bindings:
            raise ValueError("PERSON_TARGET_BINDING_LOST")
        result = qualified_person_target(self.world.read(entity, "location"),
            self.world.read(entity, "person_binding"), person_state=person_state, now=self.clock_ns())
        if result is None or any(target.get(field) != result[field] for field in _BINDING_FIELDS):
            self._invalidate_one(entity, "PERSON_TARGET_BINDING_STALE")
            raise ValueError("PERSON_TARGET_BINDING_STALE")
        return result


def validated_bound_reference(robot, target, now):
    """Person capability owns named and anonymous source/track qualification."""
    if target.get("binding_session_id") is not None:
        try:
            validation = robot.execute("person.validate_target", target=target)
            if not isinstance(validation, Mapping) or validation.get("status") != "VALIDATED":
                raise ValueError("TARGET_BINDING_UNPROVEN")
            qualified = validation.get("target")
            if (not isinstance(qualified, Mapping) or any(qualified.get(key) != target.get(key)
                    for key in ("target_entity_id", "target_track_id", "tracker_generation", "vision_generation",
                                "odometry_bridge_generation", "odometry_source_session_id", "odometry_source_pid",
                                "odometry_generation", "binding_session_id"))):
                raise ValueError("TARGET_BINDING_IDENTITY_CHANGED")
            target = dict(qualified)
        except Exception as exc:
            self._node_failure(generation, "TARGET_BINDING_VALIDATION_FAILED:" + type(exc).__name__ + ":" + str(exc))
            return
    try:
        person_state = robot.read("person.state")
        track = qualified_track_reference(target, person_state, now=now)
    except Exception as exc:
        raise ValueError("TARGET_BINDING_STATUS_ERROR:"+type(exc).__name__) from exc
    if track is None:
        raise ValueError("TARGET_BINDING_STALE")
    return {"target_track_id": track["track_id"]}


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
