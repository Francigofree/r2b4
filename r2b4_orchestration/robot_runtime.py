"""Shared host owner for public world knowledge and behavior lifecycle.

This small, robot-specific service reads compact resident status and requests
actions through RobotInterface. V3 never imports it or waits for it. The local
socket carries only public state/behavior requests, never sensor or image data.
"""
from __future__ import annotations

import argparse
import dataclasses
import fcntl
import hashlib
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from collections.abc import Mapping
from collections import deque
from pathlib import Path

from r2b4_orchestration.behavior_system import BehaviorSystem
from r2b4_orchestration.brain_core import BrainCore
from r2b4_orchestration.world_model import PublicWorldModel, WorldQuery, WorldQueryResult
from r2b4_orchestration.semantic_projector import SemanticProjector
from r2b4_orchestration.spatial_service import SpatialQuery, SpatialQueryResult, SpatialService
from r2b4_orchestration.person_identity import PersonIdentity, PersonTeaching
from r2b4_orchestration.person_skills import PERSON_SKILLS, person_behavior_factories, skill_descriptor
from r2b4_orchestration.outcome_learning import OutcomeLearner

from .robot_protocol import SCHEMA, MAX_REQUEST_BYTES, MAX_REPLY_BYTES, socket_path_for
from .hri_audio import HriAudioAdapter
MAX_SKILL_SEMANTIC_EVIDENCE_BYTES = 32_768
READS = frozenset({"robot.state", "world.snapshot", "world.history", "behavior.state", "behavior.history",
                   "brain.state", "brain.history", "spatial.snapshot", "spatial.context", "person.state", "objects.state", "evidence.status", "localization.state", "hri.state"})
QUERIES = frozenset({"world.query", "spatial.query"})
ACTIONS = (HriAudioAdapter.capability_names - {"hri.state"}) | frozenset({"world.observe", "behavior.room_cruise", "behavior.follow_person",
                     "behavior.search_person", "behavior.search_any_person", "behavior.start", "behavior.cancel",
                     "brain.submit", "brain.adopt", "brain.fail", "brain.cancel", "person.teach",
                     "person.validate_target", "spatial.teach_place", "objects.open", "objects.snapshot", "objects.close", "world.save"})
SKILL_ACTIONS = frozenset({"skill.create", "skill.update", "skill.test", "skill.run", "skill.stop", "skill.revoke",
                           "skill.status", "skill.source", "skill.describe", "skill.copy"})
SKILL_READS = frozenset({"skill.list"})
LIFE_ACTIONS = frozenset({"brain.life.start", "brain.life.ready", "brain.life.next", "brain.life.complete",
                          "brain.life.blocked", "brain.life.review", "brain.life.yield", "brain.life.finish", "brain.life.close",
                          "brain.life.abort"})
ACTIONS = ACTIONS | LIFE_ACTIONS


def skill_capabilities(library=None):
    descriptions = {
        "skill.list": "List saved Python skills without importing their code.",
        "skill.create": "Save a new ordinary Python skill with async def run(robot, **parameters).",
        "skill.update": "Save a new source version; the running worker keeps its loaded version.",
        "skill.run": "Start a saved Python skill in a separate interpreter; returns a run_id.",
        "skill.stop": "Revoke and stop a skill and its own canonical motion.",
        "skill.revoke": "Revoke an invocation immediately without waiting for worker cleanup.",
        "skill.status": "Read a run's state, returned result or error; success is program completion.",
        "skill.source": "Read the saved source and its hash for a targeted repair.",
        "skill.describe": "Read skill parameters, level, origin and effects without importing code.",
        "skill.copy": "Copy any skill to a new editable user skill; basic originals are read-only.",
        "skill.test": "Run the skill's optional saved pytest through the canonical launcher; no physical-goal proof.",
        "hri.report": "Queue a passive journal report; receipt is not durable delivery. Read evidence.status for loss/errors.",
    }
    params = {
        "skill.create": {"name": {"type": "string", "required": True}, "source": {"type": "string", "required": True},
                         "description": {"type": "string"}, "test_source": {"type": "string"}},
        "skill.update": {"name": {"type": "string", "required": True}, "source": {"type": "string", "required": True},
                         "description": {"type": "string"}, "test_source": {"type": "string"}},
        "skill.run": {"name": {"type": "string", "required": True}, "parameters": {"type": "object"}},
        "skill.source": {"name": {"type": "string", "required": True}},
        "skill.describe": {"name": {"type": "string", "required": True}},
        "skill.copy": {"name": {"type": "string", "required": True}, "new_name": {"type": "string", "required": True}},
        "skill.status": {"run_id": {"type": "string"}},
        "skill.stop": {"run_id": {"type": "string"}, "reason": {"type": "string"}},
        "skill.revoke": {"run_id": {"type": "string"}, "reason": {"type": "string"}},
        "skill.test": {"name": {"type": "string", "required": True}, "timeout_s": {"type": "number"}},
        "hri.report": {"text": {"type": "string", "required": True}, "destination": {"type": "string"}},
    }
    result = {name: {"name": name, "kind": "read" if name in SKILL_READS else "action",
                     "description": description, "parameters": params.get(name, {}),
                     "result": {"description": "Saved descriptor or invocation state/result."},
                     "supported": True, "available": True, "ready": True, "owner": "host"}
              for name, description in descriptions.items()}
    if library is not None:
        for descriptor in library.list():
            availability = descriptor.get("availability", {})
            result["skill." + descriptor["name"]] = {**descriptor, "name": "skill." + descriptor["name"],
                "skill_name": descriptor["name"], "kind": "action", "owner": "host", "supported": True,
                "available": availability.get("available", True), "ready": availability.get("ready", True)}
    return result


def _jsonable(value: object) -> object:
    if hasattr(value, "to_jsonable"):
        return value.to_jsonable()
    if dataclasses.is_dataclass(value):
        return dataclasses.asdict(value)
    if isinstance(value, (tuple, list)):
        return [_jsonable(item) for item in value]
    return value


def _recv(conn: socket.socket, limit: int) -> dict:
    with conn.makefile("rb") as reader:
        line = reader.readline(limit + 1)
    if not line or len(line) > limit or not line.endswith(b"\n"):
        raise ValueError("public robot message exceeded its bound or was incomplete")
    value = json.loads(line)
    if not isinstance(value, dict):
        raise ValueError("public robot request must be an object")
    return value


def _send(conn: socket.socket, value: object, limit: int) -> None:
    payload = json.dumps(value, allow_nan=False, separators=(",", ":")).encode() + b"\n"
    if len(payload) > limit:
        raise ValueError("public robot message exceeded its bound")
    conn.sendall(payload)


class PublicRobotRemoteError(RuntimeError):
    """A responsive public owner reported an application operation failure."""


class PublicRobotProtocolError(RuntimeError):
    """A connected public owner returned an invalid or incomplete response."""


class PublicRobotClient:
    """Bounded local consumer. Read/start never boots V3 on its own."""

    def __init__(self, root: Path, *, socket_path: Path | None = None, timeout_s: float = 35.0):
        self.root = root.resolve()
        self.socket_path = socket_path or socket_path_for(self.root)
        self.timeout_s = timeout_s
        self._peer_pid = None

    def request(self, operation: str, *, launch: bool = True, timeout_s: float | None = None,
                **arguments: object) -> object:
        # Validate before launching a process or sending any request.
        self._peer_pid = None
        request = {"schema": SCHEMA, "operation": operation, **arguments}
        rendered = json.dumps(request, allow_nan=False).encode()
        if len(rendered) >= MAX_REQUEST_BYTES:
            raise ValueError("public robot request exceeded its bound")
        deadline = time.monotonic() + (self.timeout_s if timeout_s is None else timeout_s)
        conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        conn.settimeout(min(0.5, self.timeout_s))
        try:
            try:
                conn.connect(str(self.socket_path))
            except (FileNotFoundError, ConnectionRefusedError):
                conn.close()
                if not launch:
                    return None
                subprocess.Popen(
                    [sys.executable, "-m", "r2b4_orchestration.robot_runtime", "--root", str(self.root),
                     "--socket", str(self.socket_path)], cwd=self.root, stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    start_new_session=True, close_fds=True,
                )
                while True:
                    conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                    conn.settimeout(0.5)
                    try:
                        conn.connect(str(self.socket_path))
                        break
                    except (FileNotFoundError, ConnectionRefusedError):
                        conn.close()
                        if time.monotonic() >= deadline:
                            raise RuntimeError("PUBLIC_ROBOT_RUNTIME_UNAVAILABLE")
                        time.sleep(0.025)
            if hasattr(socket, "SO_PEERCRED"):
                pid, uid, _ = struct.unpack("3i", conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                if uid != os.getuid():
                    raise PublicRobotProtocolError("public robot owner user mismatch")
                self._peer_pid = pid
            conn.settimeout(max(0.01, deadline - time.monotonic()))
            _send(conn, request, MAX_REQUEST_BYTES)
            try:
                response = _recv(conn, MAX_REPLY_BYTES)
            except ValueError as exc:
                raise PublicRobotProtocolError(str(exc)) from exc
            if response.get("schema") != SCHEMA:
                raise PublicRobotProtocolError("public robot response schema mismatch")
            if response.get("error"):
                raise PublicRobotRemoteError(str(response["error"]))
            return response.get("result")
        finally:
            conn.close()

    def preempt(self, reason: str) -> object:
        try:
            return self.request("preempt", launch=False, reason=reason)
        except (OSError, PublicRobotProtocolError):
            self._terminate_unresponsive_owner()
            raise

    def query(self, query: WorldQuery) -> WorldQueryResult:
        if not isinstance(query, WorldQuery):
            raise TypeError("public world query must be a WorldQuery")
        return WorldQueryResult.from_jsonable(self.request("query", query=query.to_jsonable()))

    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult:
        if not isinstance(query, SpatialQuery):
            raise TypeError("spatial query must be a SpatialQuery")
        return SpatialQueryResult.from_jsonable(self.request("spatial_query", query=query.to_jsonable()))

    def revoke(self, reason: str) -> object:
        try:
            return self.request("revoke", launch=False, timeout_s=0.5, reason=reason)
        except (OSError, PublicRobotProtocolError):
            self._terminate_unresponsive_owner()
            raise

    def _terminate_unresponsive_owner(self) -> None:
        # Fail-closed fallback is limited to the verified peer of this project's
        # public host service. Its command producer also watches this owner PID.
        if self._peer_pid is None:
            return
        try:
            arguments = Path(f"/proc/{self._peer_pid}/cmdline").read_bytes().split(b"\0")
            if (b"r2b4_orchestration.robot_runtime" in arguments
                    and str(self.root).encode() in arguments
                    and str(self.socket_path).encode() in arguments):
                os.kill(self._peer_pid, signal.SIGTERM)
        except (OSError, ValueError):
            pass


class PublicRobotRuntime:
    """One host state owner; all physical realization stays in the backend."""

    def __init__(self, interface: object, *, root: Path | None = None,
                 world: PublicWorldModel | None = None, clock_ns=time.monotonic_ns,
                 observation_hub=None, socket_path: Path | None = None, slam_status_reader=None,
                 object_client_factory=None, hri_audio=None):
        self.interface = interface
        self.measurements = next((adapter for adapter in getattr(interface, "adapters", ())
                                  if adapter.name == "measurements"), None)
        self.root = root
        self.hri_audio = hri_audio if hri_audio is not None else (HriAudioAdapter(root) if root is not None else None)
        self.clock_ns = clock_ns
        self._slam_status_reader = slam_status_reader
        self.world = world or PublicWorldModel(clock_ns=clock_ns)
        self.spatial = SpatialService(self.world, clock_ns=clock_ns)
        self._state_lock = threading.RLock()
        self._storage_lock = threading.Lock()
        self._action_lock = threading.RLock()
        self._generation = 0
        self._last_persist_ns = 0
        self._health_error = None
        self._persisted_revision = -1
        self._evidence_queue = deque(maxlen=256)
        self._evidence_lock = threading.Lock()
        self._evidence_wake = threading.Event()
        self._evidence_stop = threading.Event()
        self._evidence_idle = threading.Event()
        self._evidence_idle.set()
        self._evidence_thread = None
        self._evidence_inflight = 0
        self._evidence_written_sequence = 0
        self._evidence_error = None
        self._evidence_closed = False
        self._storage_pending = False
        self._evidence_sequence = 0
        self._evidence_dropped = 0
        self._reported_evidence_dropped = 0
        self._evidence_producer_id = str(uuid.uuid4())
        self._world_evidence_pending = 0
        self._brain_memory_sequence = 0
        # The host observation plane exists without V3 or capture. Publication
        # only enqueues immutable references; unavailable consumers never own
        # the Brain's lifecycle or determine whether a command can run.
        from v3.observation import ObservationHub
        self.observation_hub = observation_hub if observation_hub is not None else ObservationHub()
        self.world.set_event_sink(self._world_event)
        self.person_identity = PersonIdentity(self.world, clock_ns=clock_ns)
        self._person_client = None
        self._object_client = None
        from .person_client import ObjectClient
        from .object_observation import ObjectObservationAdapter
        self._object_client_factory = object_client_factory or (lambda: ObjectClient(self.root))
        self.object_observation = ObjectObservationAdapter(self._object_client_factory, self.ingest_objects)
        from r2b4_navigation.diagnostics import Nav2ObservationSampler
        self._object_sampler = None if root is None else Nav2ObservationSampler(root, service="following")
        self._person_state = None
        self.learner = OutcomeLearner(self.world, clock_ns=clock_ns)
        from .object_memory import ObjectMemory
        self.object_memory = ObjectMemory(self.world)
        from .localization_recovery import RelocationTrigger
        self._relocation_trigger = RelocationTrigger()
        self._localization_recovery = {"state": "IDLE", "reason": None}
        self._localization_search = None
        self.projector = SemanticProjector(self.world, clock_ns=clock_ns,
            person_identity=self.person_identity, object_memory=self.object_memory)
        self._caller_pid = None
        self._sdk_events = deque(maxlen=128)
        self._sdk_event_sequence = 0
        self._sdk_event_lock = threading.Lock()
        self._skill_motion_run = None
        self._skill_runtime_pids = {}
        self._skill_cleanup_error = None
        self._skill_goals = {}
        self.software = None
        self.skill_library = None
        self.skills = None
        self.skill_observation = None
        if root is not None:
            from .skill_library import SkillLibrary
            from .skill_runtime import SkillRuntime
            from .skill_observation import SkillObservationAdapter
            from .software_interface import SoftwareInterfaceAdapter
            self.skill_library = SkillLibrary(root / "robot_skills")
            self.skills = SkillRuntime(self.skill_library, socket_path or socket_path_for(root),
                                       on_terminal=self._skill_terminal, clock_ns=clock_ns)
            self.skill_observation = SkillObservationAdapter(root, event_sink=self._skill_observation_event)
            self.software = SoftwareInterfaceAdapter(root, interface=interface, event_sink=self._learning_event)
        program_interface = interface
        if hasattr(interface, "adapters"):
            from v3.robot_interface import RobotInterface
            if isinstance(interface, RobotInterface):
                interface.set_observation_sink(self._interface_event, clock_ns=clock_ns)
            program_interface = RobotInterface(
                project_root=root, controller=interface.controller,
                adapters=(*interface.adapters, PublicRobotStateAdapter(self)), upper_runtime=False,
                observation_sink=self._interface_event, clock_ns=clock_ns,
            )
        self.behaviors = BehaviorSystem(program_interface, clock_ns=clock_ns, event_sink=self._behavior_event)
        self.program_interface = program_interface
        from .strategic_explore import StrategicExplore
        self.behaviors.register("strategic_explore", lambda: StrategicExplore(clock_ns=clock_ns))
        for name, factory in person_behavior_factories():
            self.behaviors.register(name, factory)
        self.brain = BrainCore(program_interface, self.behaviors, self.world, clock_ns=clock_ns,
                               event_sink=self._brain_event, execution_lock=self._action_lock)
        if root is not None:
            path = root / "runtime" / "public_world" / "state.json"
            saved = {}
            if path.exists():
                try:
                    if path.stat().st_size > MAX_REPLY_BYTES:
                        raise ValueError("saved world exceeded its bound")
                    saved = json.loads(path.read_text())
                    self.world.restore(saved)
                    if "spatial" in saved:
                        self.spatial.restore(saved["spatial"])
                    if "brain" in saved and self.brain.restore(saved["brain"]):
                        self.interface.stop()
                except (OSError, TypeError, ValueError, KeyError) as exc:
                    self._health_error = f"WORLD_RESTORE_FAILED:{type(exc).__name__}:{exc}"

            from .world_memory import WorldMemoryArchive
            self.world.memory_archive = WorldMemoryArchive(path.with_name("memory.sqlite3"))
            self.world.memory_archive.dropped = saved.get("memory_archive", {}).get("dropped", 0)
            self.world.memory_archive.seed(self.world)

        if root is not None:
            self._evidence_thread = threading.Thread(target=self._journal_loop,
                name="public-journal", daemon=True)
            self._evidence_thread.start()

    def _evidence(self, record: Mapping[str, object]) -> None:
        if self.root is None:
            return
        directory = self.root / "runtime" / "public_world"
        directory.mkdir(parents=True, exist_ok=True)
        with (directory / "events.ndjson").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")

    def _event_record(self, kind: str, value: object) -> dict[str, object]:
        self._evidence_sequence += 1
        return {"schema": SCHEMA, "kind": kind, "publication_time_ns": self.clock_ns(),
                "clock_epoch": self.world.clock_epoch, "value": _jsonable(value),
                "producer_id": self._evidence_producer_id, "event_sequence": self._evidence_sequence,
                "evidence_dropped": self._evidence_dropped}

    def _queue_evidence(self, kind: str, value: object, *, world_input: bool = False) -> int | None:
        # Publish independently of journal/capture storage. The generic hub
        # neither serializes the payload nor invokes consumers synchronously.
        try:
            self.observation_hub.publish(value, topic="r2b4." + kind)
        except Exception:
            pass
        with self._evidence_lock:
            if (self._evidence_closed or len(self._evidence_queue) == self._evidence_queue.maxlen
                    or world_input and self._world_evidence_pending >= 4):
                self._evidence_sequence += 1
                self._evidence_dropped += 1
                self._health_error = "PUBLIC_RUNTIME_EVIDENCE_OVERFLOW"
                return None
            self._evidence_idle.clear()
            self._evidence_queue.append(self._event_record(kind, value))
            if world_input:
                self._world_evidence_pending += 1
            sequence = self._evidence_sequence
        self._evidence_wake.set()
        return sequence

    def _world_event(self, event: object) -> None:
        brain = getattr(self, "brain", None)
        if brain is not None:
            brain.notify("WORLD_FACT_UPDATED")
        self._queue_evidence("observation", event)
        self._sdk_event("world", event)

    def _behavior_event(self, event: object) -> None:
        # Revocation and STOP never wait for filesystem evidence writes.
        brain = getattr(self, "brain", None)
        if brain is not None:
            brain.notify("BEHAVIOR_UPDATED")
        self._queue_evidence("behavior", event)
        self._sdk_event("behavior", event)

    def _brain_event(self, event: object) -> None:
        self._queue_evidence("brain", event)
        self._sdk_event("brain", event)

    def _interface_event(self, event: object) -> None:
        self._queue_evidence("interface", event)
        self._sdk_event("interface", event)

    def _learning_event(self, event: str, fields: Mapping[str, object]) -> None:
        # Learning is upper-host evidence. The existing follower delivers these
        # transitions at every capture rate without returning them to control.
        value = {"measurement_time_ns": self.clock_ns(), **fields, "event_type": event}
        self._queue_evidence("learning", value)
        self._sdk_event("learning", value)

    def _bounded_skill_result(self, result):
        # This runs in the upper host, never the control interpreter. The owning
        # SDK returns semantic pages/file references; large custom skill returns
        # cannot silently make an unbounded journal/capture payload.
        encoded = json.dumps(result, allow_nan=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
        complete = len(encoded) <= MAX_SKILL_SEMANTIC_EVIDENCE_BYTES
        digest = hashlib.sha256(encoded).hexdigest()
        value = json.loads(encoded) if complete else {"omitted": True, "reason": "SKILL_SEMANTIC_EVIDENCE_BOUND",
            "sha256": digest, "serialized_bytes": len(encoded)}
        if not complete and isinstance(result, Mapping):
            value["references"] = {name: item for name in ("clip_results", "output", "source_path")
                                   if isinstance(item := result.get(name), str) and len(item) <= 4096}
        # The declared hash/reference scope is intentional, not transport loss.
        # A consumer requiring the complete large return must obtain it from
        # the original invocation result and verify this digest independently.
        return {"result": value, "result_inline": complete,
                "result_scope": "full" if complete else "hash_and_references",
                "result_sha256": digest, "result_size_bytes": len(encoded)}

    def _skill_observation_event(self, action, result, *, invocation_id=None):
        # Admission is checked after the owning edge replied. A revoked worker
        # cannot resurrect observer demand or attach new evidence to an old run.
        with self._state_lock:
            if invocation_id is not None:
                if self.skills is None or not self.skills.accepts(invocation_id):
                    self.skill_observation.close_invocation(invocation_id)
                    raise RuntimeError("SKILL_INVOCATION_REVOKED")
                state = self.skills.status(invocation_id)
            else:
                state = {}
            event = {"action": action, "delivery_scope": "delivered_to_skill" if invocation_id else "delivered_to_client",
                "run_id": invocation_id, "source_hash": state.get("source_hash"),
                "generation": state.get("generation"), "revision": state.get("revision"),
                **self._skill_goals.get(invocation_id, {}), **self._bounded_skill_result(result)}
            self._queue_evidence("skill_observation", event)

    def _skill_evidence(self, state, *, event_type, cleanup_error=None, runtime_pid=None):
        event = {key: state.get(key) for key in ("run_id", "name", "state", "source_hash", "generation",
                 "revision", "started_ns", "finished_ns", "error", "returncode")}
        event.update(event_type=event_type, measurement_time_ns=state.get("finished_ns") or state.get("started_ns"),
                     goal_satisfaction="UNASSESSED", **self._skill_goals.get(state["run_id"], {}))
        if event_type == "skill_terminal":
            returned = state.get("result")
            event.update(self._bounded_skill_result(returned))
            if isinstance(returned, Mapping):
                for name in ("status", "reason", "success"):
                    value = returned.get(name)
                    if value is None or type(value) is bool or isinstance(value, str) and len(value) <= 1024:
                        event["reported_" + name] = value
            event["cleanup_status"] = "FAILED" if cleanup_error else "COMPLETED"
            event["cleanup_error"] = cleanup_error
            if runtime_pid is not None:
                event.update(owned_runtime_pid=runtime_pid, runtime_cleanup="PENDING")
        self._queue_evidence("skill", event)

    def _sdk_event(self, producer: str, event: object) -> None:
        # Only bounded immutable references are enqueued on producer callbacks.
        with self._sdk_event_lock:
            self._sdk_event_sequence += 1
            self._sdk_events.append((self._sdk_event_sequence, producer, event))

    def events(self, *, after_sequence=0, kinds=None, limit=32):
        if type(after_sequence) is not int or after_sequence < 0 or type(limit) is not int or not 1 <= limit <= 64:
            raise ValueError("invalid event cursor or page limit")
        if kinds is not None and (not isinstance(kinds, list) or any(not isinstance(k, str) for k in kinds)):
            raise ValueError("event kinds must be a list of producer names")
        with self._sdk_event_lock:
            rows = list(self._sdk_events)
            latest = self._sdk_event_sequence
        first = rows[0][0] if rows else latest + 1
        selected = [(seq, producer, value) for seq, producer, value in rows
                    if seq > after_sequence and (kinds is None or producer in kinds)]
        page = selected[:limit]
        return {"events": [{"sequence": seq, "producer": producer, "event": _jsonable(value)}
                            for seq, producer, value in page],
                "latest_sequence": latest,
                "next_sequence": page[-1][0] if len(selected) > limit else latest,
                "lost_events": max(0, first - after_sequence - 1)}

    def capabilities(self):
        catalog = self.interface.capabilities()
        items = dict(catalog.get("capabilities", {}))
        host = PublicRobotStateAdapter(self).capabilities()
        items.update(host)
        return {**catalog, "capabilities": items, "host_capabilities": list(host)}

    def _skill_terminal(self, state):
        run_id = state["run_id"]
        if self.hri_audio is not None:
            self.hri_audio.close_invocation(run_id)
        # Completion/error revokes further calls. A Python return never leaves
        # an accepted continuous command running without its invocation owner.
        cleanup_error = None
        try:
            if self._skill_motion_run == run_id:
                self.behaviors.revoke("SKILL_TERMINAL:" + state["state"])
                self.interface.stop()
                with self._action_lock:
                    if self._skill_motion_run == run_id:
                        self.interface.stop()
                        self._skill_motion_run = None
        except Exception as exc:
            self._skill_cleanup_error = "SKILL_CANONICAL_STOP_FAILED:" + type(exc).__name__
            self._health_error = self._skill_cleanup_error
            cleanup_error = self._skill_cleanup_error
            raise
        finally:
            # A revoked request can still be unwinding. Its finally block must
            # identify a runtime it started before terminal cleanup can own it.
            with self._action_lock:
                try:
                    try:
                        if self.skill_observation is not None:
                            self.skill_observation.close_invocation(run_id)
                    finally:
                        if self.measurements is not None:
                            try:
                                self.measurements.close_invocation(run_id)
                            finally:
                                self.object_observation.close_invocation(run_id)
                        else:
                            self.object_observation.close_invocation(run_id)
                except Exception as exc:
                    cleanup_error = cleanup_error or f"SKILL_OBSERVATION_CLOSE_FAILED:{type(exc).__name__}:{exc}"
                    self._skill_cleanup_error = cleanup_error
                    self._health_error = cleanup_error
                    raise
                finally:
                    runtime_pid = self._skill_runtime_pids.get(run_id)
                    try:
                        self._sdk_event("skill", state)
                        with self._state_lock:
                            self._skill_evidence(state, event_type="skill_terminal", cleanup_error=cleanup_error,
                                                 runtime_pid=runtime_pid)
                    except Exception as exc:
                        self._health_error = "SKILL_TERMINAL_EVIDENCE_FAILED:" + type(exc).__name__
                    try:
                        self._shutdown_skill_runtime(run_id, state)
                    finally:
                        with self._state_lock:
                            self._skill_goals.pop(run_id, None)
                        self.brain.notify("SKILL_UPDATED")

    def _skill_runtime_status(self):
        try:
            status = self.interface.read("operator.status")
        except (OSError, RuntimeError, ValueError, KeyError):
            return {}
        return status if isinstance(status, Mapping) else {}

    def _remember_skill_runtime(self, run_id, before, start_identity):
        created = getattr(getattr(self.interface, "controller", None), "runtime_start_identity", None)
        if created is None or created == start_identity:
            return
        pid = created[1]
        owned = self._skill_runtime_pids.get(run_id)
        if (type(pid) is int and pid > 0 and (before.get("runtime_running") is False
                or owned is not None and before.get("runtime_pid") == owned)):
            self._skill_runtime_pids[run_id] = pid

    def _shutdown_skill_runtime(self, run_id, state):
        pid = self._skill_runtime_pids.get(run_id)
        if pid is None:
            return
        outcome, error = "RELEASED", None
        try:
            # Reuse the existing cross-process operator transaction. A manual
            # replacement cannot slip between the identity check and shutdown.
            with self.interface.controller.operator_transition():
                current = self._skill_runtime_status()
                if current.get("runtime_running") is True and current.get("runtime_pid") == pid:
                    self.interface.execute("operator.runtime.stop")
                    outcome = "STOPPED"
                elif current.get("runtime_running") not in {True, False}:
                    raise RuntimeError("SKILL_RUNTIME_STATUS_UNAVAILABLE")
        except Exception as exc:
            outcome = "FAILED"
            error = "SKILL_RUNTIME_SHUTDOWN_FAILED:" + type(exc).__name__
            self._skill_cleanup_error = self._health_error = error
            raise
        finally:
            self._skill_runtime_pids.pop(run_id, None)
            try:
                self._queue_evidence("skill", {"event_type": "skill_runtime_cleanup", "run_id": run_id,
                    "source_hash": state.get("source_hash"), "owned_runtime_pid": pid,
                    "runtime_cleanup": outcome, "cleanup_error": error, "measurement_time_ns": self.clock_ns()})
                self._flush_evidence()
            except Exception as exc:
                self._health_error = "SKILL_TERMINAL_EVIDENCE_FAILED:" + type(exc).__name__

    def close(self):
        self.preempt("HOST_CLOSED")
        if self.hri_audio is not None:
            self.hri_audio.close()
        if self._person_client is not None:
            self._person_client.close()
        if self._object_client is not None:
            self._object_client.close()
        self.object_observation.close()
        self.spatial.close()
        if self.skills is not None:
            self.skills.close()
        if self.skill_observation is not None:
            self.skill_observation.close()
        if self.measurements is not None:
            self.measurements.close()
        # All production resources are released. A stuck writer is abandoned;
        # daemon I/O never owns host exit or the next invocation.
        with self._evidence_lock:
            self._evidence_closed = True
        self._storage_pending = True
        self._evidence_stop.set()
        self._evidence_wake.set()
        if self._evidence_thread is not None:
            self._evidence_thread.join(timeout=.05)
            if self._evidence_thread.is_alive():
                self._evidence_error = "EVIDENCE_CLOSE_INCOMPLETE"

    def dispatch(self, request):
        """The socket and in-process clients use the same public owner routes."""
        if request.get("schema", SCHEMA) != SCHEMA:
            raise ValueError("public robot request schema mismatch")
        operation = request.get("operation")
        invocation = request.get("invocation_id")
        stopping = operation in {"stop", "preempt", "revoke"} or request.get("action") == "v3.command.stop"
        if invocation is not None and not stopping and (self.skills is None or not self.skills.accepts(invocation)):
            raise RuntimeError("SKILL_INVOCATION_REVOKED")
        if operation == "capabilities":
            return self.capabilities()
        if operation == "read":
            resource = request.get("resource")
            return self.read(resource) if resource in READS | SKILL_READS else self.interface.read(resource)
        if operation == "query":
            return self.query(WorldQuery.from_jsonable(request.get("query"))).to_jsonable()
        if operation == "spatial_query":
            return self.spatial_query(SpatialQuery.from_jsonable(request.get("query"))).to_jsonable()
        if operation == "events":
            return self.events(after_sequence=request.get("after_sequence", 0),
                               kinds=request.get("kinds"), limit=request.get("limit", 32))
        if operation in {"preempt", "stop"}:
            return self.preempt(str(request.get("reason", "STOP")))
        if operation == "revoke":
            return self.revoke(str(request.get("reason", "STOP")))
        if operation not in {"execute", "call"}:
            raise ValueError("unknown public robot operation")
        action, params = request.get("action"), request.get("parameters", {})
        if not isinstance(action, str) or not isinstance(params, Mapping):
            raise ValueError("action and parameters required")
        if action == "v3.command.stop":
            if params:
                raise ValueError("STOP accepts no parameters")
            return self.preempt("STOP")
        if self.hri_audio is not None and action in self.hri_audio.capability_names:
            try:
                result = self.hri_audio.call(action, dict(params), invocation_id=invocation)
            except (OSError, RuntimeError) as exc:
                if invocation is not None and action in {"hri.speak", "hri.job"}:
                    # A lost submission receipt may already have played. Only
                    # an explicit BUSY rejection proves that retry is safe.
                    failed = {"status": "REJECTED" if str(exc).removeprefix("RuntimeError:") == "HRI_AUDIO_BUSY"
                              else "UNCONFIRMED", "error": str(exc)[:256]}
                    self.brain.life_audio(invocation, action, params, failed, request.get("activity_id"))
                    self._queue_evidence("skill_audio", {"run_id": invocation, "action": action,
                        "parameters": dict(params), "result": failed})
                raise
            if invocation is not None and not self.skills.accepts(invocation):
                self.hri_audio.close_invocation(invocation)
                raise RuntimeError("SKILL_INVOCATION_REVOKED")
            if invocation is not None and (action == "hri.speak" or action == "hri.job" and result.get("status") in {"PLAYED", "FAILED", "TIMEOUT"}):
                self._queue_evidence("skill_audio", {"run_id": invocation, "action": action,
                    "parameters": dict(params), "result": result})
            if invocation is not None:
                self.brain.life_audio(invocation, action, params, result, request.get("activity_id"))
            return result
        if self.measurements is not None and action in self.measurements.capability_names:
            result = self.measurements.call(action, dict(params), invocation_id=invocation)
            if invocation is not None and not self.skills.accepts(invocation):
                self.measurements.close_invocation(invocation)
                raise RuntimeError("SKILL_INVOCATION_REVOKED")
            if invocation is not None and action == "measurements.snapshot":
                if self.brain.life_measurement(invocation, result, request.get("activity_id")):
                    self._queue_evidence("life_measurement", {"run_id": invocation, "snapshot": result})
            return result
        if action in self.object_observation.capability_names:
            try:
                result = self.object_observation.call(action, dict(params), invocation_id=invocation)
            except (OSError, RuntimeError, ValueError) as exc:
                if invocation is not None and self.brain.life_environment(invocation, error=str(exc)):
                    self._queue_evidence("life_perception", {"run_id": invocation, "error": str(exc)[:256]})
                raise
            if invocation is not None and not self.skills.accepts(invocation):
                self.object_observation.close_invocation(invocation)
                raise RuntimeError("SKILL_INVOCATION_REVOKED")
            if invocation is not None and action == "objects.snapshot":
                visit_target = None
                try:
                    goal = self.brain._life_goal(invocation)
                    activity = dict(goal.life).get("activity") or {}
                    if activity.get("type") == "home_object_inspection":
                        visit_target = self.object_memory.visit_target(activity.get("target_evidence") or {})
                except RuntimeError:
                    pass
                if self.brain.life_environment(invocation, result, visit_target=visit_target):
                    self._queue_evidence("life_perception", {"run_id": invocation, "snapshot": result,
                        "visit_target": visit_target})
            return result
        if self.skill_observation is not None and action in self.skill_observation.capability_names:
            result = self.skill_observation.call(action, dict(params), invocation_id=invocation)
            # An open request that raced revocation must release its new demand.
            if invocation is not None and not self.skills.accepts(invocation):
                self.skill_observation.close_invocation(invocation)
                raise RuntimeError("SKILL_INVOCATION_REVOKED")
            return result
        if self.software is not None and action in self.software.capability_names:
            return self.software.execute(action, **params)
        if action == "hri.report":
            return self.execute(action, params)
        if action in LIFE_ACTIONS:
            return self._life_action(invocation, action, dict(params))
        if invocation is not None and action.startswith("behavior."):
            return self._skill_action(invocation, action, params, activity_id=request.get("activity_id"))
        if action in ACTIONS | SKILL_ACTIONS or action.startswith("skill."):
            if invocation is not None and (action == "skill.run" or
                    action.startswith("skill.") and action not in SKILL_ACTIONS):
                raise RuntimeError("NESTED_SKILL_RUN_USE_SDK_INVOKE")
            return self.execute(action, params)
        if invocation is not None:
            return self._skill_action(invocation, action, params, activity_id=request.get("activity_id"))
        # Ordinary manual requests retain the RobotInterface preemption rules.
        if action.startswith(("v3.command.", "operator.", "motion.")):
            generation = self._replace_intent("PREEMPTED_BY:" + action)
            with self._action_lock:
                with self._state_lock:
                    if generation != self._generation:
                        raise RuntimeError("manual action revoked before admission")
                self.interface.stop()
                with self._state_lock:
                    if generation != self._generation:
                        raise RuntimeError("manual action revoked before admission")
                result = self.interface.execute(action, **params)
                with self._state_lock:
                    revoked = generation != self._generation
                if revoked:
                    self.interface.stop()
                    raise RuntimeError("manual action revoked during execution")
                return result
        return self.interface.execute(action, **params)

    def _life_action(self, run_id, action, params):
        # A policy request has the same revocable invocation as its child skills.
        # The worker cannot provide readiness, outcomes or another owner's ID.
        with self._action_lock:
            if self.skills is None or run_id is None or not self.skills.accepts(run_id):
                raise RuntimeError("LIFE_REQUIRES_ACTIVE_SKILL_INVOCATION")
            invocation = self.skills.status(run_id)
            if action == "brain.life.start":
                if set(params) - {"exercise_motion", "activity_s", "observe_environment", "announce", "program", "target"}:
                    raise ValueError("unknown life parameters")
                from .life_policy import require_current_sources
                require_current_sources()
                with self._state_lock:
                    if not self.skills.accepts(run_id):
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    return self.brain.start_life(run_id, invocation.get("source_hash"),
                        skill=invocation["name"], **params)
            home = dict(self.brain._life_goal(run_id).life).get("mode") == "home"
            if action in {"brain.life.next", "brain.life.ready"}:
                if params:
                    raise ValueError("life.next accepts no parameters")
                goal = self.brain._life_goal(run_id)
                status = self.interface.read("v3.status") if dict(goal.life)["exercise_motion"] else None
                origin = origin_context = origin_runtime = None
                if action == "brain.life.ready" and home and goal.origin is None:
                    from .life_policy import navigation_readiness
                    if navigation_readiness(status)["ready"] and dict(goal.life).get("sensor_evidence"):
                        from .goal_origin import capture_goal_origin
                        origin = capture_goal_origin(self.interface, self.clock_ns)
                        origin_context = self.spatial.qualify_run_origin(origin)
                        self._queue_evidence("home_origin", {"run_id": run_id,
                            "origin": origin.to_jsonable(), "context": origin_context})
                        # Capturing the origin includes canonical STOP, which
                        # may wait. Read readiness after that work, preserving
                        # the original origin and its completed pose context.
                        status = self.interface.read("v3.status")
                        origin_runtime = self.interface.read("operator.status")
                self._queue_evidence("life_input", {"run_id": run_id, "action": action, "status": status})
                if origin is not None and (origin_runtime.get("runtime_running") is not True
                        or origin_runtime.get("runtime_pid") != origin.runtime_pid
                        or origin_runtime.get("capture_mode") != origin.capture_mode
                        or origin_runtime.get("capture_hz") != origin.capture_hz):
                    raise RuntimeError("HOME_ORIGIN_RUNTIME_CHANGED")
                with self._state_lock:
                    if not self.skills.accepts(run_id):
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    if action == "brain.life.ready":
                        return self.brain.ready_life(run_id, status, self._localization_search,
                            origin=origin, origin_context=origin_context)
                    from .life_policy import spatial_opportunities
                    spatial = self.spatial.query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
                    context = self.spatial.context_snapshot()
                    memory = spatial_opportunities(spatial, context, self.clock_ns())
                    fact = self.world.read("life:experience", "activities")
                    memory.update(clock_epoch=self.world.clock_epoch,
                        episodes=fact.to_jsonable()["value"].get("episodes", []) if fact.observation else [])
                    if home:
                        self._home_memory(run_id, memory)
                    from .outcome_learning import read_learning_snapshot
                    learned = read_learning_snapshot(self.world)
                    memory["learning"] = {"snapshot_id": learned.snapshot_id, "methods": learned.methods}
                    # Remember an anchor only at an idle, qualified decision boundary,
                    # after self-check. SpatialService remains the sole pose/map owner.
                    life = dict(self.brain._life_goal(run_id).life)
                    from v3.resident_status import stop_is_acknowledged
                    if (not home and life.get("autonomous_started_ns") and memory["qualified"]
                            and life["exercise_motion"] and stop_is_acknowledged(status)):
                        pose = context["global_pose"]
                        stamp = context.get("status_time_ns")
                        if (type(stamp) is int and 0 <= self.clock_ns()-stamp < 500_000_000
                                and not any(p["distance_m"] < .75 for p in memory["places"])
                                and not spatial.get("truncated")):
                            key = (context["persistent_map"]["map_id"], round(pose["x_m"]), round(pose["y_m"]))
                            identifier = "place:life:"+hashlib.sha256(repr(key).encode()).hexdigest()[:16]
                            anchor = self.spatial.remember_place(entity_id=identifier,
                                name="Önállóan megjegyzett hely", request_id=identifier)
                            self._queue_evidence("life_place", {"run_id": run_id, "place": anchor,
                                "context": context})
                            spatial = self.spatial.query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
                            memory.update(spatial_opportunities(spatial, context, self.clock_ns()))
                    self._queue_evidence("life_memory_input", {"run_id": run_id, "spatial": spatial,
                        "context": context, "experience": fact.to_jsonable()})
                    choice = self.brain.next_life_activity(run_id, status, memory)
                    self._skill_goals[run_id] = {"goal_id": choice["goal_id"],
                        "subtask_id": choice["goal_id"] + ":activity:" + choice["activity_id"],
                        "decision_id": choice["decision_id"]}
                    return choice
            if action in {"brain.life.review", "brain.life.yield"}:
                if ("activity_id" not in params or set(params) - ({"activity_id", "speech_available"}
                        if action == "brain.life.review" else {"activity_id"})):
                    raise ValueError("life review/yield requires activity_id")
                status = self.interface.read("v3.status")
                self._queue_evidence("life_input", {"run_id": run_id, "action": action,
                    "activity_id": params["activity_id"], "status": status,
                    **({"speech_available": params.get("speech_available", False)}
                       if action == "brain.life.review" else {})})
                with self._state_lock:
                    if not self.skills.accepts(run_id):
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    if action == "brain.life.yield":
                        return self.brain.interrupted_life_activity(run_id, status=status, **params)
                    from .life_policy import spatial_opportunities
                    spatial = self.spatial.query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
                    context = self.spatial.context_snapshot()
                    memory = spatial_opportunities(spatial, context, self.clock_ns())
                    fact = self.world.read("life:experience", "activities")
                    memory.update(clock_epoch=self.world.clock_epoch,
                        episodes=fact.to_jsonable()["value"].get("episodes", []) if fact.observation else [])
                    if home:
                        self._home_memory(run_id, memory)
                    self._queue_evidence("life_memory_input", {"run_id": run_id, "spatial": spatial,
                        "context": context, "experience": fact.to_jsonable()})
                    result = self.brain.review_life_activity(run_id, status=status, memory_context=memory, **params)
                if result["status"] == "YIELD":
                    # The pending-yield marker closes positive admission before
                    # revocation. Child cleanup is acknowledged separately.
                    self.behaviors.revoke("LIFE_REPLAN")
                    self.interface.stop()
                return result
            if action in {"brain.life.complete", "brain.life.blocked"}:
                if set(params) != {"activity_id"}:
                    raise ValueError("life outcome requires activity_id")
                status = None
                if action == "brain.life.blocked":
                    status = self.interface.read("v3.status")
                    self._queue_evidence("life_input", {"run_id": run_id, "action": action,
                        "activity_id": params["activity_id"], "status": status})
                with self._state_lock:
                    if not self.skills.accepts(run_id):
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    if action == "brain.life.blocked":
                        return self.brain.blocked_life_activity(run_id, status=status, **params)
                    result = self.brain.complete_life_activity(run_id, **params)
                activity = result["life"].get("activity") or {}
                if home and activity.get("type") == "home_object_named":
                    self.spatial.sync_world()
                    if not self._persist(force=True):
                        raise RuntimeError("HOME_VISIT_MEMORY_NOT_DURABLE")
                    result["durability"] = "SAVED"
                return result
            if action == "brain.life.close":
                if set(params) != {"timeout_s"}:
                    raise ValueError("life.close requires timeout_s")
                with self._state_lock:
                    if not self.skills.accepts(run_id):
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    return self.brain.close_life(run_id, params["timeout_s"])
            aborted = action == "brain.life.abort"
            if aborted:
                if (set(params) != {"execution_id", "reason"}
                        or params["execution_id"] != dict(self.brain._life_goal(run_id).life).get("execution_id")):
                    raise RuntimeError("LIFE_EXECUTION_IDENTITY_MISMATCH")
            elif params:
                raise ValueError("life.finish accepts no parameters")
            if self._skill_motion_run == run_id:
                self.behaviors.revoke("LIFE_WINDOW_ENDED")
                self.interface.stop()
                self._skill_motion_run = None
            with self._state_lock:
                if not self.skills.accepts(run_id):
                    raise RuntimeError("SKILL_INVOCATION_REVOKED")
                return self.brain.finish_life(run_id, aborted=aborted)

    def _home_memory(self, run_id, memory):
        fact = self.world.read("home:run:" + run_id, "visits")
        memory["home_attempts"] = fact.to_jsonable()["value"].get("attempts", []) if fact.observation else []
        for obj in memory["objects"]:
            obj["stationary"] = self.object_memory.stationary_track(obj, self.clock_ns())

    def _skill_action(self, run_id, action, parameters, *, activity_id=None):
        physical = action.startswith(("v3.command.", "operator.", "behavior.", "motion."))
        with self._action_lock:
            if not self.skills.accepts(run_id):
                raise RuntimeError("SKILL_INVOCATION_REVOKED")
            if physical:
                primary = self.brain.snapshot()["primary_goal"]
                if (primary and primary.get("skill_run_id") == run_id and primary.get("life")):
                    life = primary["life"]
                    activity = life.get("activity") or {}
                    preparing = (action == "motion.prepare" and activity_id is None
                                 and life["phase"] == "READY" and not activity)
                    if (life.get("closing") and self.clock_ns() >= life["closing_deadline_ns"]
                            and action != "behavior.cancel"):
                        raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
                    if not preparing and (activity_id != activity.get("activity_id") or activity_id is None
                            or life["phase"] != "ACTIVE"
                            or life.get("yield_request") and action != "behavior.cancel"):
                        raise RuntimeError("LIFE_ACTIVITY_REQUEST_REVOKED")
            before = self._skill_runtime_status() if physical else {}
            start_identity = getattr(getattr(self.interface, "controller", None), "runtime_start_identity", None) if physical else None
            try:
                params = dict(parameters)
                if action.startswith("behavior."):
                    if action == "behavior.cancel":
                        self.behaviors.revoke(params.get("reason", "SKILL_CANCEL"))
                        return self.interface.stop()
                    name = params.pop("name", None) if action == "behavior.start" else action.removeprefix("behavior.")
                    if name == "return_to_origin":
                        if any(key.startswith("origin") for key in params):
                            raise ValueError("origin is resolved by the Brain owner")
                        goal = self.brain._life_goal(run_id)
                        if not dict(goal.life).get("closing") or dict(goal.life)["activity"]["skill"] != "return_to_origin":
                            raise RuntimeError("HOME_RETURN_NOT_SELECTED")
                        if goal.origin is None:
                            raise RuntimeError("GOAL_ORIGIN_UNAVAILABLE")
                        params.update({"origin_" + key: value for key, value in goal.origin.to_jsonable().items()})
                    duration = params.pop("max_duration_s", 300.0)
                    if name == "return_to_origin":
                        remaining = (dict(goal.life)["closing_deadline_ns"] - self.clock_ns()) / 1e9
                        if remaining <= 0:
                            raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
                        duration = min(duration, remaining)
                        params["session_watchdog_s"] = min(params.get("session_watchdog_s", remaining), remaining)
                    completion_on_duration = params.pop("completion_on_duration", False)
                    if self.behaviors.active:
                        raise RuntimeError("active behavior must be explicitly cancelled")
                    params["session_owner_pid"] = os.getpid()
                    params.setdefault("session_watchdog_s", duration)
                    self._skill_motion_run = run_id
                    # A skill most atveszi a viselkedes tulajdonjogat.
                    # A korabbi kulso CLI tulajdonos nem ervenyes erre a skillre.
                    with self._state_lock:
                        self._caller_pid = None
                    state = self.behaviors.start(name, params, max_duration_s=duration,
                                                 completion_on_duration=completion_on_duration,
                                                 lineage=self._skill_goals.get(run_id))
                    self.brain.life_behavior(run_id, state)
                    if not self.skills.accepts(run_id):
                        self.behaviors.revoke("SKILL_INVOCATION_REVOKED")
                        self.interface.stop()
                        raise RuntimeError("SKILL_INVOCATION_REVOKED")
                    return state.to_jsonable()
                if physical:
                    if self.behaviors.active:
                        self.behaviors.revoke("SKILL_MOTION_REPLACED")
                        self.interface.stop()
                    self._skill_motion_run = run_id
                    if action.startswith("v3.command.") or action.startswith("motion.") and action not in {"motion.prepare", "motion.release"}:
                        params["session_owner_pid"] = os.getpid()
                result = self.interface.execute(action, **params)
                if physical and not self.skills.accepts(run_id):
                    self.interface.stop()
                    raise RuntimeError("SKILL_INVOCATION_REVOKED")
                if physical and isinstance(result, Mapping) and result.get("status") == "COMPLETED":
                    self._skill_motion_run = None
                return result
            finally:
                if physical:
                    # Keep the runtime across completed phases, and remember a
                    # successful startup even when admission or execution fails.
                    self._remember_skill_runtime(run_id, before, start_identity)

    def world_input_evidence(self, snapshot: Mapping[str, object]) -> None:
        # Only behavior inputs are recorded here; ordinary UI state reads do not
        # generate repeated evidence. Keep the public, compact semantic snapshot
        # so an intent's world revision remains reconstructable after supersede.
        self._queue_evidence("world_input", snapshot, world_input=True)

    def _flush_evidence(self) -> None:
        """Request a passive drain; never wait for journal I/O."""
        self._evidence_wake.set()

    def evidence_status(self):
        with self._evidence_lock:
            return {"queued": len(self._evidence_queue), "inflight": self._evidence_inflight,
                    "dropped": self._evidence_dropped,
                    "written_sequence": self._evidence_written_sequence,
                    "last_sequence": self._evidence_sequence,
                    "error": self._evidence_error,
                    "integrity": "INCOMPLETE" if self._evidence_dropped or self._evidence_error else "OK"}

    def _journal_loop(self):
        while True:
            self._evidence_wake.wait()
            self._evidence_wake.clear()
            try:
                self._write_evidence_batch()
                if self._storage_pending:
                    self._storage_pending = False
                    self._persist(force=self._evidence_stop.is_set())
            except Exception as exc:
                self._evidence_error = self._health_error = f"EVIDENCE_WRITE_FAILED:{type(exc).__name__}:{exc}"
            if self._evidence_stop.is_set():
                return

    def _write_evidence_batch(self):
        # Only the passive writer takes a batch. No production lock is retained
        # across encoding, append or filesystem waits.
        with self._evidence_lock:
            events = list(self._evidence_queue)
            self._evidence_queue.clear()
            self._world_evidence_pending = 0
            if self._evidence_dropped != self._reported_evidence_dropped:
                events.append(self._event_record("evidence_loss", {"dropped": self._evidence_dropped}))
                self._reported_evidence_dropped = self._evidence_dropped
            self._evidence_inflight = len(events)
        for index, event in enumerate(events):
            try:
                self._evidence(event)
            except Exception as exc:
                with self._evidence_lock:
                    self._evidence_dropped += len(events) - index
                self._evidence_error = self._health_error = f"EVIDENCE_WRITE_FAILED:{type(exc).__name__}:{exc}"
                break
            else:
                self._evidence_written_sequence = event["event_sequence"]
        with self._evidence_lock:
            self._evidence_inflight = 0
            if not self._evidence_queue:
                self._evidence_idle.set()

    def ingest_status(self, status: Mapping[str, object], *, runtime_pid: object = None,
                      vision_status: Mapping[str, object] | None = None,
                      slam_status: Mapping[str, object] | None = None) -> None:
        """Consume completed status; preserve source times, frame and session."""
        self.spatial.completed_status(status, runtime_pid=runtime_pid, slam_status=slam_status)
        self.projector.completed_status(status, runtime_pid=runtime_pid, vision_status=vision_status,
                                       persistent_map=self.spatial.persistent_map)
        self.spatial.sync_world()

    def ingest_objects(self, state):
        with self._state_lock:
            self.projector.completed_object_state(state)
            self.spatial.completed_object_state(state)
            self.spatial.sync_world()

    def poll(self) -> None:
        try:
            status = self.interface.read("v3.status")
        except (RuntimeError, OSError, ValueError):
            status = None
        runtime_pid = None
        if isinstance(status, Mapping):
            try:
                runtime_pid = self.interface.read("operator.status").get("runtime_pid")
            except (RuntimeError, OSError, ValueError, AttributeError):
                pass
        person_state = None
        if self._person_client is not None or self.person_identity.has_bindings:
            try:
                person_state = self._person_context()
            except (RuntimeError, OSError, ValueError, KeyError):
                pass
        slam_status = None
        if self.root is not None and isinstance(status, Mapping):
            from tools.slam_toolbox import status as read_slam_status
            slam_status = (self._slam_status_reader or read_slam_status)(self.root)
        object_state = None
        if self._object_client is not None:
            try:
                object_state = self._object_client.snapshot()
            except (RuntimeError, OSError, ValueError, KeyError):
                pass
        elif self._object_sampler is not None:
            # Consume an already completed owner snapshot. This passive memory
            # consumer neither starts vision nor keeps another user's demand.
            following = self._object_sampler.sample(self.clock_ns())
            if following and following.get("available"):
                object_state = following.get("following", {}).get("perception")
        with self._state_lock:
            if isinstance(status, Mapping):
                self.ingest_status(status, runtime_pid=runtime_pid, slam_status=slam_status)
            if object_state is not None:
                self.projector.completed_object_state(object_state)
                self.spatial.completed_object_state(object_state)
                if isinstance(object_state.get("tracks"), (list, tuple)):
                    observed_people = dict(object_state, schema="R2B4_PERSON_STATE_V1")
                    self.projector.completed_person_state(observed_people)
                    self.spatial.completed_person_state(observed_people)
                self.spatial.sync_world()
            if person_state is not None:
                self.projector.completed_person_state(person_state)
                self.spatial.completed_person_state(person_state)
                self.spatial.sync_world()
            elif self.person_identity.has_bindings:
                self.person_identity.invalidate("PERSON_OWNER_UNAVAILABLE")
        # No host lock around execution/waits: STOP must revoke STARTING too.
        # Finite RobotInterface actions can wait in the dispatcher. Observation,
        # memory persistence and evidence drain keep running during that wait.
        self.brain.step(asynchronous=True)
        if self.skills is not None and self.skills.active and self.behaviors.active:
            self.behaviors.step()
        if self.behaviors.active and self._caller_pid is not None and not self.behaviors.snapshot().goal_id:
            try:
                os.kill(self._caller_pid, 0)
            except ProcessLookupError:
                self.preempt("REQUEST_OWNER_EXITED")
        with self._state_lock:
            self.projector.completed_behavior(self.behaviors.snapshot())
            self.spatial.completed_behavior(self.behaviors.snapshot())
        self._project_goal_history()
        self._storage_pending = True
        self._flush_evidence()
        if isinstance(status, Mapping) and isinstance(slam_status, Mapping):
            self._localization_search = (slam_status.get("bridge") or {}).get("global_localization")
            search = self._localization_search or {}
            recovery = self._localization_recovery
            if (recovery["state"] == "GLOBAL_SEARCH"
                    and runtime_pid != recovery.get("runtime_pid")):
                if search.get("state") == "READY":
                    recovery.update(state="READY", recovered_runtime_pid=runtime_pid)
                elif search.get("state") == "FAILED":
                    recovery.update(state="FAILED", error=search.get("error"))
            recovering = recovery["state"] in {"STOPPING", "RESTARTING", "GLOBAL_SEARCH"}
            expected_generation = self._generation
            reason = (self._relocation_trigger.observe(status, runtime_pid, slam_status)
                      if not recovering and type(runtime_pid) is int else None)
            if reason:
                self._localization_recovery = {"state": "STOPPING", "reason": reason,
                                               "runtime_pid": runtime_pid}
                threading.Thread(target=self._recover_relocation, args=(runtime_pid, expected_generation, reason),
                                 name="localization-recovery", daemon=True).start()

    def _recover_relocation(self, expected_pid, expected_generation, reason):
        try:
            if self.interface.read("operator.status").get("runtime_pid") != expected_pid:
                self._localization_recovery["state"] = "SUPERSEDED"
                return
            generation = self._replace_intent("ROBOT_RELOCATED:" + reason,
                                              expected_generation=expected_generation)
            if generation is None:
                self._localization_recovery["state"] = "CANCELLED"
                return
            with self.interface.controller.operator_transition():
                if generation != self._generation:
                    self._localization_recovery["state"] = "CANCELLED"
                    return
                current = self.interface.read("operator.status")
                if current.get("runtime_pid") != expected_pid:
                    self._localization_recovery["state"] = "SUPERSEDED"
                    return
                recording = {"capture_mode": current.get("capture_mode"),
                             "capture_hz": current.get("capture_hz")}
                self.interface.execute("operator.runtime.stop")
                if generation != self._generation:
                    self._localization_recovery["state"] = "CANCELLED"
                    return
                self._localization_recovery["state"] = "RESTARTING"
                self.interface.execute("operator.runtime.start", **recording)
                self._localization_recovery["state"] = (
                    "GLOBAL_SEARCH" if generation == self._generation else "CANCELLED")
        except Exception as exc:
            self._localization_recovery.update(state="FAILED", error=str(exc)[:256])

    def poll_safely(self) -> None:
        try:
            self.poll()
        except Exception as exc:
            self._health_error = f"PUBLIC_POLL_FAILED:{type(exc).__name__}:{exc}"
            primary = self.brain.snapshot()["primary_goal"]
            if self.behaviors.active or isinstance(primary, Mapping) and primary.get("lifecycle") in {"STARTING", "ACTIVE"}:
                try:
                    self.preempt("HOST_STEP_FAILED")
                except Exception:
                    pass

    def _project_goal_history(self) -> None:
        # Read executive history directly. Passive hub/journal loss must never
        # turn command acceptance into success or erase shared task memory.
        history = self.brain.history()
        if history and history[0].sequence > self._brain_memory_sequence + 1:
            self._health_error = "BRAIN_MEMORY_HISTORY_GAP"
        for event in history:
            if event.sequence <= self._brain_memory_sequence:
                continue
            try:
                self.projector.completed_goal(event)
                self.learner.consume(event)
                if self.learner.error:
                    self._health_error = self.learner.error
            except Exception as exc:
                # Memory availability is neither physical authority nor a gate
                # for independent local actions or STOP.
                self._health_error = "BRAIN_MEMORY_PROJECTION_FAILED:" + type(exc).__name__
            self._brain_memory_sequence = event.sequence

    def _persist(self, *, force: bool = False) -> bool:
        # Storage serialization is separate from intent revocation. Slow disk
        # cannot retain the state lock needed by STOP and public state reads.
        with self._storage_lock:
            return self._persist_snapshot(force=force)

    def _persist_snapshot(self, *, force: bool = False) -> bool:
        if self.root is None:
            return False
        now = self.clock_ns()
        if not force and now - self._last_persist_ns < 5_000_000_000:
            return False
        self._last_persist_ns = now
        state = self.world.export_state()
        state["brain"] = self.brain.export_state()
        state["spatial"] = self.spatial.export_state()
        archive = self.world.memory_archive
        memory_saved = archive is None or archive.flush()
        if archive is not None:
            state["memory_archive"] = archive.status()
        if not memory_saved:
            self._health_error = archive.error
        revision = (state.get("world_revision", state.get("revision")), state.get("event_sequence"),
                    state["brain"]["revision"], state["spatial"]["revision"])
        if revision == self._persisted_revision:
            return memory_saved
        directory = self.root / "runtime" / "public_world"
        try:
            directory.mkdir(parents=True, exist_ok=True)
            payload = json.dumps(state, allow_nan=False, separators=(",", ":"))
            if len(payload.encode()) > MAX_REPLY_BYTES:
                raise ValueError("world state exceeded storage bound")
            with tempfile.NamedTemporaryFile("w", dir=directory, prefix=".state-", delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            try:
                os.replace(temporary, directory / "state.json")
                descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(descriptor)
                finally:
                    os.close(descriptor)
            finally:
                temporary.unlink(missing_ok=True)
            self._persisted_revision = revision
            return memory_saved
        except (OSError, ValueError) as exc:
            self._health_error = f"WORLD_SAVE_FAILED:{type(exc).__name__}:{exc}"
            return False

    def read(self, resource: str) -> object:
        if resource == "hri.state":
            return self.hri_audio.state() if self.hri_audio is not None else {"available": False}
        if resource == "localization.state":
            return {"search": self._localization_search,
                    "recovery": dict(self._localization_recovery)}
        if resource == "evidence.status":
            return self.evidence_status()
        if resource == "person.state":
            return self._person_context()
        if resource == "objects.state":
            if self._object_client is None:
                if self.root is None:
                    state = self.interface.read("objects.state")
                else:
                    self._object_client = self._object_client_factory()
                    state = self._object_client.snapshot()
            else:
                state = self._object_client.snapshot()
            with self._state_lock:
                self.projector.completed_object_state(state)
                self.spatial.completed_object_state(state)
                self.spatial.sync_world()
            return state
        if resource == "skill.list":
            return self.skill_library.list() if self.skill_library is not None else []
        with self._state_lock:
            if resource == "world.snapshot":
                return self.world.snapshot().to_jsonable()
            if resource == "world.history":
                return _jsonable(self.world.history())
            if resource == "spatial.snapshot":
                return self.spatial.snapshot()
            if resource == "spatial.context":
                return self.spatial.context_snapshot()
            if resource == "behavior.state":
                return self.behaviors.snapshot().to_jsonable()
            if resource == "behavior.history":
                return _jsonable(self.behaviors.history())
            if resource == "brain.state":
                return self.brain.snapshot()
            if resource == "brain.history":
                return _jsonable(self.brain.history())
            if resource == "robot.state":
                return {"schema": SCHEMA, "observation_time_ns": self.clock_ns(),
                        "world": self.world.snapshot().to_jsonable(),
                        "spatial": self.spatial.snapshot(),
                        "brain": self.brain.snapshot(),
                        "active_behavior": self.behaviors.snapshot().to_jsonable(),
                        "active_mission": self.world.read("robot", "mission").to_jsonable(),
                        "health": {"public_runtime": "DEGRADED" if self._health_error else "AVAILABLE",
                                   "reason": self._health_error}}
        raise KeyError(resource)

    def query(self, query: WorldQuery) -> WorldQueryResult:
        if query.kind == "memories":
            return self.world.query(query)  # Archive I/O never holds the STOP/state lock.
        with self._state_lock:
            return self.world.query(query)

    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult:
        with self._state_lock:
            return self.spatial.query(query)

    def _person_context(self):
        """Demand and read the person owner; motion and capture are irrelevant."""
        if self._person_client is not None:
            state = self._person_client.snapshot()
        elif self.root is None:
            state = self.interface.read("person.state")
        else:
            if self._person_client is None:
                from .person_client import PersonClient
                self._person_client = PersonClient(self.root)
            state = self._person_client.snapshot()
        with self._state_lock:
            self._person_state = state
            self.projector.completed_person_state(state)
            self.spatial.completed_person_state(state)
            self.spatial.sync_world()
        return state

    def preempt(self, reason: str) -> object:
        try:
            try:
                self.revoke(reason)
            finally:
                self.interface.stop()
        finally:
            with self._action_lock:
                # A revoked submission could have passed its port check just before
                # the first STOP and entered the operator transition afterwards.
                # No replacement can be admitted until this final STOP completes.
                self.revoke(reason)
                self.interface.stop()
                self._skill_motion_run = None
                run_id = self.skills.status().get("run_id") if self.skills is not None else None
        if run_id is not None:
            self.skills.stop(run_id=run_id, reason=reason)
        return self.behaviors.snapshot().to_jsonable()

    def revoke(self, reason: str) -> object:
        with self._state_lock:
            self._generation += 1
            self.brain.revoke(reason)
            self.behaviors.revoke(reason)
            if self.skills is not None:
                self.skills.revoke(reason=reason)
            if self.hri_audio is not None:
                self.hri_audio.close_invocation(None)
            return self.behaviors.snapshot().to_jsonable()

    def _replace_intent(self, reason, *, expected_generation=None):
        # Keep the original admission across STOP and worker cleanup. Calling
        # preempt() here would renew an old request at its final revoke after a
        # concurrent user STOP had already invalidated it.
        with self._state_lock:
            if expected_generation is not None and expected_generation != self._generation:
                return None
            run_id = self.skills.status().get("run_id") if self.skills is not None else None
            self.revoke(reason)
            generation = self._generation
        try:
            self.interface.stop()
        finally:
            self._drain_replaced_skill(run_id, reason)
        return generation

    def _drain_replaced_skill(self, run_id, reason):
        if self._skill_cleanup_error:
            raise RuntimeError(self._skill_cleanup_error)
        if run_id is None:
            return
        state = self.skills.stop(run_id=run_id, reason=reason)
        if state.get("finalizing"):
            raise RuntimeError("SKILL_CLEANUP_PENDING")
        if state.get("callback_error"):
            raise RuntimeError("SKILL_CLEANUP_FAILED:" + state["callback_error"])

    def _stop_standalone_skill(self):
        # Brain owns only goal-linked workers. A newly adopted goal must also
        # replace a library run started manually, without revoking PENDING goals.
        with self._state_lock:
            if self._skill_cleanup_error:
                raise RuntimeError(self._skill_cleanup_error)
            if self.skills is None or not self.skills.active:
                return
            run_id = self.skills.status()["run_id"]
            if self._skill_goals.get(run_id, {}).get("goal_id") is not None:
                return
            self._generation += 1
            self.skills.revoke(run_id=run_id, reason="BRAIN_PLAN_ADOPTED")
            if self._skill_motion_run == run_id:
                self.behaviors.revoke("BRAIN_PLAN_ADOPTED")
        try:
            self.interface.stop()
        finally:
            self._drain_replaced_skill(run_id, "BRAIN_PLAN_ADOPTED")

    def _execute_skill(self, action, params):
        if self.skills is None:
            raise RuntimeError("SKILL_RUNTIME_UNAVAILABLE")
        if action in {"skill.create", "skill.update"}:
            if set(params) - {"name", "source", "description", "test_source"}:
                raise ValueError("unknown skill save parameters")
            method = self.skill_library.create if action == "skill.create" else self.skill_library.update
            return method(**params)
        if action == "skill.copy":
            return self.skill_library.copy(**params)
        if action in {"skill.source", "skill.describe"}:
            if set(params) != {"name"}:
                raise ValueError("skill.source requires name")
            source = self.skill_library.load(params["name"])
            if action == "skill.describe":
                return source.descriptor
            return {"name": source.name, "source": source.source, "source_hash": source.source_hash,
                    "source_path": str(source.path), "descriptor": source.descriptor}
        if action == "skill.status":
            return self.skills.status(**params)
        if action == "skill.test":
            from .software_interface import test_skill
            return test_skill(self.skill_library, **params)
        if action == "skill.revoke":
            return self.skills.revoke(**params)
        if action == "skill.stop":
            with self._state_lock:
                run_id = params.get("run_id") or self.skills.status().get("run_id")
                if run_id is not None:
                    params["run_id"] = run_id
                revoked = self.skills.revoke(**params)
                if run_id is None:
                    return revoked
            if run_id is not None and self._skill_motion_run == run_id:
                self.behaviors.revoke("SKILL_STOPPED")
                self.interface.stop()
                # The revoked action and terminal callback perform the final
                # STOP after unwind. Waiting on their action lock here would
                # hide cleanup-pending from the bounded worker stop result.
            return self.skills.stop(**params)
        if action != "skill.run":
            name = action.removeprefix("skill.")
            if name not in {row["name"] for row in self.skill_library.list()}:
                raise KeyError(action)
            params = {"name": name, "parameters": params}
        if self._skill_cleanup_error:
            raise RuntimeError(self._skill_cleanup_error)
        if set(params) - {"name", "parameters", "goal_id", "subtask_id"}:
            raise ValueError("unknown skill invocation parameters")
        from .life_policy import LIFE_PROGRAMS
        if params.get("name") in LIFE_PROGRAMS:
            from .life_policy import require_current_sources
            require_current_sources()
        goal_id = params.pop("goal_id", None)
        subtask_id = params.pop("subtask_id", None)
        if goal_id is None:
            # Standalone library invocation is a manual upper-intent replacement.
            generation = self._replace_intent("PREEMPTED_BY:skill.run")
        else:
            with self._state_lock:
                generation = self._generation
        with self._action_lock:
            with self._state_lock:
                if generation != self._generation:
                    raise RuntimeError("skill start revoked before admission")
                if self._skill_cleanup_error:
                    raise RuntimeError(self._skill_cleanup_error)
                if goal_id is not None:
                    goal = self.brain.goal(goal_id)
                    lifecycle = goal.get("lifecycle") if isinstance(goal, Mapping) else getattr(goal, "lifecycle", None)
                    if getattr(lifecycle, "value", lifecycle) not in {"STARTING", "ACTIVE"}:
                        raise RuntimeError("SKILL_GOAL_REVOKED")
                run_id = uuid.uuid4().hex
                self._skill_goals[run_id] = {key: value for key, value in
                    (("goal_id", goal_id), ("subtask_id", subtask_id)) if value is not None}
                try:
                    started = self.skills.start(**params, run_id=run_id)
                    self._skill_evidence(started, event_type="skill_started")
                    return started
                except Exception:
                    self._skill_goals.pop(run_id, None)
                    raise

    def execute(self, action: str, parameters: Mapping[str, object]) -> object:
        params = dict(parameters)
        if self.hri_audio is not None and action in self.hri_audio.capability_names:
            return self.hri_audio.call(action, params)
        if (self.skills is not None and not set(params) & {
                "session_owner_pid", "session_watchdog_s", "completion_on_duration"}
                and (action == "behavior.room_cruise"
                or action == "behavior.start" and params.get("name") == "room_cruise")):
            params.pop("name", None)
            duration = params.pop("max_duration_s", 300)
            return self._execute_skill("skill.run", {"name": "room_cruise",
                "parameters": {"duration_s": duration, **params}})
        if action == "hri.report":
            if set(params) - {"text", "destination"} or not isinstance(params.get("text"), str) or not 0 < len(params["text"]) <= 4096:
                raise ValueError("hri.report requires bounded text")
            if params.get("destination", "journal") != "journal":
                raise RuntimeError("REPORT_AUDIO_DELIVERY_UNAVAILABLE")
            if self.root is None:
                raise RuntimeError("REPORT_JOURNAL_UNAVAILABLE")
            result = {"status": "QUEUED", "text": params["text"], "destination": "journal",
                      "delivered_to": None, "audio_delivered": False,
                      "measurement_time_ns": self.clock_ns()}
            sequence = self._queue_evidence("report", result)
            if sequence is None:
                raise RuntimeError("REPORT_JOURNAL_QUEUE_FULL")
            self._sdk_event("report", result)
            return {**result, "event_sequence": sequence}
        if action.startswith("skill."):
            return self._execute_skill(action, params)
        if action == "spatial.teach_place":
            result = self.spatial.teach_place(**params)
            result["durability"] = "SAVED" if self._persist(force=True) else "MEMORY_ONLY"
            self._queue_evidence("map_place_taught", result)
            return result
        if action == "world.save":
            if params:
                raise ValueError("world.save accepts no parameters")
            return {"durability": "SAVED" if self._persist(force=True) else "MEMORY_ONLY",
                    "revision": self.world.revision,
                    "memory_status": self.world.memory_archive.status() if self.world.memory_archive else {"available": False}}
        if action in {"person.teach", "person.validate_target"}:
            person_state = self._person_context()
            with self._state_lock:
                if action == "person.validate_target":
                    if set(params) != {"target"} or not isinstance(params["target"], Mapping):
                        raise ValueError("person.validate_target requires a target")
                    target = self.person_identity.validate_target(params["target"], person_state=person_state)
                    return {"status": "VALIDATED", "target": target}
                skill_descriptor(action).validate_parameters(params)
                request = PersonTeaching(**params)
                result = self.person_identity.teach(request, person_state=person_state)
                self.spatial.sync_world()
            saved = self._persist(force=True)
            teaching_result = {**result, "status": "TAUGHT", "durability": "SAVED" if saved else "MEMORY_ONLY",
                               "storage_error": self._health_error[:256] if self.root is not None
                               and not saved and self._health_error else None}
            self._queue_evidence("person_teaching", teaching_result)
            return teaching_result
        if action.startswith("brain."):
            allowed = {"brain.submit": {"text", "source", "request_id"},
                       "brain.adopt": {"goal_id", "plan"},
                       "brain.fail": {"goal_id", "reason", "pending_only"}, "brain.cancel": {"reason"}}
            if action not in allowed or set(params) - allowed[action]:
                raise ValueError("unknown Brain parameters")
            if action == "brain.submit":
                return self.brain.submit(**params)
            if action == "brain.adopt":
                self._stop_standalone_skill()
                return self.brain.adopt(**params, asynchronous=True)
            if action == "brain.fail":
                return self.brain.fail(**params)
            return self.preempt(params.get("reason", "USER_CANCEL"))
        if action == "world.observe":
            with self._state_lock:
                event = self.world.observe(**params)
            self._persist(force=True)
            return _jsonable(event)
        if action == "behavior.cancel":
            reason = params.pop("reason", "USER_CANCEL")
            if params or not isinstance(reason, str) or not reason:
                raise ValueError("behavior.cancel accepts only a nonempty reason")
            return self.preempt(reason)
        names = {"behavior.room_cruise": "room_cruise",
                 **{skill.action: skill.behavior_name for skill in PERSON_SKILLS if skill.behavior_name}}
        if action == "behavior.start":
            name = params.pop("name", None)
            if name not in self.behaviors.names:
                raise ValueError("behavior.start requires a registered behavior name")
            names[action] = name
        if action not in names:
            raise KeyError(action)
        duration = params.pop("max_duration_s", params.get("session_watchdog_s", 300.0))
        completion_on_duration = params.pop("completion_on_duration", False)
        # Service death ends its autonomous command at the existing producer
        # owner/watchdog boundary. Keep caller watchdog if it is more restrictive.
        caller_pid = params.pop("session_owner_pid", None)
        if caller_pid is not None and (type(caller_pid) is not int or caller_pid <= 0):
            raise ValueError("session_owner_pid must be a positive integer")
        params["session_owner_pid"] = os.getpid()
        params.setdefault("session_watchdog_s", duration)
        with self._state_lock:
            # Capture admission before waiting for an earlier action. A STOP
            # invalidates every previously queued request as well as ACTIVE.
            self._generation += 1
            generation = self._generation
            run_id = self.skills.status().get("run_id") if self.skills is not None else None
            self.brain.revoke("PREEMPTED_BY:" + names[action])
            self.behaviors.revoke("PREEMPTED_BY:" + names[action])
            if self.skills is not None:
                self.skills.revoke(reason="PREEMPTED_BY:" + names[action])
        try:
            self.interface.stop()
        finally:
            self._drain_replaced_skill(run_id, "PREEMPTED_BY:" + names[action])
        with self._action_lock:
            with self._state_lock:
                if generation != self._generation:
                    raise RuntimeError("behavior start revoked before admission")
                self._caller_pid = caller_pid
            self.interface.stop()
            with self._state_lock:
                if generation != self._generation:
                    raise RuntimeError("behavior start revoked before admission")
            state = self.behaviors.start(names[action], params, max_duration_s=duration,
                                         completion_on_duration=completion_on_duration)
            if not self.behaviors.active:
                self.interface.stop()
            return state.to_jsonable()


class PublicRobotInterfaceAdapter:
    name = "public_robot"
    capability_names = READS | QUERIES | ACTIONS | SKILL_READS | SKILL_ACTIONS

    def __init__(self, client: PublicRobotClient, controller: object | None = None):
        self.client = client
        self.controller = controller

    def read_capability(self, resource: str):
        # These host-state reads are available independently of V3/vision.
        # Skill and other dynamic reads retain live library discovery.
        if resource not in READS | QUERIES or resource == "hri.state":
            return None
        return {"kind": "read", "supported": True, "available": True, "ready": True,
                "owner": "host", "reason": "V3_INDEPENDENT_PUBLIC_STATE"}

    def capabilities(self):
        from v3.action_catalog import action_descriptor
        result = {name: {"kind": "read" if name in READS | QUERIES else "action", "supported": True,
                       "available": True, "ready": True, "owner": "host",
                       "reason": "V3_INDEPENDENT_PUBLIC_STATE" if name in READS | QUERIES or name == "world.observe"
                       else "HOST_KNOWLEDGE_UPDATE" if name in {"person.teach", "person.validate_target",
                                                               "spatial.teach_place"}
                       else "CANONICAL_V3_EXECUTION",}
                for name in self.capability_names}
        for name, item in result.items():
            descriptor = action_descriptor(name)
            if descriptor is not None:
                item.update(descriptor.to_jsonable())
            skill = skill_descriptor(name)
            if skill is not None:
                item.update(skill.to_jsonable())
        result.update(skill_capabilities())
        # Discovery is live. New library modules need no client-side allowlist.
        if isinstance(self.client, PublicRobotClient):
            from .skill_library import SkillLibrary
            from .skill_observation import SkillObservationAdapter
            from .software_interface import SoftwareInterfaceAdapter
            result.update(skill_capabilities(SkillLibrary(self.client.root / "robot_skills")))
            result.update(SkillObservationAdapter(self.client.root).descriptors())
            result.update(SoftwareInterfaceAdapter(self.client.root).capabilities())
            result.update(HriAudioAdapter(self.client.root).descriptors())
            try:
                host = (self.client.request("capabilities", launch=False, timeout_s=0.5)
                        if self.client.socket_path.exists() else None)
                if isinstance(host, Mapping):
                    result.update({name: value for name, value in host.get("capabilities", {}).items()
                                   if name in host.get("host_capabilities", ())})
            except (OSError, RuntimeError, ValueError):
                pass
        elif hasattr(self.client, "runtime"):
            result.update(skill_capabilities(self.client.runtime.skill_library))
        if self.controller is not None:
            status = self.controller.live_runtime_status()
            if isinstance(status, Mapping) and (status.get("fault_layer") or status.get("safety_decision") == "FAULT"):
                for name in ("behavior.room_cruise", "behavior.follow_person", "behavior.search_person", "behavior.search_any_person", "behavior.start"):
                    result[name].update(available=False, ready=False, reason="RUNTIME_FAULT")
            from r2b4_perception.vision_media_socket import VisionClient
            camera = VisionClient(root=self.controller.root).status()
            if camera.get("camera_state") == "FAILED":
                for name in ("behavior.follow_person", "behavior.search_person", "behavior.search_any_person"):
                    if result[name]["available"]:
                        result[name].update(available=False, ready=False, reason="VISION_UNAVAILABLE")
        return result

    def read(self, resource: str) -> object:
        return self.client.request("read", resource=resource)

    def query(self, query: WorldQuery) -> WorldQueryResult:
        if not isinstance(query, WorldQuery):
            raise TypeError("public world query must be a WorldQuery")
        return WorldQueryResult.from_jsonable(self.client.request("query", query=query.to_jsonable()))

    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult:
        if not isinstance(query, SpatialQuery):
            raise TypeError("spatial query must be a SpatialQuery")
        return SpatialQueryResult.from_jsonable(self.client.request("spatial_query", query=query.to_jsonable()))

    def execute(self, action: str, **parameters: object) -> object:
        return self.client.request("execute", action=action, parameters=parameters)


class PublicRobotStateAdapter:
    """The behavior's injected RobotInterface reads the same owned world state."""
    name = "public_world_state"
    capability_names = READS | QUERIES | HriAudioAdapter.capability_names | {"person.teach", "person.validate_target"} | SKILL_READS | SKILL_ACTIONS | LIFE_ACTIONS

    def __init__(self, runtime: PublicRobotRuntime):
        self.runtime = runtime

    def read_capability(self, name):
        # Behavior target revalidation reads spatial.context/query on every
        # turn. Resolve that owned read without parsing every saved skill or
        # probing unrelated camera/audio services. The actual read/query still
        # qualifies current source scope and freshness in its existing owner.
        if name == "hri.state" and self.runtime.hri_audio is not None:
            return self.runtime.hri_audio.descriptors().get(name)
        if name in SKILL_READS:
            return skill_capabilities().get(name)
        if name in READS | QUERIES:
            return {"kind": "read", "supported": True, "available": True, "ready": True}
        return None

    def action_capability(self, name):
        # Fixed host operations do not inspect saved Python sources. In
        # particular the executive polls skill.status on every relevant event;
        # rebuilding the whole catalog here starves native ROS computations.
        # Invocation admission/revocation is still checked by execute().
        if name in SKILL_ACTIONS:
            return skill_capabilities().get(name)
        return None

    def capabilities(self):
        result = {name: {"kind": "read" if name in READS | QUERIES | SKILL_READS else "action",
                       "supported": True, "available": True, "ready": True}
                for name in self.capability_names}
        result.update(skill_capabilities(self.runtime.skill_library))
        if self.runtime.hri_audio is not None:
            result.update(self.runtime.hri_audio.descriptors())
        result.update(self.runtime.object_observation.descriptors())
        if self.runtime.skill_observation is not None:
            result.update(self.runtime.skill_observation.descriptors())
        if self.runtime.software is not None:
            result.update(self.runtime.software.capabilities())
        return result

    def read(self, resource: str):
        result = self.runtime.read(resource)
        if resource == "world.snapshot":
            self.runtime.world_input_evidence(result)
        return result

    def query(self, query: WorldQuery) -> WorldQueryResult:
        result = self.runtime.query(query)
        self.runtime._queue_evidence("world_query", result)
        return result

    def spatial_query(self, query: SpatialQuery) -> SpatialQueryResult:
        result = self.runtime.spatial_query(query)
        self.runtime._queue_evidence("spatial_query", result)
        return result

    def execute(self, action: str, **parameters: object):
        if self.runtime.hri_audio is not None and action in self.runtime.hri_audio.capability_names:
            return self.runtime.hri_audio.call(action, parameters)
        if action in self.runtime.object_observation.capability_names:
            return self.runtime.object_observation.call(action, parameters)
        if action in {"person.teach", "person.validate_target", "hri.report"} or action.startswith("skill."):
            return self.runtime.execute(action, parameters)
        if self.runtime.skill_observation is not None and action in self.runtime.skill_observation.capability_names:
            return self.runtime.skill_observation.call(action, parameters)
        if self.runtime.software is not None and action in self.runtime.software.capability_names:
            return self.runtime.software.execute(action, **parameters)
        raise KeyError(action)


def serve(root: Path, socket_path: Path, *, runtime=None, stop_event=None) -> int:
    # Simulator and embedded providers reuse the production socket/dispatch,
    # admission and cleanup path without composing physical adapters.
    socket_path.parent.mkdir(parents=True, exist_ok=True)
    with Path(str(socket_path) + ".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return 0
        socket_path.unlink(missing_ok=True)
        if runtime is None:
            from v3.robot_interface import RobotInterface
            from v3.runtime_performance import apply_host_affinity
            apply_host_affinity(root, "operator")
            backend = RobotInterface(project_root=root, upper_runtime=False)
            runtime = PublicRobotRuntime(backend, root=root, socket_path=socket_path)
        stop_event = stop_event if stop_event is not None else threading.Event()
        slots = threading.BoundedSemaphore(8)
        stop_slots = threading.BoundedSemaphore(2)

        def poll():
            while not stop_event.wait(0.2):
                runtime.poll_safely()

        def handle(conn, request, admission_slots):
            with conn:
                try:
                    conn.settimeout(35.0)
                    result = runtime.dispatch(request)
                    _send(conn, {"schema": SCHEMA, "result": _jsonable(result)}, MAX_REPLY_BYTES)
                except Exception as exc:
                    try:
                        _send(conn, {"schema": SCHEMA, "error": f"{type(exc).__name__}:{exc}"}, MAX_REPLY_BYTES)
                    except OSError:
                        pass
                finally:
                    admission_slots.release()

        poller = threading.Thread(target=poll, name="public-robot-observation", daemon=True)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
            server.bind(str(socket_path))
            os.chmod(socket_path, 0o600)
            server.listen(8)
            server.settimeout(.2)
            poller.start()
            try:
                while not stop_event.is_set():
                    try:
                        conn, _ = server.accept()
                    except socket.timeout:
                        continue
                    try:
                        conn.settimeout(0.25)
                        request = _recv(conn, MAX_REQUEST_BYTES)
                    except (OSError, ValueError):
                        conn.close()
                        continue
                    # Reserve independent admission for revocation. Eight
                    # blocked ordinary clients cannot exclude the STOP path.
                    priority = (request.get("operation") in {"preempt", "revoke", "stop"}
                                or request.get("action") in {"v3.command.stop", "skill.stop", "skill.revoke"})
                    admission_slots = stop_slots if priority else slots
                    if not admission_slots.acquire(blocking=False):
                        conn.close()
                        continue
                    threading.Thread(target=handle, args=(conn, request, admission_slots), daemon=True).start()
            finally:
                stop_event.set()
                poller.join(timeout=1)
                runtime.close()
                socket_path.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--socket", type=Path)
    args = parser.parse_args(argv)
    root = args.root.resolve()
    return serve(root, args.socket or socket_path_for(root))


if __name__ == "__main__":
    raise SystemExit(main())
