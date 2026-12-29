"""Process-isolated passive runtime observers for the production V3 control path.

The control process may enqueue immutable TickResult/CaptureRecord values, but it
never performs status file I/O, MCAP encoding, hashing, compression, fsync or Test
Hub post-processing.  Sidecars own no command, mission, safety or motor authority.
"""

from __future__ import annotations

import multiprocessing
import os
import pickle
import queue
import threading
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from v3.async_capability import TransportSemantics
from v3.engine import TickResult
from v3.execution import CaptureRecord
from v3.capture_ipc import CaptureCoreExpander
from v3.capture_behavior import project_behavior_record
from v3.capture_navigation import NAVIGATION_EVENT_TOPIC, NavigationDecisionRecorder
from v3.hri_evidence import HriEventFollower
from v3.host_telemetry import HOST_TELEMETRY_TOPIC, HostTelemetrySampler
from v3.nav2_diagnostics import NAV2_OBSERVATION_TOPIC, FOLLOWING_OBSERVATION_TOPIC, Nav2ObservationSampler
from v3.mcap_capture import McapCaptureConfig, McapCaptureConsumer
from v3.observation import ObservationHub
from v3.public_runtime_evidence import PublicRuntimeEventFollower
from v3.local_costmap_capture import LOCAL_COSTMAP_TOPIC, pack_local_costmap
from v3.runtime_performance import CpuSet, normalize_cpus, apply_process_cpuset, temporary_current_affinity
from r2b4_orchestration.process_affinity import set_current_task_role
from v3.resident_status import (
    RESIDENT_PROCESS_STATUS_SCHEMA,
    _atomic_private_json,
    _tick_status,
)


_SPAWN_METHOD = "spawn"
_CAPTURE_LOCAL_CAPACITY = 4096
_CAPTURE_TRANSPORT_MIN_CAPACITY = 512
_SIDECAR_READY_TIMEOUT_S = 10.0
# Hardware, command ingress and owned compute demands are released before this
# passive drain. Large captures can need several seconds for the final fsync;
# allow that durable publication without turning capture into a cleanup gate.
_SIDECAR_FINISH_TIMEOUT_S = 15.0
_SIDECAR_IO_TIMEOUT_S = 2.0
_SIDECAR_TERMINATE_TIMEOUT_S = 2.0
_STATUS_FINISH_TIMEOUT_S = 10.0
_STATUS_MAILBOX_BYTES = 65_536  # Compact status only, never a production graph.
_STATUS_POLL_S = 0.01
_STATUS_WRITE_INTERVAL_NS = 100_000_000


class _StatusMailbox:
    """One complete latest status; neither peer waits for the other process."""

    def __init__(self, context: Any) -> None:
        self._buffer = context.RawArray("B", _STATUS_MAILBOX_BYTES)
        self._size = context.RawValue("I", 0)
        self._revision = context.RawValue("Q", 0)
        self._lock = context.Lock()

    def publish(self, snapshot: Mapping[str, object]) -> bool:
        encoded = pickle.dumps(snapshot, protocol=pickle.HIGHEST_PROTOCOL)
        if len(encoded) > _STATUS_MAILBOX_BYTES:
            raise ValueError("compact status exceeds mailbox bound")
        if not self._lock.acquire(False):
            return False
        try:
            memoryview(self._buffer).cast("B")[:len(encoded)] = encoded
            self._size.value = len(encoded)
            self._revision.value += 1
        finally:
            self._lock.release()
        return True

    def latest(self, after_revision: int) -> tuple[int, object | None]:
        if not self._lock.acquire(False):
            return after_revision, None
        try:
            revision = self._revision.value
            if revision <= after_revision:
                return after_revision, None
            size = self._size.value
            if not 0 < size <= _STATUS_MAILBOX_BYTES:
                raise ValueError("invalid status mailbox size")
            encoded = memoryview(self._buffer).cast("B")[:size].tobytes()
        finally:
            self._lock.release()
        return revision, pickle.loads(encoded)


def observation_shutdown_budget_s(*, capture_enabled: bool) -> float:
    """Outer host shutdown includes both sequential observer finish paths."""
    status = _SIDECAR_IO_TIMEOUT_S + _STATUS_FINISH_TIMEOUT_S + _SIDECAR_TERMINATE_TIMEOUT_S
    capture = (3 * _SIDECAR_IO_TIMEOUT_S + _SIDECAR_FINISH_TIMEOUT_S
               + _SIDECAR_TERMINATE_TIMEOUT_S) if capture_enabled else 0.0
    return status + capture

# R2B4_HRI_P0_V1


def _capture_sidecar_main(
    capture_id: str,
    output_path: str,
    configuration: Mapping[str, object],
    metadata: Mapping[str, object],
    config: McapCaptureConfig,
    data_queue: Any,
    control_queue: Any,
    result_queue: Any,
    ready_event: Any,
    failed_event: Any,
    project_root: str,
    worker_cpus: int | CpuSet | None,
    strict_affinity: bool,
) -> None:
    set_current_task_role("capture")
    try:
        if worker_cpus is not None:
            apply_process_cpuset(
                worker_cpus,
                role="capture",
                strict=strict_affinity,
            )
        hub = ObservationHub()
        subscription = hub.subscribe_reliable(
            "capture-process",
            capacity=_CAPTURE_LOCAL_CAPACITY,
            required=True,
        )
        consumer = McapCaptureConsumer(
            capture_id,
            Path(output_path),
            subscription=subscription,
            configuration=configuration,
            metadata=metadata,
            config=config,
        )
        consumer.start()
        public_events = PublicRuntimeEventFollower(project_root)
        public_events.start()
        hri_events = HriEventFollower(project_root)
        hri_events.start()
        host_telemetry = HostTelemetrySampler()
        nav2_observations = Nav2ObservationSampler(project_root)
        following_observations = Nav2ObservationSampler(project_root, service="following")
        expander = CaptureCoreExpander()
        ready_event.set()

        processed = 0
        finish_request: tuple[str, bool, int, int] | None = None
        running = True
        while running:
            metrics = host_telemetry.sample()
            if metrics is not None:
                hub.publish(metrics, topic=HOST_TELEMETRY_TOPIC)
            nav2_observation = nav2_observations.sample()
            if nav2_observation is not None:
                hub.publish(nav2_observation, topic=NAV2_OBSERVATION_TOPIC)
            following_observation = following_observations.sample()
            if following_observation is not None:
                hub.publish(following_observation, topic=FOLLOWING_OBSERVATION_TOPIC)
            for topic, payload in public_events.drain():
                hub.publish(payload, topic=topic)
            for topic, payload in hri_events.drain():
                hub.publish(payload, topic=topic)
            while True:
                try:
                    command = control_queue.get_nowait()
                except queue.Empty:
                    break
                kind = command[0]
                if kind == "trigger":
                    consumer.trigger(command[1], command[2])
                elif kind == "warmup":
                    continue
                elif kind == "finish":
                    finish_request = (
                        str(command[1]), bool(command[2]), int(command[3]), int(command[4])
                    )
                elif kind == "abort":
                    raise RuntimeError("observer sidecar aborted by parent")
                else:
                    raise RuntimeError(f"unknown observer sidecar command: {kind!r}")

            if (
                finish_request is not None
                and processed >= finish_request[2]
            ):
                if finish_request[3]:
                    hub.publish(
                        {"event_type": "capture_core_transport_loss", "drop_count": finish_request[3]},
                        topic="v3.capture_transport",
                    )
                for follower in (public_events, hri_events):
                    for batch in follower.finish():
                        for topic, payload in batch:
                            hub.publish(payload, topic=topic)
                hub.close()
                result = consumer.finish(finish_request[0], terminal=finish_request[1])
                result_path = str(result.path) if result is not None else None
                result_queue.put(("done", result_path))
                running = False
                continue

            try:
                kind, payload = data_queue.get(timeout=0.01)
            except queue.Empty:
                continue
            if kind == "warmup":
                continue
            if kind == "core":
                hub.publish(expander.expand_transport(payload), topic="v3.capture_record")
            elif kind == "record":
                hub.publish(payload, topic="v3.capture_record")
            elif kind == "behavior_with_map":
                behavior, costmap = payload
                hub.publish(behavior, topic="v3.capture_record")
                hub.publish(costmap, topic=LOCAL_COSTMAP_TOPIC)
            elif kind == "navigation_decision":
                hub.publish(payload, topic=NAVIGATION_EVENT_TOPIC)
            elif kind == "runtime_timing":
                hub.publish(payload, topic="v3.runtime_timing")
            elif kind == "raw_lidar":
                if payload is not None:
                    hub.publish(payload, topic="v3.raw_lidar")
            else:
                raise RuntimeError(f"unknown observer data kind: {kind!r}")
            processed += 1
    except BaseException as exc:
        failed_event.set()
        try:
            result_queue.put(("error", type(exc).__name__, str(exc)))
        except BaseException:
            pass
        ready_event.set()
    finally:
        if "public_events" in locals():
            public_events.close()
        if "hri_events" in locals():
            hri_events.close()


def _status_sidecar_main(
    path: str,
    file_mode: int,
    tick_mailbox: _StatusMailbox,
    control_queue: Any,
    result_queue: Any,
    ready_event: Any,
    failed_event: Any,
    worker_cpus: int | CpuSet | None,
    strict_affinity: bool,
    effective_config=None,
) -> None:
    set_current_task_role("status")
    try:
        if worker_cpus is not None:
            apply_process_cpuset(
                worker_cpus,
                role="status",
                strict=strict_affinity,
            )
        target = Path(path)
        configuration = ({"effective_config": effective_config.as_dict(), "config_snapshot_id": effective_config.snapshot_id,
                          "configuration_diagnostics": effective_config.configuration_diagnostics()}
                         if effective_config is not None else {})
        _atomic_private_json(
            target,
            {
                "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
                "state": "BOOTING",
                **configuration,
                "monotonic_ns": time.monotonic_ns(),
            },
            file_mode,
        )
        ready_event.set()

        finishing = False
        last_revision = 0
        next_write_ns = 0
        egress = {
            "schema": "R2B4_STATUS_EGRESS_TIMING_V1",
            "scope": "RUNNING_WRITES_ONLY",
            "worker_pid": os.getpid(),
            "write_interval_ns": _STATUS_WRITE_INTERVAL_NS,
            "mailbox_receipt_count": 0,
            "coalesced_revision_count": 0,
            "write_count": 0,
            "write_wall_total_ns": 0,
            "write_wall_max_ns": 0,
            "write_thread_cpu_total_ns": 0,
            "write_thread_cpu_max_ns": 0,
            "source_age_at_receipt_max_ns": 0,
            "source_age_at_write_return_max_ns": 0,
            "max_write_source_tick_id": None,
            "max_write_started_monotonic_ns": None,
            "max_write_returned_monotonic_ns": None,
            "note": "Wall minus thread CPU includes I/O, GIL wait and scheduler delay; it does not distinguish them.",
        }
        while not finishing:
            try:
                command = control_queue.get_nowait()
            except queue.Empty:
                command = None
            if command is not None:
                kind = command[0]
                if kind != "finish":
                    raise RuntimeError(f"unknown status sidecar command: {kind!r}")
                report_payload = command[1]
                error_type = command[2]
                error_text = command[3]
                payload: dict[str, object] = {
                    "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
                    "state": "STOPPED" if error_type is None else "ERROR",
                    "monotonic_ns": time.monotonic_ns(),
                    "report": report_payload,
                    "error_type": error_type,
                    "error": error_text,
                    "status_egress": egress,
                }
                _atomic_private_json(target, {**payload, **configuration}, file_mode)
                finishing = True
                continue

            now_ns = time.monotonic_ns()
            if now_ns < next_write_ns:
                # Host status needs a bounded latest view, not 50 file
                # replacements per second. Keep finish admission responsive.
                time.sleep(min(_STATUS_POLL_S, (next_write_ns-now_ns)/1e9))
                continue
            previous_revision = last_revision
            last_revision, snapshot = tick_mailbox.latest(last_revision)
            if snapshot is None:
                time.sleep(_STATUS_POLL_S)
                continue
            # Select only when ready to write, so the rate limit never holds
            # a previously copied tick. Source timestamps remain unchanged.
            received_ns = time.monotonic_ns()
            egress["mailbox_receipt_count"] += 1
            egress["coalesced_revision_count"] += max(0, last_revision-previous_revision-1)
            source_ns = snapshot.get("monotonic_ns")
            if type(source_ns) is int:
                egress["source_age_at_receipt_max_ns"] = max(
                    egress["source_age_at_receipt_max_ns"], max(0, received_ns-source_ns))
            wall_started_ns = time.perf_counter_ns()
            cpu_started_ns = time.thread_time_ns()
            _atomic_private_json(
                target,
                {**snapshot, **configuration},
                file_mode,
                durable=False,
            )
            wall_ns = time.perf_counter_ns()-wall_started_ns
            cpu_ns = time.thread_time_ns()-cpu_started_ns
            returned_ns = time.monotonic_ns()
            egress["write_count"] += 1
            egress["write_wall_total_ns"] += wall_ns
            egress["write_thread_cpu_total_ns"] += cpu_ns
            egress["write_thread_cpu_max_ns"] = max(egress["write_thread_cpu_max_ns"], cpu_ns)
            if wall_ns > egress["write_wall_max_ns"]:
                egress.update(write_wall_max_ns=wall_ns,
                    max_write_source_tick_id=snapshot.get("tick_id"),
                    max_write_started_monotonic_ns=received_ns,
                    max_write_returned_monotonic_ns=returned_ns)
            if type(source_ns) is int:
                egress["source_age_at_write_return_max_ns"] = max(
                    egress["source_age_at_write_return_max_ns"], max(0, returned_ns-source_ns))
            next_write_ns = received_ns+_STATUS_WRITE_INTERVAL_NS
        result_queue.put(("done",))
    except BaseException as exc:
        failed_event.set()
        try:
            result_queue.put(("error", type(exc).__name__, str(exc)))
        except BaseException:
            pass
        ready_event.set()


class ProcessMcapCaptureSession:
    """Control publishes bounded references; a passive relay owns observer work.

    The canonical control thread is the local queue's single producer. Start
    runs during preflight, and finalize runs after canonical motion shutdown.
    Neither observation publication nor ``failed`` touches a process/Event,
    multiprocessing.Queue, projection, serializer or condition lock.
    """

    transport_semantics = TransportSemantics.EVIDENCE_STREAM

    __slots__ = (
        "_capture_id",
        "_config",
        "_configuration",
        "_control_queue",
        "_data_queue",
        "_drop_count",
        "_enqueued_count",
        "_failed_event",
        "_metadata",
        "_output_path",
        "_process",
        "_project_root",
        "_ready_event",
        "_result_queue",
        "_started",
        "_finished",
        "_strict_affinity",
        "_transport_capacity",
        "_worker_cpus",
        "_last_localmap_bucket",
        "_navigation_recorder",
        "_finish_timeout_s",
        "_local_queue",
        "_local_capacity",
        "_relay_thread",
        "_relay_closing",
        "_accepting",
        "_failed_cache",
        "_relay_error",
        "_transport_drop_count",
        "_finish_status",
        "_finish_sent",
    )

    def __init__(
        self,
        capture_id: str,
        output_path: str | Path,
        *,
        configuration: Mapping[str, object],
        metadata: Mapping[str, object] | None = None,
        config: McapCaptureConfig | None = None,
        capacity: int = 256,
        project_root: str | Path,
        worker_cpus: int | CpuSet | None = None,
        strict_affinity: bool = False,
        finish_timeout_s: float = _SIDECAR_FINISH_TIMEOUT_S,
    ) -> None:
        identifier = str(capture_id or "").strip()
        if not identifier:
            raise ValueError("capture_id must be non-empty")
        target = Path(output_path)
        if not target.is_absolute() or target.suffix.lower() != ".mcap":
            raise ValueError("output_path must be an absolute .mcap path")
        if not isinstance(configuration, Mapping):
            raise TypeError("configuration must be a mapping")
        if metadata is not None and not isinstance(metadata, Mapping):
            raise TypeError("metadata must be a mapping or None")
        if not isinstance(capacity, int) or isinstance(capacity, bool) or capacity <= 0:
            raise ValueError("capacity must be a positive integer")
        if worker_cpus is not None:
            worker_cpus = normalize_cpus(worker_cpus)
        if type(strict_affinity) is not bool:
            raise TypeError("strict_affinity must be bool")
        if not isinstance(finish_timeout_s, (int, float)) or not 0 < finish_timeout_s <= 60:
            raise ValueError("capture finish_timeout_s must be within (0, 60]")
        self._finish_timeout_s = finish_timeout_s

        context = multiprocessing.get_context(_SPAWN_METHOD)
        self._capture_id = identifier
        self._output_path = target
        self._configuration = dict(configuration)
        self._metadata = dict(metadata or {})
        self._config = config or McapCaptureConfig()
        # CPython's C SimpleQueue.put hands off the existing object reference;
        # its producer does not acquire a Condition/OS lock or wake an Event.
        # The SPSC producer checks the fixed bound before allocating a slot.
        self._local_queue = queue.SimpleQueue()
        self._local_capacity = capacity
        self._relay_thread = None
        self._relay_closing = self._accepting = self._failed_cache = False
        self._relay_error = None
        self._transport_drop_count = 0
        self._finish_status = None
        self._finish_sent = False
        self._last_localmap_bucket = None
        self._navigation_recorder = NavigationDecisionRecorder()
        self._transport_capacity = max(_CAPTURE_TRANSPORT_MIN_CAPACITY, capacity * 2)
        self._data_queue = context.Queue(maxsize=self._transport_capacity)
        self._control_queue = context.Queue(maxsize=16)
        self._result_queue = context.Queue(maxsize=4)
        self._data_queue.cancel_join_thread()
        self._control_queue.cancel_join_thread()
        self._ready_event = context.Event()
        self._failed_event = context.Event()
        self._project_root = Path(project_root)
        self._worker_cpus = worker_cpus
        self._strict_affinity = strict_affinity
        self._process = context.Process(
            target=_capture_sidecar_main,
            args=(
                self._capture_id,
                str(self._output_path),
                self._configuration,
                self._metadata,
                self._config,
                self._data_queue,
                self._control_queue,
                self._result_queue,
                self._ready_event,
                self._failed_event,
                str(self._project_root),
                self._worker_cpus,
                self._strict_affinity,
            ),
            name="v3-observer-capture",
            daemon=False,
        )
        self._started = False
        self._finished = False
        self._enqueued_count = 0
        self._drop_count = 0

    @property
    def failed(self) -> bool:
        return bool(self._failed_cache or self._drop_count or self._transport_drop_count)

    @property
    def transport_drop_count(self) -> int:
        return self._drop_count + self._transport_drop_count

    def start(self) -> None:
        if self._started:
            return
        with temporary_current_affinity(self._worker_cpus, role="worker-start", strict=self._strict_affinity):
            self._process.start()
        self._started = True
        if not self._ready_event.wait(_SIDECAR_READY_TIMEOUT_S):
            self._terminate()
            raise RuntimeError("capture sidecar did not become ready")
        self._raise_early_error()
        if not self._process.is_alive():
            raise RuntimeError("capture sidecar exited during startup")
        # Queue feeders are created by the first put, not by Process.start().
        # Start serialization off the control CPU before accepting observations.
        with temporary_current_affinity(
            self._worker_cpus, role="capture-feeder", strict=self._strict_affinity
        ):
            self._data_queue.put(("warmup", None), timeout=_SIDECAR_READY_TIMEOUT_S)
            self._control_queue.put(("warmup",), timeout=_SIDECAR_READY_TIMEOUT_S)
        self._relay_thread = threading.Thread(target=self._relay,
            name="r2b4-capture-relay", daemon=True)
        try:
            # Threads inherit the creating thread's affinity. Restore the
            # control mask before any live tick, just as for the MP feeder.
            with temporary_current_affinity(self._worker_cpus, role="capture-relay",
                    strict=self._strict_affinity):
                self._relay_thread.start()
            self._accepting = True
        except BaseException:
            self._failed_cache = True
            self._terminate()
            raise

    def _raise_early_error(self) -> None:
        try:
            message = self._result_queue.get_nowait()
        except queue.Empty:
            return
        if message and message[0] == "error":
            raise RuntimeError(f"capture sidecar failed: {message[1]}:{message[2]}")
        self._result_queue.put(message)

    def _enqueue(self, kind: str, payload: object) -> bool:
        # Only the control producer updates _drop_count. The passive relay has
        # its own counter, so concurrent increments cannot lose accounting.
        if (not self._accepting or self._failed_cache
                or self._local_queue.qsize() >= self._local_capacity):
            self._drop_count += 1
            return False
        self._local_queue.put((kind, payload))
        return True

    def _refresh_failure(self) -> None:
        """Passive-thread-only liveness checks; publication reads a plain cache."""
        if self._failed_event.is_set() or not self._process.is_alive():
            self._failed_cache = True

    def _relay(self) -> None:
        try:
            while not (self._relay_closing and self._local_queue.empty()):
                self._refresh_failure()
                try:
                    kind, payload = self._local_queue.get(timeout=.01)
                except queue.Empty:
                    continue
                if self._failed_cache:
                    self._transport_drop_count += 1
                    continue
                try:
                    self._dispatch(kind, payload)
                except Exception as exc:
                    self._transport_drop_count += 1
                    self._relay_error = f"{type(exc).__name__}:{exc}"[:256]
                    self._failed_cache = True
            if self._finish_status is not None and not self._failed_cache:
                # The MP queue's timeout does not bound its Condition lock.
                # Keep this last put on the relay too: the parent's bounded
                # thread join encloses projection, IPC and the finish commit.
                self._control_queue.put(("finish", self._finish_status, True,
                    self._enqueued_count, self.transport_drop_count), timeout=_SIDECAR_IO_TIMEOUT_S)
                self._finish_sent = True
        except BaseException as exc:
            self._relay_error = f"{type(exc).__name__}:{exc}"[:256]
            self._failed_cache = True

    def _send(self, kind: str, payload: object) -> bool:
        """Passive-thread-only producer for the existing serialized IPC queue."""
        try:
            self._data_queue.put_nowait((kind, payload))
        except queue.Full:
            self._transport_drop_count += 1
            return False
        else:
            self._enqueued_count += 1
            return True

    def observe(self, record: CaptureRecord) -> None:
        self._enqueue("observe", record)

    def _dispatch(self, kind: str, payload: object) -> None:
        if kind == "observe":
            self._project_record(payload)
        elif kind == "decision":
            event = self._navigation_recorder.observe(payload)
            if event is not None:
                self._send("navigation_decision", event)
        elif kind == "trigger":
            reason, monotonic_ns = payload
            try:
                self._control_queue.put_nowait(("trigger", str(reason), monotonic_ns))
            except queue.Full:
                self._transport_drop_count += 1
        else:
            self._send(kind, payload)

    def _project_record(self, record: CaptureRecord) -> None:
        # Projection, map packing, decision detection and MP serialization
        # belong to this passive thread, never the control caller.
        if self._config.sensor_debug:
            self._send("record", record)
            return
        behavior = project_behavior_record(record)
        if self._config.navigation_map_hz:
            bucket = behavior.context.monotonic_ns // (1_000_000_000 // self._config.navigation_map_hz)
            if self._last_localmap_bucket is None or bucket > self._last_localmap_bucket:
                self._last_localmap_bucket = bucket
                self._send("behavior_with_map", (behavior, pack_local_costmap(record)))
                return
        self._send("record", behavior)

    def observe_raw_lidar(self, snapshot: object | None) -> None:
        if self._config.sensor_debug and snapshot is not None:
            self._enqueue("raw_lidar", snapshot)

    def observe_decision(self, record: CaptureRecord) -> None:
        self._enqueue("decision", record)

    def trigger(self, reason: str = "MANUAL", monotonic_ns: int | None = None) -> None:
        self._enqueue("trigger", (reason, monotonic_ns))

    def finalize(self, report: object | None, *, error: BaseException | None = None) -> Path | None:
        if not self._started:
            self.start()
        timing = getattr(report, "timing", None)
        if timing is not None:
            # The control loop has stopped. Preserve its bounded aggregate;
            # formatting and transport here cannot compete with a live tick.
            self._enqueue("runtime_timing", {"event_type": "runtime_timing", "timing": timing.as_dict()})
        # Motion has already stopped. Drain every accepted local reference
        # before closing the existing process protocol at its real send count.
        self._accepting = False
        self._finish_status = "PASS" if error is None and getattr(report, "status", 1) == 0 else "FAULT"
        self._relay_closing = True
        self._relay_thread.join(2 * _SIDECAR_IO_TIMEOUT_S)
        if self._relay_thread.is_alive():
            self._terminate()
            raise RuntimeError("capture relay did not stop")
        if self._failed_cache or not self._finish_sent:
            self._terminate()
            self._raise_early_error()
            detail = "" if self._relay_error is None else ": " + self._relay_error
            raise RuntimeError("capture sidecar unavailable during finalization" + detail)
        self._process.join(self._finish_timeout_s)
        if self._process.is_alive():
            self._terminate()
            raise RuntimeError("capture sidecar did not stop")
        try:
            message = self._result_queue.get(timeout=_SIDECAR_IO_TIMEOUT_S)
        except queue.Empty as exc:
            raise RuntimeError("capture sidecar returned no result") from exc
        if message[0] == "error":
            raise RuntimeError(f"capture sidecar failed: {message[1]}:{message[2]}")
        result_path = Path(message[1]) if message[1] is not None else None
        self._finished = True
        return result_path

    def _terminate(self) -> None:
        self._accepting = False
        self._relay_closing = True
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=_SIDECAR_TERMINATE_TIMEOUT_S)


class ProcessResidentStatusPublisher:
    """Compact status projection followed by sidecar-owned encoding/file I/O."""

    transport_semantics = TransportSemantics.LATEST_STATE

    __slots__ = (
        "_config",
        "_control_queue",
        "_drop_count",
        "_failed_event",
        "_finished",
        "_process",
        "_ready_event",
        "_result_queue",
        "_started",
        "_strict_affinity",
        "_tick_mailbox",
        "_worker_cpus",
        "_error_text",
    )

    def __init__(
        self,
        config: object,
        *,
        worker_cpus: int | CpuSet | None = None,
        strict_affinity: bool = False,
    ) -> None:
        if worker_cpus is not None:
            worker_cpus = normalize_cpus(worker_cpus)
        if type(strict_affinity) is not bool:
            raise TypeError("strict_affinity must be bool")
        path = getattr(config, "path", None)
        file_mode = getattr(config, "file_mode", None)
        if not isinstance(path, Path) or not path.is_absolute():
            raise TypeError("config must provide absolute Path path")
        if file_mode != 0o600:
            raise ValueError("status file_mode must be 0o600")
        context = multiprocessing.get_context(_SPAWN_METHOD)
        self._config = config
        self._tick_mailbox = _StatusMailbox(context)
        self._control_queue = context.Queue(maxsize=4)
        self._result_queue = context.Queue(maxsize=4)
        self._ready_event = context.Event()
        self._failed_event = context.Event()
        self._worker_cpus = worker_cpus
        self._strict_affinity = strict_affinity
        self._process = context.Process(
            target=_status_sidecar_main,
            args=(
                str(path),
                int(file_mode),
                self._tick_mailbox,
                self._control_queue,
                self._result_queue,
                self._ready_event,
                self._failed_event,
                worker_cpus,
                strict_affinity,
                getattr(config, "effective_config", None),
            ),
            name="v3-observer-status",
            daemon=False,
        )
        self._started = False
        self._drop_count = 0
        self._error_text: str | None = None
        self._finished = False

    @property
    def failed(self) -> bool:
        self._poll_error()
        return self._error_text is not None or bool(self._failed_event.is_set())

    @property
    def error(self) -> BaseException | None:
        self._poll_error()
        return RuntimeError(self._error_text) if self._error_text is not None else None

    @property
    def drop_count(self) -> int:
        return self._drop_count

    def _poll_error(self) -> None:
        if self._error_text is not None:
            return
        while True:
            try:
                message = self._result_queue.get_nowait()
            except queue.Empty:
                if self._started and not self._finished and self._process.exitcode is not None:
                    self._error_text = f"status sidecar exited:{self._process.exitcode}"
                return
            if message and message[0] == "error":
                self._error_text = f"{message[1]}:{message[2]}"
                return

    def start(self) -> None:
        if self._started:
            raise RuntimeError("status publisher is already started")
        with temporary_current_affinity(self._worker_cpus, role="worker-start", strict=self._strict_affinity):
            self._process.start()
        self._started = True
        if not self._ready_event.wait(_SIDECAR_READY_TIMEOUT_S):
            self._process.terminate()
            self._process.join(timeout=2.0)
            raise RuntimeError("status sidecar did not become ready")
        self._poll_error()
        if self._error_text is not None:
            raise RuntimeError(f"status sidecar failed: {self._error_text}")
        if not self._process.is_alive():
            raise RuntimeError("status sidecar exited during startup")

    def publish_tick(self, result: TickResult, ready_for_active: bool = False) -> None:
        if not isinstance(result, TickResult):
            raise TypeError("result must be TickResult")
        if type(ready_for_active) is not bool:
            raise TypeError("ready_for_active must be bool")
        if not self._started:
            raise RuntimeError("status publisher is not started")
        if self._finished:
            if self._error_text is not None:
                return
            raise RuntimeError("status publisher is finished")
        # Project before IPC: only bounded counts/scalars enter the mailbox.
        # Every accepted tick replaces the previous pending value. A slow fsync
        # can never strand the final tick behind FIFO values or drop it as new.
        try:
            accepted = self._tick_mailbox.publish(_tick_status(result, ready_for_active))
        except Exception as exc:
            # Report egress failure through the existing host lifecycle check,
            # never by throwing through an already completed tick/motor result.
            self._error_text = f"{type(exc).__name__}:{str(exc)[:256]}"
            accepted = False
        if not accepted:
            self._drop_count += 1

    @property
    def quiesced(self):
        return not self._started or not self._process.is_alive()

    def finish(self, *, report: object | None = None, error: BaseException | None = None,
               timeout_s: float | None = None) -> None:
        if not self._started or self._finished:
            return
        if report is not None and error is not None:
            raise ValueError("finish accepts report or error, not both")
        self._finished = True
        report_payload = report.as_dict() if report is not None else None
        try:
            self._control_queue.put((
                "finish",
                report_payload,
                type(error).__name__ if error is not None else None,
                str(error) if error is not None else None,
            ), timeout=_SIDECAR_IO_TIMEOUT_S if timeout_s is None else min(timeout_s, .01))
            self._process.join(timeout=_STATUS_FINISH_TIMEOUT_S if timeout_s is None else timeout_s)
        finally:
            if self._process.is_alive():
                self._error_text = "STATUS_FINALIZATION_INCOMPLETE"
                self._process.terminate()
                self._process.join(timeout=.1)
            if self._process.is_alive():
                self._process.kill()
                self._process.join(timeout=.1)
            if self._process.is_alive():
                raise RuntimeError("status sidecar could not be stopped")
            # A stopped observer must not retain an implicit queue-feeder wait.
            self._control_queue.cancel_join_thread()
        self._poll_error()
        if self._error_text is not None:
            raise RuntimeError(self._error_text)


__all__ = [
    "ProcessMcapCaptureSession",
    "ProcessResidentStatusPublisher",
]
