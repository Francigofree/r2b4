"""Async client of the common RobotInterface and invocation-owned sessions.

Each request has its own bounded socket. Event waiting never holds the host's
request slots, and STOP can proceed while a motion or media call is waiting.
"""
from __future__ import annotations

import asyncio
import json
import math
import inspect
import types
import sys
import threading
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path

from .robot_protocol import MAX_REPLY_BYTES, MAX_REQUEST_BYTES, SCHEMA, socket_path_for


# Runtime: <=35 s before PID +20 s readiness; Nav2: <=30 s startup
# +5 s cleanup. Leave transport headroom beyond these sequential owner bounds.
# This is preparation, never a motion duration or evidence lifetime.
MOTION_PREPARE_TIMEOUT_S = 100.0


class RobotEvent(dict):
    def __getattr__(self, name):
        try:
            return self[name]
        except KeyError as exc:
            raise AttributeError(name) from exc


class AsyncRobotSDK:
    def __init__(self, socket_path=None, *, invocation_id=None, root=None, timeout_s=35.0,
                 prepare_timeout_s=MOTION_PREPARE_TIMEOUT_S):
        self.root = Path(root or Path.cwd()).resolve()
        self.socket_path = Path(socket_path or socket_path_for(self.root))
        self.invocation_id = invocation_id
        self.timeout_s = timeout_s
        if (type(prepare_timeout_s) not in (int, float) or not math.isfinite(prepare_timeout_s)
                or prepare_timeout_s <= 0):
            raise ValueError("prepare_timeout_s must be finite and positive")
        self.prepare_timeout_s = prepare_timeout_s
        self._sessions = set()
        self._photo_thread = None
        self._photo_cancel = None
        self._activity_id = ContextVar("r2b4_activity_id", default=None)
        self.skill = SkillClient(self)
        self.events = EventClient(self)
        self.media = MediaClient(self)
        self.hri = HriClient(self)
        self.maps = MapClient(self)

    async def request(self, operation, *, timeout_s=None, **arguments):
        request = {"schema": SCHEMA, "operation": operation, **arguments}
        if self.invocation_id is not None:
            request["invocation_id"] = self.invocation_id
        if self._activity_id.get() is not None:
            request["activity_id"] = self._activity_id.get()
        payload = json.dumps(request, allow_nan=False, separators=(",", ":")).encode() + b"\n"
        if len(payload) > MAX_REQUEST_BYTES:
            raise ValueError("public robot request exceeded its bound")
        async def exchange(*, reconnect=False):
            while True:
                try:
                    reader, writer = await asyncio.open_unix_connection(str(self.socket_path), limit=MAX_REPLY_BYTES)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if not reconnect:
                        raise
                    # Only a preceding non-dispatch receipt permits waiting for
                    # the replacement socket. No failed send/read is replayed.
                    await asyncio.sleep(.025)
            try:
                writer.write(payload)
                await writer.drain()
                line = await reader.readline()
                if not line or len(line) > MAX_REPLY_BYTES or not line.endswith(b"\n"):
                    raise ValueError("public robot reply exceeded its bound or was incomplete")
                response = json.loads(line)
                if response.get("schema") != SCHEMA:
                    raise RuntimeError("public robot response schema mismatch")
                if response.get("error"):
                    raise RuntimeError(response["error"])
                return response.get("result")
            finally:
                writer.close()
                await writer.wait_closed()
        async def request_until_dispatched():
            reconnect = False
            while True:
                try:
                    return await exchange(reconnect=reconnect)
                except RuntimeError as exc:
                    if str(exc) != "RuntimeError:PUBLIC_HOST_RESTARTING":
                        raise
                    reconnect = True
                    await asyncio.sleep(.05)
        return await asyncio.wait_for(request_until_dispatched(), self.timeout_s if timeout_s is None else timeout_s)

    async def capabilities(self):
        return await self.request("capabilities")

    @contextmanager
    def activity_scope(self, activity_id):
        """Bind child requests and their cleanup to one Brain-owned activity.

        A cancelled task retains this identity; a delayed request cannot borrow
        the next activity's dispatch permission in the same skill invocation.
        """
        if not isinstance(activity_id, str) or not 0 < len(activity_id) <= 96:
            raise ValueError("activity_id must be a bounded identity")
        token = self._activity_id.set(activity_id)
        try:
            yield
        finally:
            self._activity_id.reset(token)

    async def read(self, resource):
        return await self.request("read", resource=resource)

    async def query(self, query=None, **parameters):
        """Query facts, recent episodes, or dated durable ``kind='memories'``.

        Memory date filters are timezone-qualified ``since_utc`` (inclusive)
        and ``until_utc`` (exclusive); page with memory_status.next_after_sequence.
        Historical coordinates are never current navigation evidence.
        """
        value = query.to_jsonable() if hasattr(query, "to_jsonable") else query if query is not None else parameters
        return await self.request("query", query=value)

    async def spatial_query(self, query=None, **parameters):
        value = query.to_jsonable() if hasattr(query, "to_jsonable") else query if query is not None else parameters
        return await self.request("spatial_query", query=value)

    async def call(self, action, **parameters):
        if action in {"camera.photo", "camera.video"}:
            # Media encoding/file I/O belongs in this consumer, never behind
            # the host action lock needed for phase cleanup and recovery.
            from r2b4_perception.camera_media import capture_photo, capture_h264_video
            if self.invocation_id is not None:
                await self.skill.status(self.invocation_id)
            if action == "camera.photo":
                return await self._capture_photo(capture_photo, parameters)
            cancelled = threading.Event()
            try:
                return await asyncio.to_thread(capture_h264_video, root=self.root,
                                               cancel_event=cancelled, **parameters)
            finally:
                cancelled.set()
        if action in {"motion.move_relative", "motion.turn_by", "motion.navigate"}:
            duration = parameters.get("finite_timeout_s", 90)
            if type(duration) not in (int, float) or not math.isfinite(duration) or not 0 < duration <= 3600:
                raise ValueError("finite_timeout_s must be in (0, 3600]")
            return await self.request("call", action=action, parameters=parameters,
                timeout_s=self.prepare_timeout_s + duration + 10)
        if action == "motion.prepare":
            try:
                return await self.request("call", action=action, parameters=parameters,
                    timeout_s=self.prepare_timeout_s)
            except asyncio.TimeoutError as exc:
                raise TimeoutError(f"motion.prepare exceeded its {self.prepare_timeout_s:g}s preparation budget") from exc
        if action == "vision.observe":
            # Calibrated image bytes go directly producer -> requesting skill,
            # independently of the compact host socket/control interpreter.
            from .vision_client import VisionClient
            if self.invocation_id is not None:
                await self.skill.status(self.invocation_id)
            stream = parameters.pop("stream", "lores")
            if parameters:
                raise ValueError("unknown vision.observe parameters")
            return await asyncio.to_thread(VisionClient(root=self.root).observe, stream_name=stream)
        return await self.request("call", action=action, parameters=parameters)

    execute = call

    async def _capture_photo(self, capture, parameters):
        # A cancelled incidental save must not enter asyncio.run()'s default
        # executor join at worker exit. A blocked filesystem may lose this
        # photo, but cannot delay STOP or leave a queue of media threads.
        if self._photo_thread is not None and self._photo_thread.is_alive():
            raise RuntimeError("CAMERA_PHOTO_BUSY")
        loop = asyncio.get_running_loop()
        result = loop.create_future()
        cancelled = self._photo_cancel = threading.Event()

        def finish(value, error):
            if not result.done():
                if error is None:
                    result.set_result(value)
                else:
                    result.set_exception(error)

        def run():
            value = error = None
            try:
                value = capture(root=self.root, cancel_event=cancelled, **parameters)
            except Exception as exc:
                error = exc
            try:
                loop.call_soon_threadsafe(finish, value, error)
            except RuntimeError:
                pass  # The worker/client has already closed its event loop.

        self._photo_thread = threading.Thread(target=run, name="r2b4-photo-save", daemon=True)
        self._photo_thread.start()
        try:
            return await result
        finally:
            cancelled.set()

    async def stop(self):
        return await self.request("stop", timeout_s=5.0)

    def observe(self, *, region=None, object_kind="person", **parameters):
        return Observer(self, {"region": region, "object_kind": object_kind, **parameters})

    def measurements(self):
        return MeasurementSession(self)

    def objects(self):
        return ObjectObservationSession(self)

    async def result(self, run_id):
        return await self.skill.status(run_id)

    async def cancel(self, run_id):
        return await self.skill.stop(run_id)

    async def close(self):
        if self._photo_cancel is not None:
            self._photo_cancel.set()
        await self.hri.close()
        await asyncio.gather(*(session.close() for session in tuple(self._sessions)), return_exceptions=True)


class MapClient:
    """Use the installed SLAM owner's save/selection workflow, without motion.

    Selection/new apply on the next mapping start and retain the owner's
    existing refusal while SLAM or its consumers are running.
    """
    def __init__(self, robot):
        self.robot = robot

    async def _call(self, operation, *arguments):
        from tools import slam_toolbox
        if self.robot.invocation_id is not None:
            await self.robot.skill.status(self.robot.invocation_id)
        return await asyncio.to_thread(getattr(slam_toolbox, operation), self.robot.root, *arguments)

    async def status(self):
        return await self._call("status")

    async def save(self, name=None):
        return await self._call("save", name)

    async def select(self, name, *, initial_pose=None, mode="localization"):
        return await self._call("select_map", name, initial_pose, mode)

    async def new(self):
        return await self._call("new_map")


class HriClient:
    """Await audio delivery or one transcript through the shared voice owner."""

    def __init__(self, robot):
        self.robot = robot
        self._jobs = set()

    async def speak(self, text, *, timeout_s=30):
        result = await self._run("hri.speak", text=text, timeout_s=timeout_s)
        if result["status"] == "TIMEOUT":
            raise TimeoutError("HRI_SPEECH_TIMEOUT")
        return result

    async def listen(self, *, timeout_s=10):
        return await self._run("hri.listen", timeout_s=timeout_s)

    async def ask(self, question, *, timeout_s=30):
        return await self._run("hri.ask", text=question, timeout_s=timeout_s)

    async def _run(self, action, **parameters):
        submission = asyncio.create_task(self.robot.call(action, **parameters))
        try:
            accepted = await asyncio.shield(submission)
        except asyncio.CancelledError:
            # The host may already have admitted audio before its receipt
            # reaches us. Keep that receipt alive long enough to cancel it.
            def cancel_submitted(done):
                try:
                    receipt = done.result()
                except (Exception, asyncio.CancelledError):
                    return
                asyncio.create_task(self._cancel(receipt["job_id"]))
            submission.add_done_callback(cancel_submitted)
            raise
        job_id = accepted["job_id"]
        self._jobs.add(job_id)
        done = False
        try:
            async def wait():
                while True:
                    try:
                        result = await self.robot.call("hri.job", job_id=job_id)
                    except RuntimeError as exc:
                        if str(exc).removeprefix("RuntimeError:") != "HRI_VOICE_SERVICE_TIMEOUT":
                            raise
                        # The accepted job remains owned by the voice service.
                        # Retry only this read, within the same audio deadline;
                        # a submission timeout must never duplicate speech.
                        await asyncio.sleep(.05)
                        continue
                    status = result["status"]
                    if (status in {"PLAYED", "HEARD", "TIMEOUT", "CANCELLED", "FAILED"}
                            and action in {"hri.ask", "hri.listen"}
                            and result.get("microphone_released") is not True):
                        await asyncio.sleep(.05)
                        continue
                    if status in {"PLAYED", "HEARD", "TIMEOUT"}:
                        return result
                    if status in {"CANCELLED", "FAILED"}:
                        raise RuntimeError("HRI_AUDIO_" + status + ":" + str(result.get("error", "")))
                    if status not in {"QUEUED", "RUNNING"}:
                        raise RuntimeError("HRI_AUDIO_INVALID_RECEIPT")
                    await asyncio.sleep(.05)
            result = await asyncio.wait_for(wait(), parameters["timeout_s"] + 2)
            done = True
            return result
        finally:
            self._jobs.discard(job_id)
            if not done:
                await self._cancel(job_id)

    async def _cancel(self, job_id):
        try:
            async def released():
                receipt = await self.robot.call("hri.cancel", job_id=job_id)
                while receipt.get("microphone_released") is not True:
                    await asyncio.sleep(.05)
                    receipt = await self.robot.call("hri.job", job_id=job_id)
            await asyncio.shield(asyncio.wait_for(released(), 1))
        except (OSError, RuntimeError, asyncio.TimeoutError):
            pass  # Invocation revocation/owner death independently releases audio.

    async def close(self):
        await asyncio.gather(*(self._cancel(job_id) for job_id in tuple(self._jobs)), return_exceptions=True)


class MeasurementSession:
    """An independent sensor/pose demand, with no motor or runtime handle."""
    def __init__(self, robot):
        self.robot, self.handle = robot, None

    async def __aenter__(self):
        opened = await self.robot.call("measurements.open")
        self.handle = opened["handle"]
        self.robot._sessions.add(self)
        return self

    async def snapshot(self):
        if self.handle is None:
            raise RuntimeError("MEASUREMENT_SESSION_CLOSED")
        return await self.robot.call("measurements.snapshot", handle=self.handle)

    async def close(self):
        if self.handle is not None:
            handle, self.handle = self.handle, None
            try:
                await self.robot.call("measurements.close", handle=handle)
            finally:
                self.robot._sessions.discard(self)

    async def __aexit__(self, *_):
        await self.close()


class ObjectObservationSession(MeasurementSession):
    async def __aenter__(self):
        self.handle = (await self.robot.call("objects.open"))["handle"]
        self.robot._sessions.add(self)
        return self

    async def snapshot(self):
        if self.handle is None:
            raise RuntimeError("OBJECT_SESSION_CLOSED")
        return await self.robot.call("objects.snapshot", handle=self.handle)

    async def close(self):
        if self.handle is not None:
            handle, self.handle = self.handle, None
            try:
                await self.robot.call("objects.close", handle=handle)
            finally:
                self.robot._sessions.discard(self)


class SkillClient:
    def __init__(self, robot):
        self.robot = robot

    async def list(self, search="", *, level=None, category=None):
        """Discover without importing; repository skill levels range from 0 to 3."""
        if not isinstance(search, str) or len(search) > 512:
            raise ValueError("skill search must be a bounded string")
        if level is not None and (type(level) is not int or not 0 <= level <= 3):
            raise ValueError("skill level must be an integer in [0, 3]")
        rows = await self.robot.read("skill.list")
        return [row for row in rows if (level is None or row.get("level") == level)
                and (category is None or row.get("category") == category)
                and (not search or search.casefold() in str(row).casefold())]

    async def describe(self, name):
        return await self.robot.call("skill.describe", name=name)

    async def source(self, name):
        return await self.robot.call("skill.source", name=name)

    async def copy(self, name, new_name):
        return await self.robot.call("skill.copy", name=name, new_name=new_name)

    async def create(self, name, source, description="", *, test_source=None):
        parameters = {"name": name, "source": source, "description": description}
        if test_source is not None:
            parameters["test_source"] = test_source
        return await self.robot.call("skill.create", **parameters)

    async def update(self, name, source, description="", *, test_source=None):
        parameters = {"name": name, "source": source, "description": description}
        if test_source is not None:
            parameters["test_source"] = test_source
        return await self.robot.call("skill.update", **parameters)

    async def run(self, name, **parameters):
        return await self.robot.call("skill.run", name=name, parameters=parameters)

    async def invoke(self, name, **parameters):
        """Call a related skill in this worker, retaining the same invocation."""
        source = await self.source(name)
        module = types.ModuleType("_r2b4_subskill_" + name + "_" + source["source_hash"])
        module.__file__ = source["source_path"]
        module.__package__ = ""
        sys.modules[module.__name__] = module
        exec(compile(source["source"], module.__file__, "exec"), module.__dict__)
        value = module.run(self.robot, **parameters)
        return await value if inspect.isawaitable(value) else value

    async def sequence(self, steps):
        """Invoke a bounded list in order, in this invocation; fail/cancel stops it.

        Use ordinary Python with invoke() when later parameters depend on an
        earlier result. No second worker or independent motion owner is created.
        """
        if not isinstance(steps, (list, tuple)) or not 1 <= len(steps) <= 64:
            raise ValueError("sequence needs 1..64 steps")
        prepared = []
        for step in steps:
            if (not isinstance(step, dict) or set(step) - {"name", "parameters"}
                    or not isinstance(step.get("name"), str) or not step["name"]
                    or not isinstance(step.get("parameters", {}), dict)):
                raise ValueError("each step needs name and optional parameters object")
            prepared.append((step["name"], dict(step.get("parameters", {}))))
        results = []
        for name, parameters in prepared:
            result = await self.invoke(name, **parameters)
            if isinstance(result, dict) and result.get("status") in {"FAILED", "CANCELLED", "TIMEOUT"}:
                raise RuntimeError("SKILL_STEP_FAILED:" + name + ":" + str(result))
            results.append(result)
        return results

    async def task(self, name, parameters=None, *, timeout_s=90, announce=True, on_selected=None):
        """Execute this repository recipe on the existing goal and cursor.

        The skill owns its recipe and result semantics. This is the same SDK
        node dispatcher used when an autonomous policy selects the recipe.
        on_selected is a synchronous, nonblocking observation callback owned
        by the caller; it cannot grant motion or change the graph cursor.
        """
        from .life_execution import run_task
        return await run_task(self.robot, name, parameters or {}, timeout_s=timeout_s, announce=announce,
                              on_selected=on_selected)

    async def _task_recipe(self, activity):
        """Load only the recipe source admitted by the host for this node."""
        source = await self.source(activity["task_skill"])
        if source["source_hash"] != activity["task_source_hash"]:
            raise RuntimeError("SKILL_RECIPE_SOURCE_CHANGED")
        key = (activity["task_skill"], source["source_hash"])
        cache = getattr(self, "_task_recipes", None)
        if cache is None:
            self._task_recipes = cache = {}
        if key not in cache:
            module = types.ModuleType("_r2b4_task_"+key[0]+"_"+key[1])
            module.__file__, module.__package__ = source["source_path"], ""
            sys.modules[module.__name__] = module
            exec(compile(source["source"], module.__file__, "exec"), module.__dict__)
            cache[key] = module.Task
        return cache[key]

    async def test(self, name, *, timeout_s=30):
        return await self.robot.call("skill.test", name=name, timeout_s=timeout_s)

    async def status(self, run_id=None):
        return await self.robot.call("skill.status", **({"run_id": run_id} if run_id is not None else {}))

    async def stop(self, run_id=None, reason="STOP"):
        return await self.robot.call("skill.stop", reason=reason, **({"run_id": run_id} if run_id is not None else {}))


class EventClient:
    def __init__(self, robot):
        self.robot = robot
        self.cursor = 0
        self.pending = []

    async def wait(self, source=None, *, timeout_s=None, kinds=None):
        if source is not None:
            return await source.wait(timeout_s=timeout_s)
        deadline = _deadline(timeout_s)
        while True:
            if self.pending:
                return self.pending.pop(0)
            remaining = None if deadline is None else deadline - asyncio.get_running_loop().time()
            if remaining is not None and remaining <= 0:
                return None
            try:
                request = self.robot.request("events", after_sequence=self.cursor, kinds=kinds)
                page = await request if remaining is None else await asyncio.wait_for(request, remaining)
            except asyncio.TimeoutError:
                return None
            self.cursor = page["next_sequence"]
            if page["lost_events"]:
                self.pending.append(RobotEvent(kind="coverage_gap", lost_events=page["lost_events"],
                                               sequence=self.cursor))
            self.pending.extend(RobotEvent(row) for row in page["events"])
            if self.pending:
                continue
            if not await _pause(deadline):
                return None


def _deadline(timeout_s):
    if timeout_s is None:
        return None
    if type(timeout_s) not in {int, float} or not math.isfinite(timeout_s) or timeout_s < 0:
        raise ValueError("timeout_s must be finite and non-negative")
    return asyncio.get_running_loop().time() + timeout_s


async def _pause(deadline):
    remaining = None if deadline is None else deadline - asyncio.get_running_loop().time()
    if remaining is not None and remaining <= 0:
        return False
    await asyncio.sleep(0.1 if remaining is None else min(0.1, remaining))
    return True


class Observer:
    def __init__(self, robot, parameters):
        self.robot, self.parameters = robot, parameters
        self.handle = None
        self.cursor = 0
        self.pending = []
        self._owner_offset_ns = 0

    async def __aenter__(self):
        before = asyncio.get_running_loop().time()
        result = await self.robot.call("observe.open", **self.parameters)
        self.handle = result["handle"]
        if result.get("status") != "READY":
            await self.close()
            raise RuntimeError("OBSERVER_NOT_READY")
        # Linux local processes share the monotonic clock. Explicit owner time
        # also makes the deadline translation visible for alternate producers.
        after = asyncio.get_running_loop().time()
        self._owner_offset_ns = (0 if result.get("clock_domain") == "host_monotonic" else
                                result["monotonic_ns"] - int((before + after) * 0.5 * 1e9))
        self.robot._sessions.add(self)
        return self

    async def __aexit__(self, *_):
        await self.close()

    async def status(self):
        if self.handle is None:
            raise RuntimeError("OBSERVER_CLOSED")
        return await self.robot.call("observe.status", handle=self.handle)

    async def person_state(self):
        if self.handle is None:
            raise RuntimeError("OBSERVER_CLOSED")
        return await self.robot.call("observe.person_state", handle=self.handle)

    async def close_person_state(self):
        if self.handle is None:
            raise RuntimeError("OBSERVER_CLOSED")
        return await self.robot.call("observe.person_close", handle=self.handle)

    async def close(self):
        if self.handle is not None:
            handle, self.handle = self.handle, None
            try:
                await self.robot.call("observe.close", handle=handle)
            finally:
                self.robot._sessions.discard(self)

    def _ingest(self, page):
        if page.get("lost_events"):
            self.pending.append(RobotEvent(kind="coverage_gap", reason="EVENT_HISTORY_GAP",
                                          lost_events=page["lost_events"]))
        for event in page.get("events", []):
            sequence = event["sequence"]
            if sequence > self.cursor:
                self.pending.append(RobotEvent(event))
                self.cursor = sequence

    async def wait(self, *, timeout_s=None):
        deadline = _deadline(timeout_s)
        until_ns = None if deadline is None else int(deadline * 1e9) + self._owner_offset_ns
        while True:
            if self.pending:
                if until_ns is not None and self.pending[0].get("measurement_monotonic_ns", 0) > until_ns:
                    return None
                return self.pending.pop(0)
            remaining = None if deadline is None else deadline - asyncio.get_running_loop().time()
            if remaining is not None and remaining <= 0:
                return None
            try:
                request = self.robot.call("observe.events", handle=self.handle, after_sequence=self.cursor)
                page = await request if remaining is None else await asyncio.wait_for(request, remaining)
            except asyncio.TimeoutError:
                return None
            self._ingest(page)
            if self.pending:
                continue
            if page.get("status") in {"FAILED", "CLOSED"}:
                return RobotEvent(kind="capability_failed", reason=page.get("reason", page["status"]))
            if not await _pause(deadline):
                return None

    async def finish_events(self, *, until, timeout_s=5):
        deadline = _deadline(timeout_s)
        until_ns = int(until * 1e9) + self._owner_offset_ns
        while True:
            while self.pending:
                event = self.pending.pop(0)
                if event.get("measurement_monotonic_ns", 0) <= until_ns:
                    yield event
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                yield RobotEvent(kind="coverage_gap", reason="INTERVAL_CLOSURE_TIMEOUT")
                return
            try:
                page = await asyncio.wait_for(self.robot.call("observe.finish", handle=self.handle,
                    until_monotonic_ns=until_ns, timeout_s=remaining, after_sequence=self.cursor), remaining)
            except asyncio.TimeoutError:
                yield RobotEvent(kind="coverage_gap", reason="INTERVAL_CLOSURE_TIMEOUT")
                return
            self._ingest(page)
            while self.pending:
                event = self.pending.pop(0)
                if event.get("measurement_monotonic_ns", 0) <= until_ns:
                    yield event
            if page.get("finished") and self.cursor >= page.get("latest_sequence", self.cursor):
                if page.get("partial"):
                    yield RobotEvent(kind="coverage_gap", reason="INTERVAL_CLOSURE_PARTIAL")
                return
            if not await _pause(deadline):
                yield RobotEvent(kind="coverage_gap", reason="INTERVAL_CLOSURE_TIMEOUT")
                return


class MediaClient:
    def __init__(self, robot):
        self.robot = robot

    def event_recorder(self, observer, **parameters):
        return Recorder(self.robot, observer, parameters)


class Recorder:
    def __init__(self, robot, observer, parameters):
        self.robot, self.observer, self.parameters = robot, observer, parameters
        self.handle = None

    async def __aenter__(self):
        result = await self.robot.call("media.recorder.open", observer=self.observer.handle, **self.parameters)
        self.handle = result["handle"]
        if result.get("status") != "READY":
            await self.__aexit__()
            raise RuntimeError("RECORDER_NOT_READY")
        self.robot._sessions.add(self)
        return self

    async def __aexit__(self, *_):
        await self.close()

    async def close(self):
        if self.handle is not None:
            handle, self.handle = self.handle, None
            await self.robot.call("media.recorder.close", handle=handle)
        self.robot._sessions.discard(self)

    async def start_event_clip(self, event):
        return await self.robot.call("media.recorder.start_event_clip", handle=self.handle, event=dict(event))

    async def finish(self, *, timeout_s=5):
        return await self.robot.call("media.recorder.finish", handle=self.handle, timeout_s=timeout_s)

    async def status(self):
        return await self.robot.call("media.recorder.status", handle=self.handle)


__all__ = ["AsyncRobotSDK", "RobotEvent"]
