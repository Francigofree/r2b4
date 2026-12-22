"""Saved validation skills on the existing virtual gateway and production SDK host.

This adapter only replaces device-facing session/command entrypoints. Native
V3, Pico, localization, Nav2, deadline proof and worker revocation remain real.
"""
from __future__ import annotations

import os
import shutil
from pathlib import Path
import tempfile
import threading
import time
import uuid

from r2b4_orchestration.robot_runtime import PublicRobotRuntime, serve
from v3.contracts import ExplorePreferences
from v3.robot_interface import RobotInterface


class SkillSession:
    name = "virtual_motion"
    reads = frozenset({"v3.status", "operator.status", "motion.session", "validation.context"})
    capability_names = reads | {"v3.command.stop", "v3.command.explore", "v3.command.follow_person",
        "v3.command.face_person", "v3.command.navigate", "motion.navigate", "motion.prepare", "motion.release"}

    def __init__(self, root, directory, plant, profile, *, validation_context=None, vision_socket=None,
                 cruise_profile=None, slam_status_reader=None, memory_from=None, place_id=None):
        self.plant, self.profile = plant, profile
        self.cruise_profile = cruise_profile or profile
        self.validation_context = validation_context or {"environment": "sim"}
        self.place_id = place_id
        self._lock = threading.Lock()
        self._intent = None
        self._stop = threading.Event()
        # Short Unix paths also work when --output is deeply nested.
        self._transport = tempfile.TemporaryDirectory(prefix="r2b4-sim-skill-", dir="/dev/shm")
        self.socket = Path(self._transport.name) / "robot.sock"
        if memory_from is not None:
            target = directory / "runtime/public_world/state.json"
            if target.exists() or Path(memory_from).stat().st_size > 1_048_576:
                raise ValueError("invalid or already present simulation memory")
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(memory_from, target)
        interface = RobotInterface(project_root=directory, controller=self, adapters=(self,), upper_runtime=False)
        from r2b4_orchestration.person_client import ObjectClient
        self.runtime = PublicRobotRuntime(interface, root=directory, socket_path=self.socket,
            slam_status_reader=slam_status_reader,
            object_client_factory=lambda: ObjectClient(directory, endpoint=directory/"follow.sock", manage_service=False))
        for name in ("room_cruise", "system_validation", "validate_sensors", "validate_drive",
                     "validate_localization", "validate_navigation", "validate_perception",
                     "validate_lifecycle", "validate_behaviors", "follow_person", "patrol_greet",
                     "teach_place", "go_to_place"):
            self.runtime.skill_library.create(name, (root / "robot_skills" / (name + ".py")).read_text())
        # Audio is an explicit simulation boundary, never the real speaker.
        self.runtime.skill_library.create("greet", 'async def run(robot):\n'
            '    return {"status": "SIMULATED", "delivery": "simulated_audio"}\n')
        from r2b4_orchestration.person_client import PersonClient
        self.runtime._person_client = PersonClient(directory, endpoint=directory / "follow.sock",
                                                   manage_service=False)
        # Every unsupported observation fails in this adapter. In particular a
        # saved skill must never launch a physical camera from a simulation.
        self.runtime.skill_observation.close()
        if vision_socket is None:
            self.runtime.skill_observation = _UnavailableObservation()
        else:
            from r2b4_orchestration.skill_observation import SkillObservationAdapter
            from r2b4_orchestration.vision_client import VisionClient
            self.runtime.skill_observation = SkillObservationAdapter(directory,
                client=VisionClient(vision_socket, root=directory, allow_launch=False), environment="sim",
                person_factory=lambda: PersonClient(directory, endpoint=directory / "follow.sock", manage_service=False),
                event_sink=self.runtime._skill_observation_event)
        self._thread = threading.Thread(target=self._serve, name="simulator-sdk-host", daemon=True)
        self._error = None
        self._run_id = None

    def _serve(self):
        try:
            serve(self.runtime.root, self.socket, runtime=self.runtime, stop_event=self._stop)
        except BaseException as exc:
            self._error = exc

    def start(self, duration_s, *, skill="room_cruise"):
        self._thread.start()
        deadline = time.monotonic() + 3
        while not self.socket.exists():
            if self._error or time.monotonic() >= deadline:
                raise RuntimeError(f"SIMULATION_SKILL_HOST_UNAVAILABLE:{self._error}")
            time.sleep(.01)
        if skill == "room_cruise":
            parameters = {"duration_s": duration_s, "capture": False}
        elif skill == "patrol_greet":
            parameters = {"duration_s": duration_s / 2, "check_interval_s": 2.,
                          "approach_timeout_s": min(20., duration_s / 2), "capture": False}
        elif skill == "teach_place":
            parameters = {"entity_id": self.place_id, "name": self.place_id,
                          "request_id": "sim-teach-" + uuid.uuid4().hex}
        elif skill == "go_to_place":
            parameters = {"entity_id": self.place_id, "timeout_s": duration_s}
        else:
            parameters = {"environment": "sim", "exercise_motion": True}
            if skill == "system_validation":
                component = "navigation" if self.validation_context["plan"]["behavior"] == "navigate" else "behaviors"
                parameters["components"] = [component]
        started = self.runtime.execute("skill.run", {"name": skill, "parameters": parameters})
        self._run_id = started["run_id"]

    def capabilities(self):
        return {name: {"kind": "read" if name in self.reads else "action", "supported": True,
                       "available": True, "ready": True} for name in self.capability_names}

    def read(self, resource):
        if resource == "validation.context":
            return self.validation_context
        if resource == "v3.status":
            return self.plant.status
        if resource == "operator.status":
            return {"runtime_running": True, "runtime_pid": os.getpid(), "capture_mode": "full", "capture_hz": 50,
                    "status": self.plant.status}
        if resource == "motion.session":
            return {"schema": "R2B4_MOTION_SESSION_V1", "running": True, "recording": {"mode": "full", "hz": 50}}
        raise KeyError(resource)

    def execute(self, action, **parameters):
        if action == "motion.release":
            if set(parameters) - {"navigation", "following"}:
                raise ValueError("unsupported virtual release parameters")
            if self._intent is not None:
                raise RuntimeError("virtual release requires STOP")
            return self.read("motion.session")
        if action == "motion.prepare":
            if set(parameters) - {"navigation", "following", "capture_mode", "capture_hz"}:
                raise ValueError("unsupported virtual preparation parameters")
            return self.read("motion.session")
        finite = action == "motion.navigate"
        operation = {"motion.navigate": "navigate", "v3.command.navigate": "navigate",
            "v3.command.explore": "explore", "v3.command.follow_person": "follow_person",
            "v3.command.face_person": "face_person"}.get(action)
        with self._lock:
            if action == "v3.command.stop":
                self._intent = None
                self.plant.client.publish_stop("simulation.skill.stop", ttl_ns=200_000_000)
                return {"status": "STOPPED"}
            if operation is None:
                raise KeyError(action)
            parameters = dict(parameters)
            watchdog = parameters.pop("finite_timeout_s", 30) if finite else parameters.pop("session_watchdog_s")
            expected_pid = parameters.pop("expected_runtime_pid", None)
            if expected_pid is not None and (expected_pid != os.getpid() or parameters.get("capture") is not False
                    or parameters.get("capture_mode") != "full" or parameters.get("capture_hz") != 50):
                raise RuntimeError("world goal runtime/capture session changed before admission")
            if type(watchdog) not in (int, float) or not 0 < watchdog <= 150:
                raise ValueError("virtual motion requires a finite bounded deadline")
            intent = {"max_omega_rad_s": parameters.pop("max_omega_rad_s", .6 if operation == "navigate"
                else .5 if operation == "face_person" else self.profile.max_omega_rad_s)}
            if operation != "face_person":
                intent["max_v_mps"] = parameters.pop("max_v_mps", .2 if operation == "navigate" else self.profile.max_v_mps)
            if operation == "explore":
                intent["preferences"] = ExplorePreferences.from_mapping({
                    name: parameters.pop(name, getattr(self.cruise_profile.preferences, name))
                    for name in ExplorePreferences.field_names()})
            if operation == "navigate":
                for name in ("x_m", "y_m", "yaw_rad", "frame_id", "goal_tolerance_m", "yaw_tolerance_rad"):
                    if name in parameters:
                        intent[name] = parameters.pop(name)
            if operation == "follow_person" and "target_track_id" in parameters:
                intent["target_track_id"] = parameters.pop("target_track_id")
            for name in ("capture", "capture_mode", "capture_hz", "session_owner_pid"):
                parameters.pop(name, None)
            if parameters:
                raise ValueError("unsupported virtual motion parameters")
            identity = "simulation.skill." + uuid.uuid4().hex
            self._intent = (identity, time.monotonic_ns() + int(watchdog * 1e9), operation, intent)
        if not finite:
            return {"command_id": identity}
        try:
            while True:
                with self._lock:
                    if self._intent is None or self._intent[0] != identity:
                        return {"status": "CANCELLED", "command_id": identity}
                    expired = time.monotonic_ns() >= self._intent[1]
                status = self.plant.status
                mission, navigation = status.get("mission") or {}, status.get("navigation") or {}
                if mission.get("mission_id") == "mission-" + identity:
                    if navigation.get("status") == "COMPLETE" or mission.get("lifecycle") == "COMPLETED":
                        return {"status": "COMPLETED", "command_id": identity, "mission_id": mission["mission_id"]}
                    if status.get("fault_layer") or mission.get("lifecycle") in {"FAILED", "CANCELLED"}:
                        return {"status": "FAILED", "command_id": identity, "reason": mission.get("stop_reason")}
                if expired:
                    return {"status": "FAILED", "command_id": identity, "reason": "TIMEOUT"}
                time.sleep(.02)
        finally:
            with self._lock:
                if self._intent is not None and self._intent[0] == identity:
                    self._intent = None
                    self.plant.client.publish_stop("simulation.skill.finite_end", ttl_ns=200_000_000)

    def publish(self):
        with self._lock:
            if self._intent is not None:
                identity, deadline, operation, parameters = self._intent
                if time.monotonic_ns() < deadline:
                    getattr(self.plant.client, "publish_" + operation)(identity, ttl_ns=200_000_000, **parameters)
                else:
                    self._intent = None
                    self.plant.client.publish_stop("simulation.skill.watchdog", ttl_ns=200_000_000)

    def status(self):
        return self.runtime.skills.status(self._run_id)

    def close(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=5)
        else:
            self.runtime.close()
        if self._thread.is_alive():
            raise RuntimeError("SIMULATION_SKILL_HOST_CLEANUP_TIMEOUT")
        self._transport.cleanup()
        if self._error is not None:
            raise self._error


class _UnavailableObservation:
    capability_names = frozenset({"observe.open", "observe.status", "observe.close", "observe.events",
        "observe.finish", "media.recorder.open", "media.recorder.close"})

    def descriptors(self):
        return {name: {"kind": "action", "supported": False, "available": False, "ready": False,
                       "reason": "SIMULATION_CAPABILITY_UNAVAILABLE"} for name in self.capability_names}

    def call(self, *args, **kwargs):
        raise RuntimeError("SIMULATION_CAPABILITY_UNAVAILABLE")

    def close_invocation(self, *args):
        pass

    def close(self):
        pass
