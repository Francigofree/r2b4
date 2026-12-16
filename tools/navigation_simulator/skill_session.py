"""Saved Room Cruise on the existing virtual gateway and production SDK host.

This adapter only replaces device-facing session/command entrypoints. Native
V3, Pico, localization, Nav2, deadline proof and worker revocation remain real.
"""
from __future__ import annotations

import os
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
    reads = frozenset({"v3.status", "operator.status", "motion.session"})
    capability_names = reads | {"v3.command.stop", "v3.command.explore", "motion.prepare"}

    def __init__(self, root, directory, plant, profile):
        self.plant, self.profile = plant, profile
        self._lock = threading.Lock()
        self._intent = None
        self._stop = threading.Event()
        # Short Unix paths also work when --output is deeply nested.
        self._transport = tempfile.TemporaryDirectory(prefix="r2b4-sim-skill-", dir="/dev/shm")
        self.socket = Path(self._transport.name) / "robot.sock"
        interface = RobotInterface(project_root=directory, controller=self, adapters=(self,), upper_runtime=False)
        self.runtime = PublicRobotRuntime(interface, root=directory, socket_path=self.socket)
        self.runtime.skill_library.create("room_cruise", (root / "robot_skills/room_cruise.py").read_text())
        self._thread = threading.Thread(target=self._serve, name="simulator-sdk-host", daemon=True)
        self._error = None
        self._run_id = None

    def _serve(self):
        try:
            serve(self.runtime.root, self.socket, runtime=self.runtime, stop_event=self._stop)
        except BaseException as exc:
            self._error = exc

    def start(self, duration_s):
        self._thread.start()
        deadline = time.monotonic() + 3
        while not self.socket.exists():
            if self._error or time.monotonic() >= deadline:
                raise RuntimeError(f"SIMULATION_SKILL_HOST_UNAVAILABLE:{self._error}")
            time.sleep(.01)
        started = self.runtime.execute("skill.run", {"name": "room_cruise", "parameters": {
            "duration_s": duration_s, "capture": False}})
        self._run_id = started["run_id"]

    def capabilities(self):
        return {name: {"kind": "read" if name in self.reads else "action", "supported": True,
                       "available": True, "ready": True} for name in self.capability_names}

    def read(self, resource):
        if resource == "v3.status":
            return self.plant.status
        if resource == "operator.status":
            return {"runtime_running": True, "runtime_pid": os.getpid(), "capture_mode": "full", "capture_hz": 50}
        if resource == "motion.session":
            return {"schema": "R2B4_MOTION_SESSION_V1", "running": True, "recording": {"mode": "full", "hz": 50}}
        raise KeyError(resource)

    def execute(self, action, **parameters):
        if action == "motion.prepare":
            return self.read("motion.session")
        with self._lock:
            if action == "v3.command.stop":
                self._intent = None
                self.plant.client.publish_stop("simulation.skill.stop", ttl_ns=200_000_000)
                return {"status": "STOPPED"}
            if action != "v3.command.explore":
                raise KeyError(action)
            parameters = dict(parameters)
            preferences = ExplorePreferences.from_mapping({
                name: parameters.pop(name, getattr(self.profile.preferences, name))
                for name in ExplorePreferences.field_names()})
            intent = {"max_v_mps": parameters.pop("max_v_mps", self.profile.max_v_mps),
                      "max_omega_rad_s": parameters.pop("max_omega_rad_s", self.profile.max_omega_rad_s),
                      "preferences": preferences}
            watchdog = parameters.pop("session_watchdog_s")
            for name in ("capture", "capture_mode", "capture_hz", "session_owner_pid"):
                parameters.pop(name, None)
            if parameters:
                raise ValueError("unsupported virtual cruise parameters")
            command_id = "simulation.skill." + uuid.uuid4().hex
            self._intent = (command_id, time.monotonic_ns() + int(watchdog * 1e9), intent)
            return {"command_id": command_id}

    def publish(self):
        with self._lock:
            if self._intent is not None:
                identity, deadline, parameters = self._intent
                if time.monotonic_ns() < deadline:
                    self.plant.client.publish_explore(identity, ttl_ns=200_000_000, **parameters)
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
