"""Translate the semantic SDK surface to the maintained V3 motion provider."""
from __future__ import annotations

from .operator import OperatorInterfaceAdapter
from .v3_control import V3ControlInterfaceAdapter


class MotionInterfaceAdapter:
    name = "motion"
    actions = {
        "motion.prepare": "operator.runtime.start",
        "motion.release": "operator.runtime.start",
        "motion.navigate": "v3.command.navigate",
        "motion.move_relative": "v3.command.move_relative",
        "motion.turn_by": "v3.command.turn_by",
        "motion.face_person": "v3.command.face_person",
        "motion.follow_person": "v3.command.follow_person",
    }
    read_capability_names = frozenset({"motion.session"})
    capability_names = frozenset(actions) | read_capability_names

    def __init__(self, controller):
        self.control = V3ControlInterfaceAdapter(controller)
        self.operator = OperatorInterfaceAdapter(controller)

    def read_capability(self, resource):
        if resource == "motion.session":
            return {"kind": "read", "supported": True, "available": True, "ready": True}

    def capabilities(self):
        control, operator = self.control.capabilities(), self.operator.capabilities()
        result = {"motion.session": self.read_capability("motion.session")}
        for name, target in self.actions.items():
            descriptor = (operator if target.startswith("operator.") else control)[target]
            result[name] = {**descriptor, "name": name, "provider": "v3"}
            if name == "motion.prepare":
                result[name]["parameters"] = {"navigation": {"type": "boolean"},
                    "following": {"type": "boolean"},
                    "capture_mode": {"type": "string"}, "capture_hz": {"type": "number"}}
            elif name == "motion.release":
                result[name]["parameters"] = {"navigation": {"type": "boolean"}, "following": {"type": "boolean"}}
        return result

    def read(self, resource):
        if resource != "motion.session":
            raise KeyError(resource)
        status = self.operator.read("operator.status")
        # A session describes resource ownership, never sensor freshness or
        # positive motion permission. No layers, MCU fields or raw status leak.
        return {"schema": "R2B4_MOTION_SESSION_V1", "running": status["runtime_running"],
                "recording": {"mode": status.get("capture_mode"), "hz": status.get("capture_hz")}}

    def execute(self, action, **parameters):
        if action == "motion.release":
            if (not parameters or set(parameters) - {"navigation", "following"}
                    or any(type(v) is not bool for v in parameters.values()) or not any(parameters.values())):
                raise ValueError("motion.release requires navigation/following bool selection")
            for name in ("navigation", "following"):
                if parameters.get(name):
                    self.operator.controller.release_navigation(following=name == "following")
            return self.read("motion.session")
        navigation = parameters.pop("navigation", False) if action == "motion.prepare" else False
        following = parameters.pop("following", False) if action == "motion.prepare" else False
        if type(navigation) is not bool or type(following) is not bool:
            raise ValueError("navigation/following must be bool")
        target = self.actions[action]
        adapter = self.operator if target.startswith("operator.") else self.control
        result = adapter.execute(target, **parameters)
        if navigation:
            self.operator.controller.prepare_navigation()
        if following:
            self.operator.controller.prepare_navigation(following=True)
        return self.read("motion.session") if action == "motion.prepare" else result
