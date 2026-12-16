"""Semantic SDK operations translate at the maintained provider boundary."""
from types import SimpleNamespace

from v3.adapters.motion_interface import MotionInterfaceAdapter
from v3.adapters.v3_control import V3ControlInterfaceAdapter


class Controller:
    def __init__(self):
        self.calls = []
    def current_capture_mode(self):
        return "nincs"
    def current_capture_hz(self):
        return 50
    def status(self):
        return {"runtime_running": True, "runtime_pid": 123, "capture_mode": "nincs", "capture_hz": 50,
                "status": {"private_provider_data": True}}
    def ensure_runtime(self, mode, hz):
        self.calls.append(("prepare", mode, hz))
        return 123
    def prepare_navigation(self):
        self.calls.append(("navigation",))
    def navigate(self, **parameters):
        self.calls.append(("navigate", parameters))
        return {"command_id": "canonical"}


def test_semantic_navigate_uses_identical_canonical_provider_request():
    controller = Controller()
    semantic, legacy = MotionInterfaceAdapter(controller), V3ControlInterfaceAdapter(controller)
    parameters = {"x_m": .2, "y_m": 0., "capture": False, "session_watchdog_s": 5}
    assert semantic.execute("motion.navigate", **parameters) == legacy.execute("v3.command.navigate", **parameters)
    assert controller.calls[0] == controller.calls[1]


def test_session_exposes_only_semantic_resource_state_and_navigation_is_explicit():
    controller = Controller()
    adapter = MotionInterfaceAdapter(controller)
    session = adapter.execute("motion.prepare", capture_mode="nincs", capture_hz=50)
    assert session == {"schema": "R2B4_MOTION_SESSION_V1", "running": True,
                       "recording": {"mode": "nincs", "hz": 50}}
    assert controller.calls == [("prepare", "nincs", 50)]
    adapter.execute("motion.prepare", navigation=True, capture_mode="nincs", capture_hz=50)
    assert controller.calls[-1] == ("navigation",)
