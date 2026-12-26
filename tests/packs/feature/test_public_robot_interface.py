from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from r2b4_orchestration.robot_runtime import PublicRobotClient
from r2b4_voice.robot_context import RobotContextBuilder
from r2b4_perception.vision_media_socket import VisionClient
from v3.robot_interface import RobotInterface, RobotInterfaceError


class Controller:
    def __init__(self, project_root, **_kwargs):
        self.root = project_root
        self.calls = []
        self.status_value = {
            "state": "RUNNING", "ready_for_active": True, "tick_id": 4,
            "monotonic_ns": 10, "enabled": False, "fault_layer": None,
            "world": {"blocked": True, "person_tracks": []},
            "mission": {"mission_id": "mission-local"}, "navigation": {},
        }

    def status(self):
        return {"runtime_running": True, "runtime_pid": 123, "status": self.status_value}

    def live_runtime_status(self):
        return self.status_value

    def current_capture_mode(self):
        return "nincs"

    def current_capture_hz(self):
        return 10

    def current_capture_path(self):
        return None

    def stop(self, *, wait_idle=True):
        self.calls.append(("stop", {}))

    def forward(self, speed, **parameters):
        self.calls.append(("forward", {"speed": speed, **parameters}))
        return SimpleNamespace(command_id="local-forward")

    def roomcruise(self, **_parameters):
        raise AssertionError("public Room Cruise must enter the Behavior System")

    def followperson(self, **_parameters):
        raise AssertionError("public Follow Person must enter the Behavior System")


@pytest.fixture
def composed(monkeypatch, tmp_path):
    calls = []
    world = {"facts": [{"entity_id": "door", "value": "open", "age_ns": 100,
                        "confidence": 0.4, "state": "LIKELY", "lineage": ["frame-1"]}]}
    behavior = {"name": "room_cruise", "lifecycle": "ACTIVE", "behavior_id": "behavior-1"}

    def request(client, operation, **arguments):
        calls.append((client.socket_path, operation, arguments))
        if operation == "execute" and arguments.get("action") == "skill.run":
            return {"run_id": "upper-skill", "state": "STARTING"}
        if operation == "read":
            return {"world.snapshot": world, "behavior.state": behavior,
                    "robot.state": {"world": world, "active_behavior": behavior}}[arguments["resource"]]
        return {"command_id": "upper-command", "mission_id": "mission-upper", "lifecycle": "STARTING"}

    monkeypatch.setattr(PublicRobotClient, "request", request)
    monkeypatch.setattr(PublicRobotClient, "preempt", lambda client, reason: calls.append((client.socket_path, "preempt", {"reason": reason})))
    monkeypatch.setattr(PublicRobotClient, "revoke", lambda client, reason: calls.append((client.socket_path, "revoke", {"reason": reason})))
    monkeypatch.setattr(VisionClient, "status", lambda client: {"camera_state": "OFF"})
    controller = Controller(tmp_path)
    interface = RobotInterface(project_root=tmp_path, controller=controller)
    return SimpleNamespace(interface=interface, controller=controller, calls=calls, world=world, behavior=behavior)


def test_default_interface_routes_legacy_behaviors_to_one_public_service(composed):
    first = composed.interface.execute("v3.command.explore", max_v_mps=0.1)
    second = composed.interface.execute("v3.command.follow_person", max_v_mps=0.1)
    requests = [(operation, arguments) for _, operation, arguments in composed.calls if operation == "execute"]
    assert requests == [
        ("execute", {"action": "behavior.room_cruise", "parameters": {"max_v_mps": 0.1}}),
        ("execute", {"action": "behavior.follow_person", "parameters": {"max_v_mps": 0.1}}),
    ]
    assert first["command_id"] == second["command_id"] == "upper-command"
    other = RobotInterface(project_root=composed.controller.root, controller=composed.controller)
    assert other.read("world.snapshot") == composed.world
    assert len({str(path) for path, _, _ in composed.calls}) == 1
    assert composed.controller.calls == []


def test_status_reads_skip_action_discovery_but_keep_live_availability(monkeypatch, composed):
    adapter = next(a for a in composed.interface.adapters if a.name == "v3_control")
    def forbidden():
        raise AssertionError("a status read must not discover the action catalog")
    monkeypatch.setattr(adapter, "capabilities", forbidden)
    monkeypatch.setattr(composed.controller, "status", forbidden)
    assert composed.interface.read("v3.status") is composed.controller.status_value
    composed.controller.status_value = None
    with pytest.raises(RobotInterfaceError, match="NO_LIVE_RUNTIME_STATUS"):
        composed.interface.read("v3.status")


def test_public_state_read_does_not_discover_skills_or_probe_devices(monkeypatch, composed):
    adapter = next(a for a in composed.interface.adapters if a.name == "public_robot")
    def forbidden():
        raise AssertionError("host-state read must not discover unrelated capabilities")
    monkeypatch.setattr(adapter, "capabilities", forbidden)
    monkeypatch.setattr(composed.controller, "live_runtime_status", forbidden)
    monkeypatch.setattr(VisionClient, "status", lambda *_: forbidden())
    assert composed.interface.read("behavior.state") == composed.behavior
    assert [(operation, args) for _, operation, args in composed.calls] == [
        ("read", {"resource": "behavior.state"})]


@pytest.mark.parametrize("live_status", [None, {"state": "RUNNING", "ready_for_active": False},
                                         {"state": "RUNNING", "fault_layer": "L12"}])
def test_targeted_read_descriptors_match_full_catalog(monkeypatch, composed, live_status):
    composed.controller.status_value = live_status
    for adapter in composed.interface.adapters:
        targeted = getattr(adapter, "read_capability", None)
        if targeted is None:
            continue
        catalog = adapter.capabilities()
        for resource in adapter.capability_names:
            descriptor = targeted(resource)
            if descriptor is not None:
                assert descriptor == catalog[resource]


def test_read_descriptor_fallback_and_ambiguity(tmp_path):
    class Adapter:
        name = "test"
        capability_names = frozenset({"test.read"})
        def capabilities(self):
            return {"test.read": {"kind": "read", "supported": True, "available": True}}
        def read(self, resource):
            return resource
    adapter = Adapter()
    robot = RobotInterface(tmp_path, controller=object(), adapters=(adapter,))
    assert robot.read("test.read") == "test.read"
    adapter.read_capability = lambda _: None
    assert robot.read("test.read") == "test.read"
    adapter.read_capability = lambda _: {"kind": "read", "supported": True, "available": False,
                                         "reason": "OWNER_UNAVAILABLE"}
    with pytest.raises(RobotInterfaceError, match="OWNER_UNAVAILABLE"):
        robot.read("test.read")
    def forbidden(_):
        raise AssertionError("ambiguous owners must be rejected before descriptor lookup")
    adapter.read_capability = forbidden
    robot = RobotInterface(tmp_path, controller=object(), adapters=(adapter, Adapter()))
    with pytest.raises(RobotInterfaceError, match="ambiguous"):
        robot.read("test.read")


def test_local_v3_action_survives_public_world_service_failure(monkeypatch, composed):
    def unavailable(*_args, **_kwargs):
        raise RuntimeError("PUBLIC_ROBOT_RUNTIME_UNAVAILABLE")
    monkeypatch.setattr(PublicRobotClient, "request", unavailable)
    monkeypatch.setattr(PublicRobotClient, "preempt", unavailable)
    with pytest.raises(RuntimeError, match="PUBLIC_ROBOT_RUNTIME_UNAVAILABLE"):
        composed.interface.read("world.snapshot")
    handle = composed.interface.execute("v3.command.forward", speed_mps=0.1)
    assert handle.command_id == "local-forward"
    assert [name for name, _ in composed.controller.calls] == ["stop", "forward"]


def test_targeted_action_descriptor_keeps_current_owner_admission(tmp_path):
    class Adapter:
        name = "test"
        capability_names = frozenset({"test.action"})
        available = True
        calls = 0
        def action_capability(self, name):
            return {"kind": "action", "supported": True, "available": self.available,
                    "reason": "OWNER_UNAVAILABLE"}
        def capabilities(self):
            raise AssertionError("fixed action must not discover unrelated capabilities")
        def execute(self, action, **parameters):
            self.calls += 1
            return self.calls
    adapter = Adapter()
    robot = RobotInterface(tmp_path, controller=object(), adapters=(adapter,))
    assert robot.execute("test.action") == 1
    adapter.available = False
    with pytest.raises(RobotInterfaceError, match="OWNER_UNAVAILABLE"):
        robot.execute("test.action")
    assert adapter.calls == 1


def test_default_interface_stop_does_not_read_capability_or_world_state(monkeypatch, composed):
    def unavailable():
        raise AssertionError("STOP cannot depend on observation or capability reads")
    monkeypatch.setattr(composed.controller, "status", unavailable)
    monkeypatch.setattr(composed.controller, "live_runtime_status", unavailable)
    result = composed.interface.stop()
    assert result == {"status": "STOPPED"}
    assert composed.controller.calls == [("stop", {})]
    assert composed.calls
    assert all(operation in {"revoke", "preempt"} for _, operation, _ in composed.calls)
    assert all(arguments.get("reason") == "STOP" for _, _, arguments in composed.calls)


def test_canonical_stop_precedes_blocked_public_revocation(monkeypatch, composed):
    import threading

    entered, release = threading.Event(), threading.Event()
    errors, results = [], []

    def revoke(*_args):
        entered.set()
        assert release.wait(2)

    monkeypatch.setattr(PublicRobotClient, "revoke", revoke)

    def stop():
        try:
            results.append(composed.interface.stop())
        except Exception as exc:
            errors.append(exc)

    worker = threading.Thread(target=stop)
    worker.start()
    try:
        assert entered.wait(2)
        assert composed.controller.calls == [("stop", {})]
        assert worker.is_alive()
    finally:
        release.set()
        worker.join(2)
    assert not worker.is_alive() and not errors
    assert results == [{"status": "STOPPED"}]
    assert composed.calls[-1][1:] == ("preempt", {"reason": "STOP"})


@pytest.mark.parametrize("action,method", [
    ("operator.runtime.stop", "runtime_stop"),
    ("operator.shutdown", "runtime_stop"),
    ("operator.panic", "panic"),
])
def test_stopping_lifecycle_admits_stop_before_public_preemption(monkeypatch, composed, action, method):
    entered, release = __import__("threading").Event(), __import__("threading").Event()
    import threading

    errors = []

    def preempt(*_args):
        entered.set()
        assert release.wait(2)

    monkeypatch.setattr(PublicRobotClient, "preempt", preempt)
    monkeypatch.setattr(composed.controller, method,
                        lambda: composed.controller.calls.append((method, {})), raising=False)

    def shutdown():
        try:
            composed.interface.execute(action)
        except Exception as exc:
            errors.append(exc)

    worker = threading.Thread(target=shutdown)
    worker.start()
    try:
        assert entered.wait(2)
        assert composed.controller.calls == [("stop", {})]
    finally:
        release.set()
        worker.join(2)
    assert not worker.is_alive() and not errors
    assert composed.controller.calls == [("stop", {}), (method, {})]


@pytest.mark.parametrize("action", ("operator.runtime.stop", "operator.shutdown", "operator.panic"))
@pytest.mark.parametrize("public_failed", (False, True))
def test_shutdown_does_not_require_healthy_idle_before_releasing_failed_runtime(monkeypatch, composed,
                                                                            action, public_failed):
    calls = []
    def stop(*, wait_idle=True):
        calls.append(("stop", wait_idle))
        if wait_idle:
            raise RuntimeError("critical acquisition unavailable")
    monkeypatch.setattr(composed.controller, "stop", stop)
    monkeypatch.setattr(composed.controller, "runtime_stop", lambda: calls.append(("shutdown", False)), raising=False)
    monkeypatch.setattr(composed.controller, "panic", lambda: calls.append(("shutdown", False)), raising=False)
    if public_failed:
        def unavailable(*_args):
            raise RuntimeError("public owner cannot read failed resident")
        monkeypatch.setattr(PublicRobotClient, "preempt", unavailable)
    assert composed.interface.execute(action) == {"status": "STOPPED"}
    assert calls == [("stop", False)] * (2 if public_failed else 1) + [("shutdown", False)]


def test_default_robot_context_keeps_public_memory_on_demand(composed):
    before = len(composed.calls)
    context = RobotContextBuilder(composed.interface).build()
    environment = context.host["environment"]
    assert "world" not in environment
    assert environment["local_world"] == composed.controller.status_value["world"]
    assert environment["behavior"] == composed.behavior
    assert "robot_state" not in context.host
    reads = [arguments["resource"] for _, operation, arguments in composed.calls[before:] if operation == "read"]
    assert "world.snapshot" not in reads
    assert "robot.state" not in reads


def test_live_behavior_capabilities_reflect_runtime_and_vision_failure(monkeypatch, composed):
    composed.controller.status_value["safety_decision"] = "FAULT"
    capabilities = composed.interface.capabilities()["capabilities"]
    assert capabilities["behavior.room_cruise"]["available"] is False
    assert capabilities["v3.command.explore"]["available"] is False
    assert capabilities["world.snapshot"]["available"] is True
    composed.controller.status_value["safety_decision"] = "STOP"
    monkeypatch.setattr(VisionClient, "status", lambda client: {"camera_state": "FAILED"})
    capabilities = composed.interface.capabilities()["capabilities"]
    assert capabilities["behavior.room_cruise"]["available"] is True
    assert capabilities["behavior.follow_person"]["available"] is False
    assert capabilities["v3.command.follow_person"]["available"] is False
    assert capabilities["behavior.search_person"]["available"] is False
    assert composed.controller.calls == []


def test_conversation_reuses_the_same_public_robot_adapters(monkeypatch, composed):
    import r2b4_voice.conversation_interface as conversation
    import v3.operator_controller as operator

    class Model:
        model = "fake"
        def complete_agent_step(self, *_args, **_kwargs):
            raise AssertionError("composition test must not call a provider")

    class Service:
        def __init__(self, **arguments):
            self.context = arguments["robot_context"]
            self.agent = arguments["agent"]
        def close(self):
            pass

    monkeypatch.setattr(operator, "OperatorController", Controller)
    monkeypatch.setattr(conversation, "build_llm_client", lambda **_kwargs: Model())
    monkeypatch.setattr(conversation, "PromptAssembler", lambda *_args, **_kwargs: object())
    monkeypatch.setattr(conversation, "ConversationJournal", lambda *_args: object())
    monkeypatch.setattr(conversation, "ConversationService", Service)
    with conversation.build_voice_interface(composed.controller.root) as bundle:
        core = bundle.conversation.context._interface
        assert bundle.interface.adapters[:-1] == core.adapters
        public_adapter = next(adapter for adapter in core.adapters if adapter.name == "public_robot")
        assert public_adapter is next(adapter for adapter in bundle.interface.adapters if adapter.name == "public_robot")
        assert bundle.interface.read("world.snapshot") == composed.world
        assert "config.patch" in {tool["name"] for tool in bundle.conversation.agent.tool_catalog}


def test_cli_reads_and_executes_the_public_robot_surface(monkeypatch, composed, capsys):
    from v3 import interface_cli
    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    assert interface_cli.main(["read", "world.snapshot", "--json"], project_root=composed.controller.root) == 0
    assert json.loads(capsys.readouterr().out) == composed.world
    assert interface_cli.main([
        "execute", "behavior.room_cruise", "--parameters", '{"max_duration_s":5}', "--json",
    ], project_root=composed.controller.root) == 0
    assert json.loads(capsys.readouterr().out)["command_id"] == "upper-command"
    assert any(operation == "execute" and arguments["parameters"] == {"max_duration_s": 5}
               for _, operation, arguments in composed.calls)
    assert composed.controller.calls == []


@pytest.mark.parametrize("command", ["roomcruise", "followperson"])
@pytest.mark.parametrize("seconds", ["0", "1"])
def test_motion_cli_reports_failed_behavior_start_without_false_active_or_wait(
    monkeypatch, composed, capsys, command, seconds,
):
    from v3 import interface_cli

    failure = "ACTION_START_FAILED:ValueError:behavior: missing=[], unknown=['followperson']"
    original = PublicRobotClient.request

    def request(client, operation, **arguments):
        if operation == "execute":
            return {"lifecycle": "FAILED", "command_id": None, "reason": failure}
        return original(client, operation, **arguments)

    monkeypatch.setattr(PublicRobotClient, "request", request)
    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    monkeypatch.setattr(interface_cli.time, "sleep", lambda _: pytest.fail("failed admission must not wait"))
    assert interface_cli.main([command, seconds], project_root=composed.controller.root) == 1
    output = capsys.readouterr()
    assert failure in output.err
    assert "command ACTIVE" not in output.out
    # The failed host owns its canonical STOP; this CLI must keep the user's
    # pre-existing resident runtime and finalized-capture ownership intact.
    assert composed.controller.calls == []


def test_continuous_cli_preserves_starting_behavior_acknowledgement(monkeypatch, composed, capsys):
    from v3 import interface_cli

    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    assert interface_cli.main(["roomcruise"], project_root=composed.controller.root) == 0
    output = capsys.readouterr()
    assert "Room Cruise skill upper-skill" in output.out
    assert "300 s execution limit" in output.out
    assert "command ACTIVE" not in output.out


def test_legacy_operator_stop_revokes_upper_intent_without_observation(monkeypatch, composed):
    from v3 import operator_cli

    monkeypatch.setattr(operator_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    def unavailable():
        raise AssertionError("STOP must not read readiness or world state")
    monkeypatch.setattr(composed.controller, "status", unavailable)
    monkeypatch.setattr(composed.controller, "live_runtime_status", unavailable)

    assert operator_cli.main(["stop"]) == 0
    assert composed.controller.calls == [("stop", {})]
    assert [(operation, arguments["reason"]) for _, operation, arguments in composed.calls] == [
        ("revoke", "STOP"), ("preempt", "STOP"),
    ]


def test_legacy_operator_motion_preempts_brain_before_canonical_action(monkeypatch, composed):
    from v3 import operator_cli

    monkeypatch.setattr(operator_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    assert operator_cli.main(["forward", "start", "0.15", "c", "nincs", "nocapture"]) == 0
    assert [(operation, arguments) for _, operation, arguments in composed.calls] == [
        ("preempt", {"reason": "PREEMPTED_BY:v3.command.forward"}),
    ]
    assert composed.controller.calls[0][0] == "forward"
    assert composed.controller.calls[0][1]["speed"] == 0.15
    assert composed.controller.calls[0][1]["capture"] is False
    assert composed.controller.calls[0][1]["capture_mode"] == "nincs"


@pytest.mark.parametrize("command, action", [
    ("roomcruise", "behavior.room_cruise"),
    ("explore", "behavior.room_cruise"),
    ("followperson", "behavior.follow_person"),
])
def test_legacy_operator_behaviors_use_the_shared_owner(monkeypatch, composed, command, action):
    from v3 import operator_cli

    monkeypatch.setattr(operator_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    assert operator_cli.main([command, "c", "nincs"]) == 0
    assert composed.controller.calls == []
    assert len(composed.calls) == 1
    _, operation, arguments = composed.calls[0]
    assert operation == "execute" and arguments["action"] == action


@pytest.mark.parametrize("arguments, action, method", [
    (["shutdown"], "operator.shutdown", "runtime_stop"),
    (["runtime", "stop"], "operator.runtime.stop", "runtime_stop"),
    (["panic", "--quiet"], "operator.panic", "panic"),
    (["proba", "c", "nincs"], "operator.proba", "run_proba"),
])
def test_legacy_operator_lifecycle_and_test_preempt_upper_owner(monkeypatch, composed, arguments, action, method):
    from v3 import operator_cli

    monkeypatch.setattr(operator_cli, "RobotInterface", lambda **_kwargs: composed.interface)
    monkeypatch.setattr(composed.controller, method,
                        lambda **parameters: composed.controller.calls.append((method, parameters)), raising=False)
    assert operator_cli.main(arguments) == 0
    assert [(operation, values) for _, operation, values in composed.calls] == [
        ("preempt", {"reason": "PREEMPTED_BY:" + action}),
    ]
    expected = [(method, {})]
    if action in {"operator.shutdown", "operator.runtime.stop", "operator.panic"}:
        expected.insert(0, ("stop", {}))
    assert [name for name, _ in composed.controller.calls] == [name for name, _ in expected]


def test_private_runtime_session_keeps_its_backend_entry(monkeypatch, tmp_path):
    from v3 import operator_cli

    calls = []
    class WorkerController:
        def run_runtime_session(self, *arguments):
            calls.append(arguments)
            return 0
    monkeypatch.setattr(operator_cli, "OperatorController", lambda **_kwargs: WorkerController())
    def no_public_request(**_kwargs):
        raise AssertionError("The runtime worker must not preempt the task that launched it")
    monkeypatch.setattr(operator_cli, "RobotInterface", no_public_request)
    path = tmp_path / "capture.mcap"
    assert operator_cli.main([
        "__runtime-session", "--capture-path", str(path), "--capture-mode", "nincs", "--capture-hz", "10",
    ]) == 0
    assert calls == [(path, "nincs", 10)]
