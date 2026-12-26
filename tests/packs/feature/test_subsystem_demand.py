"""Independent ROS service lifetimes through the real serialized tool APIs."""
from types import SimpleNamespace
import os
import json

import pytest

from tools import nav2_planner, slam_toolbox, ros_service_demand
from r2b4_orchestration.subsystems import SubsystemInterfaceAdapter


@pytest.fixture(params=[slam_toolbox, nav2_planner], ids=["mapping", "navigation"])
def service(request, tmp_path, monkeypatch):
    module = request.param
    paths = {"work": tmp_path}
    state = {"pid": 201, "process_start": "first", "running": False, "state": "STOPPED"}
    stops = []

    def start(root, **kwargs):
        state.update(running=True, state="RUNNING", ready=True)
        return dict(state)

    def stop(root, **kwargs):
        stops.append((state["pid"], state["process_start"]))
        state.update(running=False, state="STOPPED", ready=False)
        return dict(state)

    monkeypatch.setattr(module, "_paths", lambda root, service="navigation", **kwargs: paths)
    monkeypatch.setattr(module, "status", lambda root, **kwargs: dict(state))
    monkeypatch.setattr(module, "_start_locked", start)
    monkeypatch.setattr(module, "_stop_locked", stop)
    return SimpleNamespace(module=module, root=tmp_path, state=state, stops=stops)


def test_last_consumer_releases_its_service_and_old_release_cannot_remove_new_demand(service):
    owner, root = service.module, service.root
    first, second = owner.acquire(root), owner.acquire(root)
    assert first["token"] != second["token"]
    owner.release(root, first)
    owner.release(root, first)
    assert service.state["running"] and not service.stops
    owner.release(root, second)
    assert not service.state["running"] and service.stops == [(201, "first")]


@pytest.mark.parametrize("manual_when", ["before", "during"])
def test_manual_demand_survives_resident_release(service, manual_when):
    owner, root = service.module, service.root
    if manual_when == "before":
        owner.start(root)
    lease = owner.acquire(root)
    if manual_when == "during":
        owner.start(root)
    owner.release(root, lease)
    assert service.state["running"] and not service.stops
    owner.stop(root)
    assert not service.state["running"]


def test_manual_stop_cannot_remove_a_live_navigation_consumer(service):
    owner, root = service.module, service.root
    lease = owner.acquire(root)
    adapter = SubsystemInterfaceAdapter(root, {"navigation": owner})
    result = adapter.execute("subsystem.navigation.stop")
    assert result["in_use"] and result["running"]
    assert not service.stops
    owner.release(root, lease)
    assert len(service.stops) == 1


def test_release_does_not_stop_replacement_or_unrecognized_preexisting_owner(service):
    owner, root = service.module, service.root
    first = owner.acquire(root)
    service.state.update(pid=202, process_start="replacement")
    owner.release(root, first)
    borrowed = owner.acquire(root)
    owner.release(root, borrowed)
    assert service.state["running"] and not service.stops


def test_pid_reuse_does_not_retain_dead_consumer_demand(service):
    owner, root = service.module, service.root
    owner.acquire(root)
    path = root / "demand.json"
    demand = json.loads(path.read_text())
    # Same PID is insufficient when the operating system reused it.
    for consumer in demand["consumers"].values():
        assert consumer["pid"] == os.getpid()
        consumer["process_start"] = "old-process-incarnation"
    path.write_text(json.dumps(demand))
    owner.stop(root)
    assert not service.state["running"] and len(service.stops) == 1


def test_last_consumer_can_retry_a_failed_shutdown(service, monkeypatch):
    owner, root = service.module, service.root
    lease = owner.acquire(root)
    stop = owner._stop_locked
    def failed(root, **kwargs):
        raise OSError("transient shutdown failure")
    monkeypatch.setattr(owner, "_stop_locked", failed)
    with pytest.raises(OSError, match="transient"):
        owner.release(root, lease)
    monkeypatch.setattr(owner, "_stop_locked", stop)
    owner.release(root, lease)
    assert not service.state["running"]


def test_navigation_demand_is_retained_once_for_a_resident_and_released_by_incarnation(tmp_path, monkeypatch):
    # The mock ROS owner still uses real demand storage and the service lock.
    state = {"running": True, "state": "RUNNING", "pid": 404, "process_start": "native"}
    stops = []
    monkeypatch.setattr(nav2_planner, "_paths", lambda root, service="navigation", **kwargs: {"work": tmp_path})
    monkeypatch.setattr(nav2_planner, "status", lambda root, **kwargs: dict(state))
    monkeypatch.setattr(nav2_planner, "_start_locked", lambda root, **kwargs: dict(state))
    monkeypatch.setattr(nav2_planner, "_stop_locked", lambda root, **kwargs: stops.append(True) or dict(state))
    # Unknown pre-existing services are borrowed and stay alive.
    first = nav2_planner.acquire(tmp_path, consumer_pid=os.getpid())
    second = nav2_planner.acquire(tmp_path, consumer_pid=os.getpid())
    assert first["token"] == second["token"]
    nav2_planner.release_consumer(tmp_path, os.getpid(), "previous-process")
    assert len(json.loads((tmp_path / "demand.json").read_text())["consumers"]) == 1
    nav2_planner.release_consumer(tmp_path, os.getpid(), ros_service_demand._process_start(os.getpid()))
    assert not json.loads((tmp_path / "demand.json").read_text())["consumers"]
    assert not stops


def test_navigation_and_following_have_independent_demands(tmp_path, monkeypatch):
    states = {name: {"running": False, "state": "STOPPED", "pid": index,
                     "process_start": name, "ready": False}
              for index, name in enumerate(("navigation", "following"), 100)}
    stopped = []
    def paths(root, service="navigation"):
        work = tmp_path / service
        work.mkdir(exist_ok=True)
        return {"work": work}
    def start(root, service="navigation", **kwargs):
        states[service].update(running=True, state="RUNNING", ready=True)
        return dict(states[service])
    def stop(root, service="navigation"):
        stopped.append(service)
        states[service].update(running=False, state="STOPPED", ready=False)
        return dict(states[service])
    monkeypatch.setattr(nav2_planner, "_paths", paths)
    monkeypatch.setattr(nav2_planner, "status", lambda root, service="navigation", **kwargs: dict(states[service]))
    monkeypatch.setattr(nav2_planner, "_start_locked", start)
    monkeypatch.setattr(nav2_planner, "_stop_locked", stop)
    navigation = nav2_planner.acquire(tmp_path)
    following = nav2_planner.acquire(tmp_path, service="following")
    nav2_planner.release(tmp_path, navigation)
    assert stopped == ["navigation"] and states["following"]["running"]
    nav2_planner.release(tmp_path, following, service="following")
    assert stopped == ["navigation", "following"]
