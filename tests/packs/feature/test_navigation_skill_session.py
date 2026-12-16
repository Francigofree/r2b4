"""Virtual SDK producer revocation preserves one absolute command deadline."""
from pathlib import Path
from types import SimpleNamespace
import threading

from tools.navigation_simulator.skill_session import SkillSession
from v3.config import ConfigResolver

ROOT = Path(__file__).resolve().parents[3]


def test_virtual_skill_watchdog_stops_instead_of_refreshing_its_original_deadline(tmp_path, monkeypatch):
    import tools.navigation_simulator.skill_session as module
    calls = []
    now = [1_000_000_000]
    monkeypatch.setattr(module.time, "monotonic_ns", lambda: now[0])
    plant = SimpleNamespace(status={}, client=SimpleNamespace(
        publish_explore=lambda identity, **kw: calls.append(("active", identity)),
        publish_stop=lambda identity, **kw: calls.append(("stop", identity))))
    session = SkillSession(ROOT, tmp_path, plant, ConfigResolver.for_project(ROOT).resolve().roomcruise)
    try:
        handle = session.execute("v3.command.explore", session_watchdog_s=1)
        session.publish()
        now[0] += 500_000_000
        session.publish()
        now[0] += 500_000_000
        session.publish()
        session.publish()
        assert calls == [("active", handle["command_id"]), ("active", handle["command_id"]),
                         ("stop", "simulation.skill.watchdog")]
    finally:
        session.close()


def test_stop_serializes_after_inflight_publication_and_revokes_every_later_tick(tmp_path):
    calls = []
    entered, release = threading.Event(), threading.Event()
    def active(identity, **kw):
        entered.set()
        assert release.wait(2)
        calls.append("active")
    plant = SimpleNamespace(status={}, client=SimpleNamespace(
        publish_explore=active, publish_stop=lambda *a, **kw: calls.append("stop")))
    session = SkillSession(ROOT, tmp_path, plant, ConfigResolver.for_project(ROOT).resolve().roomcruise)
    try:
        session.execute("v3.command.explore", session_watchdog_s=1)
        publisher = threading.Thread(target=session.publish)
        publisher.start()
        assert entered.wait(1)
        stopper = threading.Thread(target=lambda: session.execute("v3.command.stop"))
        stopper.start()
        release.set()
        publisher.join(2)
        stopper.join(2)
        assert not publisher.is_alive() and not stopper.is_alive()
        session.publish()
        assert calls == ["active", "stop"]
    finally:
        release.set()
        session.close()
