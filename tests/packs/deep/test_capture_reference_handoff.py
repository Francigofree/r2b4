"""Capture backpressure, projection and failure checks never block control publication."""
from types import SimpleNamespace
import threading
import time

import pytest

from v3.mcap_capture import McapCaptureConfig
from v3.mcap_reader import McapReader, McapReadError, TICK_TOPIC
from v3.process_sidecars import ProcessMcapCaptureSession
from test_flight_recorder import closed_stop_record


def session_at(tmp_path, *, capacity=16):
    return ProcessMcapCaptureSession("reference", tmp_path/"reference.mcap", configuration={},
        project_root=tmp_path, capacity=capacity,
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=5))


def wait_for(predicate, timeout=1.):
    deadline = time.monotonic()+timeout
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.002)
    assert predicate()


def test_observation_never_starts_an_unprepared_capture_process(tmp_path, monkeypatch):
    session = session_at(tmp_path)
    record = closed_stop_record()
    monkeypatch.setattr(ProcessMcapCaptureSession, "start",
        lambda self: pytest.fail("control publication attempted capture startup"))
    session.observe(record)
    session.observe_decision(record)
    session.trigger("OFFLINE_TEST")
    assert session.failed and session.transport_drop_count == 3
    assert session._process.pid is None


@pytest.mark.parametrize("blocked", ["projection", "transport", "failure"])
def test_publication_and_failure_read_do_not_wait_for_passive_work(tmp_path, monkeypatch, blocked):
    from v3 import process_sidecars
    entered, release = threading.Event(), threading.Event()
    session = session_at(tmp_path)
    held = None
    if blocked == "projection":
        original = process_sidecars.project_behavior_record
        def project(record):
            entered.set()
            assert release.wait(2.)
            return original(record)
        monkeypatch.setattr(process_sidecars, "project_behavior_record", project)
    elif blocked == "transport":
        # multiprocessing.Queue.put_nowait still waits for this Condition's
        # lock. The relay may wait; the control publication must remain free.
        original = ProcessMcapCaptureSession._send
        def send(self, kind, value):
            entered.set()
            return original(self, kind, value)
        monkeypatch.setattr(ProcessMcapCaptureSession, "_send", send)
    else:
        original = ProcessMcapCaptureSession._refresh_failure
        def refresh(self):
            entered.set()
            return original(self)
        monkeypatch.setattr(ProcessMcapCaptureSession, "_refresh_failure", refresh)
    session.start()
    if blocked == "transport":
        held = session._data_queue._notempty
    elif blocked == "failure":
        held = session._failed_event._cond
    if held is not None:
        held.acquire()
        entered.clear()
    record = closed_stop_record()
    try:
        session.observe(record)
        assert entered.wait(1.)
        completed = threading.Event()
        elapsed = []
        def publish():
            started = time.monotonic()
            session.observe_decision(record)
            session.trigger("OFFLINE_TEST", record.inputs.context.monotonic_ns)
            for _ in range(1000):
                assert not session.failed
            elapsed.append(time.monotonic()-started)
            completed.set()
        producer = threading.Thread(target=publish, daemon=True)
        producer.start()
        assert completed.wait(.1), "control publication waited for passive observer work"
        producer.join(1.)
        assert elapsed[0] < .1
    finally:
        if held is not None:
            held.release()
        release.set()
        output = session.finalize(SimpleNamespace(status=0, timing=None))
    assert not session.failed
    assert len(list(McapReader(output).iter_json_messages(topics=(TICK_TOPIC,)))) == 1
    assert session._enqueued_count == 2  # one sample and one decision; trigger is control metadata


def test_local_reference_capacity_drops_capture_without_waiting_or_hiding_loss(tmp_path, monkeypatch):
    from v3 import process_sidecars
    entered, release = threading.Event(), threading.Event()
    original = process_sidecars.project_behavior_record
    def project(record):
        entered.set()
        assert release.wait(2.)
        return original(record)
    monkeypatch.setattr(process_sidecars, "project_behavior_record", project)
    session = session_at(tmp_path, capacity=2)
    session.start()
    record = closed_stop_record()
    try:
        session.observe(record)
        assert entered.wait(1.)
        started = time.monotonic()
        for _ in range(20):
            session.observe_decision(record)
        assert time.monotonic()-started < .1
        assert session._local_queue.qsize() == 2
        assert session.transport_drop_count == 18 and session.failed
    finally:
        release.set()
        output = session.finalize(SimpleNamespace(status=0, timing=None))
    with pytest.raises(McapReadError, match="CAPTURE_INCOMPLETE"):
        McapReader(output).capture_integrity()
    losses = [row["payload"]["drop_count"]
        for _, row in McapReader(output).iter_json_messages(topics=("/r2b4/event",))
        if row.get("source_topic") == "v3.capture_transport"]
    assert losses == [18]
    assert session._enqueued_count == 2  # repeated decisions collapse on the passive recorder


def test_projection_failure_is_cached_and_does_not_escape_to_control(tmp_path, monkeypatch):
    from v3 import process_sidecars
    def failed_projection(record):
        raise ValueError("OFFLINE_CAPTURE_PROJECTION_FAILURE")
    monkeypatch.setattr(process_sidecars, "project_behavior_record", failed_projection)
    session = session_at(tmp_path)
    session.start()
    record = closed_stop_record()
    try:
        session.observe(record)
        wait_for(lambda: session.failed)
        started = time.monotonic()
        for _ in range(20):
            session.observe(record)
            assert session.failed
        assert time.monotonic()-started < .1
        assert session.transport_drop_count == 21
    finally:
        with pytest.raises(RuntimeError, match="unavailable.*OFFLINE_CAPTURE_PROJECTION_FAILURE"):
            session.finalize(SimpleNamespace(status=0, timing=None))


def test_stuck_finish_condition_has_bounded_shutdown_after_control_stopped(tmp_path, monkeypatch):
    from v3 import process_sidecars
    session = session_at(tmp_path)
    session.start()
    session.observe(closed_stop_record())
    wait_for(lambda: session._enqueued_count == 1)
    monkeypatch.setattr(process_sidecars, "_SIDECAR_IO_TIMEOUT_S", .02)
    monkeypatch.setattr(process_sidecars, "_SIDECAR_TERMINATE_TIMEOUT_S", .05)
    held = session._control_queue._notempty
    held.acquire()
    try:
        started = time.monotonic()
        with pytest.raises(RuntimeError, match="capture relay did not stop"):
            session.finalize(SimpleNamespace(status=0, timing=None))
        assert time.monotonic()-started < .5
        assert not session._process.is_alive()
        assert not session._finish_sent and not session._accepting
        assert session._enqueued_count == 1
    finally:
        held.release()
        session._relay_thread.join(1.)
        assert not session._relay_thread.is_alive()
