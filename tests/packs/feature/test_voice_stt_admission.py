from __future__ import annotations

from datetime import datetime, timezone
from email.message import Message
from email.utils import format_datetime
import io
import threading
import urllib.error

import pytest

from r2b4_voice.groq_stt import GroqWakeTranscriber, WakeTranscriptionError
from r2b4_voice.stt_admission import SttRequestGate, retry_after_seconds
from r2b4_voice.wake_core import WakeUtterance


class Clock:
    mono = 100.0
    wall = 1_800_000_000.0


@pytest.fixture
def utterance():
    return WakeUtterance(1, 5, 1, 100_000_001, 48000, 4800, bytes(9600))


@pytest.mark.parametrize("header", ["30", "http-date"])
def test_429_blocks_all_clients_and_survives_restart_until_provider_deadline(tmp_path, utterance, header):
    clock = Clock()
    calls, events = [], []
    state = tmp_path / "cooldown.json"
    def gate():
        return SttRequestGate(state, monotonic=lambda: clock.mono, wall_time=lambda: clock.wall)
    headers = Message()
    headers["Retry-After"] = (format_datetime(datetime.fromtimestamp(clock.wall + 30, timezone.utc), usegmt=True)
                              if header == "http-date" else header)
    def request(*args, **kwargs):
        calls.append("HTTP")
        if len(calls) == 1:
            raise urllib.error.HTTPError("https://example.test", 429, "quota", headers, io.BytesIO())
        return io.BytesIO(b'{"text":"rendben"}')
    def client(shared_gate):
        return GroqWakeTranscriber(api_key="test", urlopen=request, gate=shared_gate,
                                   observer=lambda event, details: events.append((event, details)))
    shared = gate()
    one, two = client(shared), client(shared)
    with pytest.raises(WakeTranscriptionError, match="HTTP 429"):
        one.transcribe(utterance)
    # A new service instance must restore the exact same cooldown.
    restarted = client(gate())
    for candidate in (two, restarted):
        with pytest.raises(WakeTranscriptionError, match="RATE_LIMIT_COOLDOWN"):
            candidate.transcribe(utterance)
    assert calls == ["HTTP"]
    clock.mono += 30
    # A wall-clock correction within the same boot cannot bypass or prolong it.
    clock.wall -= 600
    assert restarted.transcribe(utterance) == "rendben"
    assert calls == ["HTTP", "HTTP"]
    assert [event for event, _ in events] == ["STT_REQUEST_STARTED", "STT_REQUEST_FAILED",
        "STT_REQUEST_SKIPPED", "STT_REQUEST_SKIPPED", "STT_REQUEST_STARTED", "STT_REQUEST_SUCCEEDED"]
    assert len({details["request_id"] for event, details in events if event == "STT_REQUEST_STARTED"}) == 2
    assert "test" not in state.read_text()


@pytest.mark.parametrize("header", [None, "invalid", "nan", "inf", "-1"])
def test_missing_or_invalid_retry_after_has_finite_fallback(header):
    assert retry_after_seconds(header) == 60.0


def test_concurrent_request_does_not_wait_for_network_or_bypass_429(utterance):
    gate = SttRequestGate()
    entered, release = threading.Event(), threading.Event()
    calls = []
    headers = Message()
    headers["Retry-After"] = "60"
    def request(*args, **kwargs):
        calls.append("HTTP")
        entered.set()
        assert release.wait(2)
        raise urllib.error.HTTPError("https://example.test", 429, "quota", headers, io.BytesIO())
    client = GroqWakeTranscriber(api_key="test", urlopen=request, gate=gate, observer=lambda *args: None)
    errors = []
    def work():
        try:
            client.transcribe(utterance)
        except WakeTranscriptionError as exc:
            errors.append(str(exc))
    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    try:
        assert entered.wait(1)
        with pytest.raises(WakeTranscriptionError, match="REQUEST_IN_FLIGHT"):
            client.transcribe(utterance)
    finally:
        release.set()
        thread.join(2)
    assert errors and "HTTP 429" in errors[0]
    with pytest.raises(WakeTranscriptionError, match="RATE_LIMIT_COOLDOWN"):
        client.transcribe(utterance)
    assert calls == ["HTTP"]


def test_request_success_does_not_depend_on_journal_or_leak_transcript(utterance):
    def broken_observer(*args):
        raise OSError("disk blocked")
    client = GroqWakeTranscriber(api_key="private-key", gate=SttRequestGate(),
        observer=broken_observer, urlopen=lambda *a, **kw: io.BytesIO(b'{"text":"ok"}'))
    assert client.transcribe(utterance) == "ok"


def test_stt_observer_drops_events_instead_of_waiting_for_blocked_disk():
    from types import SimpleNamespace
    from r2b4_voice.stt_observation import SttEventObserver
    entered, release = threading.Event(), threading.Event()
    def append(*args, **kwargs):
        entered.set()
        release.wait(2)
    observer = SttEventObserver(SimpleNamespace(append=append))
    observer("STT_REQUEST_STARTED", {})
    try:
        assert entered.wait(1)
        for _ in range(100):
            observer("STT_REQUEST_STARTED", {})
        assert observer.events_dropped > 0
    finally:
        release.set()
