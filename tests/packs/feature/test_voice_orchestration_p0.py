from __future__ import annotations

from dataclasses import dataclass
import json
import struct
from types import SimpleNamespace

import pytest

from r2b4_voice.voice_service import (
    VoiceConversationService,
    VoiceServiceConfig,
    VoiceServiceState,
)
from v3.adapters.microphone import MicrophoneHealth, MicrophoneState
from v3.adapters.microphone import AudioFrame


class FakePort:
    def read_after(self, sequence: int, timeout_s: float = 1.0):
        return None


class FakeMicrophone:
    def __init__(self) -> None:
        self.port = FakePort()
        self.sequence = 7
        self.started = True

    def start(self) -> bool:
        self.started = True
        return True

    def stop(self, timeout_s: float = 2.0) -> None:
        self.started = False

    def health(self) -> MicrophoneHealth:
        return MicrophoneHealth(
            state=MicrophoneState.CAPTURING if self.started else MicrophoneState.STOPPED,
            device_present=True,
            sequence=self.sequence,
            last_frame_monotonic_ns=1,
            last_frame_age_ms=0.0,
            ring_overwrite_count=0,
            last_error=None,
        )


class FakeTranscriber:
    def __init__(self, text: str = "robot") -> None:
        self.text = text

    def transcribe(self, utterance) -> str:
        return self.text


class FakeRuntimeStatus:
    """Deliberately has no activate() method: wake must not require one."""

    def __init__(self, running: bool) -> None:
        self.running = running

    def robot_running(self) -> bool:
        return self.running


class FakeInterface:
    def __init__(self) -> None:
        self.executed: list[tuple[str, dict[str, object]]] = []

    def execute(self, action: str, **parameters: object):
        self.executed.append((action, dict(parameters)))
        if action == "conversation.submit_text":
            return {"turn_id": "turn-1"}
        return {"status": "OK"}

    def read(self, resource: str):
        if resource == "v3.status":
            return {"state": "RUNNING"}
        raise KeyError(resource)


class FakeConversation:
    session_id = "test-session"

    def wait_for_turn(self, turn_id: str, timeout_s: float = 20.0):
        return {
            "action_status": "NONE",
            "proposed_action": None,
            "spoken_text": "rendben",
            "error": None,
        }


class FakeTts:
    model = "fake-local"
    voice = "test"

    def __init__(self) -> None:
        self.texts: list[str] = []

    def synthesize(self, text: str):
        self.texts.append(text)
        return text.encode("utf-8")


class FakePlayback:
    def __init__(self) -> None:
        self.items: list[object] = []

    def available_player(self) -> str | None:
        return "fake"

    def play(self, speech, *, cancel_event=None) -> str:
        self.items.append(speech)
        return "fake"


@dataclass
class Clock:
    now_ns: int = 1_000_000_000

    def monotonic_ns(self) -> int:
        return self.now_ns


def build_service(*, running: bool, clock: Clock, stop_interrupt_enabled=False, llm_enabled=True):
    interface = FakeInterface()
    tts = FakeTts()
    playback = FakePlayback()
    service = VoiceConversationService(
        FakeMicrophone(),
        FakeTranscriber(),
        FakeRuntimeStatus(running),
        interface,
        FakeConversation() if llm_enabled else None,
        tts,
        playback,
        config=VoiceServiceConfig(
            llm_enabled=llm_enabled,
            stop_interrupt_enabled=stop_interrupt_enabled,
            session_silence_s=10.0,
            speaker_settle_s=0.01,
        ),
        monotonic_ns=clock.monotonic_ns,
        wake_recognizer=FakeTranscriber(),
    )
    service._route_evidence = SimpleNamespace(emit=lambda *args, **kwargs: None)
    return service, interface, tts, playback


@pytest.mark.parametrize("session_open,voiced", [(False, False), (True, False), (True, True)])
def test_listening_status_has_bounded_io_and_fresh_heartbeat(
    monkeypatch, tmp_path, session_open, voiced
):
    clock = Clock()
    service, interface, _, _ = build_service(running=False, clock=clock)
    if session_open:
        service._open_session()
        service._resume_session_timeout()
    service._status_file = tmp_path / "wake_status.json"
    publications = []
    runtime_reads = []
    monkeypatch.setattr("r2b4_voice.voice_service.os.fsync", lambda fd: publications.append(clock.now_ns))
    monkeypatch.setattr(service._coordinator, "robot_running", lambda: runtime_reads.append(clock.now_ns) or False)
    pcm = struct.pack("<h", 1000 if voiced else 0) * 960

    def read_frame(*args, **kwargs):
        return AudioFrame(service._microphone.sequence, clock.now_ns, 48000, 1, "S16_LE", 960, pcm)

    monkeypatch.setattr(service._microphone.port, "read_after", read_frame)
    cycle = service._conversation_cycle if session_open else service._wake_cycle
    for i in range(150):
        service._microphone.sequence = 8 + i
        cycle()
        clock.now_ns += 20_000_000

    # Three seconds of native PCM must not cause 150 (or 300 for voiced
    # conversation) durable status writes and operator-status reads.
    assert 2 <= len(publications) <= 4
    assert len(runtime_reads) == len(publications)
    snapshot = json.loads(service._status_file.read_text())
    assert 0 < clock.now_ns - snapshot["monotonic_ns"] <= 1_000_000_000
    assert snapshot["frame_sequence"] > 8
    assert interface.executed == []

    # Error and shutdown transitions publish in the same clock instant,
    # regardless of the heartbeat deadline.
    before = len(publications)
    service._last_error = "microphone disconnected"
    service._set_state(VoiceServiceState.FAILED)
    snapshot = json.loads(service._status_file.read_text())
    assert len(publications) == before + 1
    assert snapshot["state"] == "FAILED"
    assert snapshot["last_error"] == "microphone disconnected"
    service._set_state(VoiceServiceState.STOPPED)
    assert len(publications) == before + 2
    assert json.loads(service._status_file.read_text())["state"] == "STOPPED"


def test_failed_periodic_status_io_does_not_retry_per_pcm_frame(monkeypatch, tmp_path):
    clock = Clock()
    service, _, _, _ = build_service(running=False, clock=clock)
    service._status_file = tmp_path / "wake_status.json"
    attempts = []

    def fail_status_file(**kwargs):
        attempts.append(clock.now_ns)
        raise OSError("status filesystem unavailable")

    monkeypatch.setattr("r2b4_voice.voice_service.tempfile.mkstemp", fail_status_file)
    monkeypatch.setattr(service, "_read_utterance", lambda: None)
    for _ in range(50):
        service._wake_cycle()
        clock.now_ns += 20_000_000
    assert len(attempts) == 1
    service._wake_cycle()
    assert len(attempts) == 2
    service._set_state(VoiceServiceState.STOPPED)
    assert len(attempts) == 3


@pytest.mark.parametrize("interrupt", [False, True])
def test_voice_stop_precedes_failing_evidence_and_status_io(monkeypatch, tmp_path, interrupt):
    from r2b4_orchestration.execution_mode import RouteEvidenceJournal

    service, interface, _, _ = build_service(running=False, clock=Clock(), stop_interrupt_enabled=interrupt)
    service._transcriber.text = "stop"
    service._open_session()
    order = []
    original_execute = interface.execute
    def execute(action, **parameters):
        order.append(action)
        return original_execute(action, **parameters)
    monkeypatch.setattr(interface, "execute", execute)
    def append(event, **fields):
        order.append(event)
        raise OSError("HRI journal unavailable")
    service._hri_journal = SimpleNamespace(append=append)
    (tmp_path / "runtime").write_text("not a directory")
    service._route_evidence = RouteEvidenceJournal(tmp_path)
    def publish_status():
        if service._last_transcript == "stop":
            order.append("STATUS_IO")
    monkeypatch.setattr(service, "_publish_status", publish_status)
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)
    def cancel():
        raise RuntimeError("conversation cleanup unavailable")
    monkeypatch.setattr(service._conversation, "cancel_pending_turns", cancel, raising=False)

    if interrupt:
        assert service._handle_interrupt_transcript("stop", phase="THINKING") is True
        assert service._last_action_status == "EXECUTED:VOICE_STOP_INTERRUPT"
    else:
        service._conversation_cycle()
        assert service._last_action_status == "EXECUTED:VOICE_STOP_FAST_PATH"
        assert service._route_evidence.evidence_dropped == 2
    assert order[0] == "v3.command.stop"
    assert interface.executed == [("v3.command.stop", {})]
    assert "STOP_REQUESTED" in order
    assert service._last_error is None


def test_continuous_speech_refreshes_silence_from_pcm_time(monkeypatch):
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock)
    service._open_session()
    service._resume_session_timeout()
    start = clock.now_ns
    frames = [AudioFrame(i, start + offset, 48000, 1, "S16_LE", 960,
                        struct.pack("<h", 1000) * 960)
              for i, offset in ((8, 9_900_000_000), (9, 9_920_000_000), (10, 10_000_000_000))]
    monkeypatch.setattr(service._microphone.port, "read_after", lambda *args, **kwargs: frames.pop(0) if frames else None)
    for offset in (9_900_000_000, 9_920_000_000, 10_000_000_000):
        clock.now_ns = start + offset
        service._conversation_cycle()
        assert service.snapshot().session_open
    # A silent read arriving later must not renew the last physical speech time.
    clock.now_ns = start + 20_000_000_001
    service._conversation_cycle()
    assert not service.snapshot().session_open
    assert interface.executed == []


@pytest.mark.parametrize("runtime_running", [False, True])
def test_wake_opens_voice_session_without_runtime_activation(
    monkeypatch: pytest.MonkeyPatch, runtime_running: bool
) -> None:
    clock = Clock()
    service, interface, tts, playback = build_service(running=runtime_running, clock=clock)
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)

    service._wake_cycle()

    snap = service.snapshot()
    assert snap.session_open is True
    assert snap.state is VoiceServiceState.CONVERSATION_LISTENING
    assert tts.texts == ["figyelek"]
    assert len(playback.items) == 1
    assert interface.executed == []
    assert snap.runtime_running is runtime_running


def test_session_timeout_returns_to_wake_without_stopping_runtime(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = Clock()
    service, interface, _tts, _playback = build_service(running=True, clock=clock)
    monkeypatch.setattr(service, "_discard_audio_history", lambda: None)

    service._open_session()
    service._resume_session_timeout()
    clock.now_ns += 10_000_000_001

    service._conversation_cycle()

    snap = service.snapshot()
    assert snap.session_open is False
    assert snap.state is VoiceServiceState.WAKE_LISTENING
    assert interface.executed == []
    assert snap.runtime_running is True


@pytest.mark.parametrize("texts", [("A", "A személye a személye."), ("", "")])
def test_rejected_transcripts_do_not_renew_session_or_reach_llm(monkeypatch, texts):
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock)
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    service._open_session()
    service._resume_session_timeout()
    deadline = service._session_deadline_ns
    clock.now_ns += 2_000_000_000
    for text in texts:
        service._transcriber.text = text
        service._conversation_cycle()
        if service._session_open:
            assert service._session_deadline_ns == deadline
    assert not service.snapshot().session_open
    assert interface.executed == []


def test_local_wake_never_calls_cloud_transcriber(monkeypatch):
    service, interface, _, playback = build_service(running=False, clock=Clock())
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)
    def forbidden(*args):
        pytest.fail("wake reached cloud STT")
    service._transcriber.transcribe = forbidden
    service._wake_cycle()
    assert service.snapshot().session_open and len(playback.items) == 1
    assert interface.executed == []


@pytest.mark.parametrize("phase", [VoiceServiceState.SPEAKING, VoiceServiceState.THINKING,
                                  VoiceServiceState.TRANSCRIBING])
def test_background_stop_is_local_and_uses_canonical_command(monkeypatch, phase):
    import threading
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock, stop_interrupt_enabled=True)
    service._state = phase
    service._stop_recognizer = SimpleNamespace(reset=lambda: None, feed=lambda frame: "stop")
    service._transcriber.transcribe = lambda utterance: pytest.fail("background STOP used cloud STT")
    frame = AudioFrame(8, clock.now_ns, 48000, 1, "S16_LE", 960, bytes(1920))
    def read(*args, **kwargs):
        return frame
    monkeypatch.setattr(service._microphone.port, "read_after", read)
    executed = threading.Event()
    original = interface.execute
    def execute(action, **kwargs):
        original(action, **kwargs)
        executed.set()
        service._stop_event.set()
    monkeypatch.setattr(interface, "execute", execute)
    service._enable_interrupts()
    thread = threading.Thread(target=service._interrupt_stop_loop, daemon=True)
    thread.start()
    try:
        assert executed.wait(1)
        assert interface.executed == [("v3.command.stop", {})]
        assert service._stop_interrupt_latched.is_set()
    finally:
        service._stop_event.set()
        thread.join(1)


@pytest.mark.parametrize("llm_enabled", [False, True])
def test_local_stop_interrupt_default_off_never_reads_or_stops(monkeypatch, llm_enabled):
    def forbidden(*args, **kwargs):
        pytest.fail("disabled local STOP interrupt reached decoder, microphone or thread")
    # Wake has its own explicitly supplied recognizer in this fixture.
    monkeypatch.setattr("r2b4_voice.voice_service.LocalKeywordRecognizer", forbidden)
    service, interface, _, _ = build_service(running=True, clock=Clock(), llm_enabled=llm_enabled)
    assert service.snapshot().stop_interrupt_enabled is False
    assert service._stop_recognizer is None
    monkeypatch.setattr(service._microphone.port, "read_after", forbidden)
    monkeypatch.setattr(service._interrupt_thread, "start", forbidden)
    service._enable_interrupts()
    assert not service._interrupt_enabled.is_set()
    assert service._handle_interrupt_transcript("állj", phase="SPEAKING") is False
    service._interrupt_stop_loop()
    service._stop_event.set()
    assert service.run_forever() == 0
    assert interface.executed == []


@pytest.mark.parametrize("project_value,process_value,cli,expected", [
    (None, None, [], False),
    ("1", None, [], True),
    ("1", "off", [], False),
    ("1", None, ["--no-stop-interrupt"], False),
    ("0", None, ["--stop-interrupt"], True),
])
def test_stop_interrupt_configuration_precedence(monkeypatch, project_value, process_value, cli, expected):
    from r2b4_voice.voice_service import _parser, _resolved_stop_interrupt
    name = "R2B4_VOICE_STOP_INTERRUPT_ENABLED"
    monkeypatch.delenv(name, raising=False)
    if process_value is not None:
        monkeypatch.setenv(name, process_value)
    project = {} if project_value is None else {name: project_value}
    args = _parser().parse_args(cli)
    assert _resolved_stop_interrupt(project, args.stop_interrupt) is expected
    if project_value is None and process_value is None and not cli:
        with pytest.raises(ValueError, match=name):
            _resolved_stop_interrupt({name: "maybe"})
        with pytest.raises(ValueError, match="stop_interrupt_enabled must be bool"):
            VoiceServiceConfig(stop_interrupt_enabled=1)


def test_recent_own_speech_is_rejected_but_stop_has_priority(monkeypatch):
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock)
    service._play_speech("Köszönöm szépen a segítséget.")
    service._open_session()
    service._resume_session_timeout()
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)
    service._transcriber.text = "Köszönöm szépen a segítséget."
    service._conversation_cycle()
    assert interface.executed == []
    service._input_guard.spoken("stop", clock.now_ns)
    service._transcriber.text = "stop"
    service._conversation_cycle()
    assert interface.executed == [("v3.command.stop", {})]


@pytest.mark.parametrize("late_phase", ["stt", "llm"])
def test_absolute_session_deadline_discards_late_results(monkeypatch, late_phase):
    from dataclasses import replace
    clock = Clock()
    service, interface, tts, playback = build_service(running=True, clock=clock)
    service._config = replace(service._config, session_max_s=2)
    service._open_session()
    service._resume_session_timeout()
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)
    service._route_evidence = SimpleNamespace(emit=lambda *args, **kwargs: None)
    def transcribe(utterance):
        if late_phase == "stt":
            clock.now_ns += 3_000_000_000
        return "Szeretnék beszélgetni"
    service._transcriber.transcribe = transcribe
    def wait(*args, **kwargs):
        clock.now_ns += 3_000_000_000
        return {"spoken_text": "Ez már késői válasz.", "error": None}
    service._conversation.wait_for_turn = wait
    service._conversation_cycle()
    assert not service.snapshot().session_open
    assert not tts.texts and not playback.items
    assert not any(action == "v3.command.stop" for action, _ in interface.executed)


def test_local_stop_during_stt_cannot_be_cleared_by_late_result(monkeypatch):
    service, interface, tts, _ = build_service(running=True, clock=Clock(), stop_interrupt_enabled=True)
    service._open_session()
    service._resume_session_timeout()
    monkeypatch.setattr(service, "_read_utterance", lambda: object())
    def transcribe(utterance):
        service._handle_interrupt_transcript("stop", phase="TRANSCRIBING")
        return "Indulj el"
    service._transcriber.transcribe = transcribe
    service._conversation_cycle()
    assert interface.executed == [("v3.command.stop", {})]
    assert not tts.texts and not service.snapshot().session_open


def test_energy_frames_cannot_extend_conversation_forever(monkeypatch):
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock)
    service._open_session()
    service._resume_session_timeout()
    origin = clock.now_ns
    def read(*args, **kwargs):
        service._microphone.sequence += 1
        return AudioFrame(service._microphone.sequence, clock.now_ns, 48000, 1, "S16_LE", 960,
                          struct.pack("<h", 1000) * 960)
    monkeypatch.setattr(service._microphone.port, "read_after", read)
    # Intermittent energy below the utterance builder's start threshold still
    # used to refresh the conversation on every voiced frame.
    for offset in range(0, 17):
        clock.now_ns = origin + offset * 1_000_000_000
        service._conversation_cycle()
        if not service._session_open:
            break
    assert not service.snapshot().session_open
    assert interface.executed == []


def test_sentence_captured_before_timeout_can_finish_when_consumed_late(monkeypatch):
    clock = Clock()
    service, interface, _, playback = build_service(running=True, clock=clock)
    service._transcriber.text = "igen"
    service._open_session()
    service._resume_session_timeout()
    origin = clock.now_ns
    frames = [AudioFrame(8 + i, origin + 9_900_000_000 + i * 20_000_000,
                         48000, 1, "S16_LE", 960,
                         struct.pack("<h", 1000 if i < 4 else 0) * 960)
              for i in range(22)]
    def read(*args, **kwargs):
        frame = frames.pop(0)
        clock.now_ns = frame.read_monotonic_ns + 200_000_000
        return frame
    monkeypatch.setattr(service._microphone.port, "read_after", read)
    monkeypatch.setattr(service, "_settle_and_discard", lambda: None)
    clock.now_ns = origin + 10_100_000_000
    while frames:
        service._conversation_cycle()
    assert interface.executed == [("conversation.submit_text", {"text": "igen", "source": "stt"})]
    assert service.snapshot().session_open and len(playback.items) == 1


def test_synthesis_cannot_start_playback_after_session_deadline():
    from dataclasses import replace
    clock = Clock()
    service, _, _, playback = build_service(running=True, clock=clock)
    service._config = replace(service._config, session_max_s=1)
    service._open_session()
    def synthesize(text):
        clock.now_ns += 2_000_000_000
        return text
    service._tts.synthesize = synthesize
    with pytest.raises(RuntimeError, match="SPEECH_CANCELLED"):
        service._play_speech("Késői válasz")
    assert playback.items == []


def test_local_stop_rejects_audio_captured_before_enable(monkeypatch):
    clock = Clock()
    service, interface, _, _ = build_service(running=True, clock=clock, stop_interrupt_enabled=True)
    def forbidden(frame):
        pytest.fail("previous lane PCM reached keyword decoder")
    service._stop_recognizer = SimpleNamespace(reset=lambda: None, feed=forbidden)
    frame = AudioFrame(8, clock.now_ns - 300_000_000, 48000, 1, "S16_LE", 960, bytes(1920))
    def read(*args, **kwargs):
        service._stop_event.set()
        return frame
    monkeypatch.setattr(service._microphone.port, "read_after", read)
    service._enable_interrupts()
    service._interrupt_stop_loop()
    assert interface.executed == []


@pytest.mark.parametrize("text", ["igen", "jó", "Köszönöm szépen."])
def test_short_own_answers_do_not_create_feedback_but_numeric_answers_are_valid(text):
    from r2b4_voice.voice_input import VoiceInputGuard
    guard = VoiceInputGuard()
    assert guard.rejection("2", 100) is None
    assert guard.rejection("igen", 100) is None
    guard.spoken(text, 100)
    assert guard.rejection(text, 200) == "RECENT_ROBOT_SPEECH"
    assert guard.rejection(text, 16_000_000_100) is None
