"""Skill audio delivery, cancellation and single-owner microphone behavior."""
import asyncio
from contextlib import contextmanager
from pathlib import Path
import struct
import shutil
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.hri_audio import HriAudioAdapter
from r2b4_orchestration.robot_runtime import PublicRobotRuntime, serve
from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from r2b4_voice.skill_audio import SkillAudioRequests, SkillAudioServer, audio_request
from r2b4_voice.voice_service import VoiceConversationService, VoiceServiceConfig
from r2b4_voice.voice_output import PcmWavePlayer, VoicePlaybackError
from v3.adapters.microphone import AudioFrame, MicrophoneState


class Microphone:
    def __init__(self):
        self.port = self
        self.sequence = 0
        self.reads = 0

    def start(self):
        return True

    def stop(self):
        pass

    def health(self):
        return SimpleNamespace(state=MicrophoneState.CAPTURING, sequence=self.sequence)

    def read_after(self, sequence, timeout_s=1):
        self.reads += 1
        self.sequence += 1
        amplitude = 2000 if self.reads <= 6 else 0
        return AudioFrame(self.sequence, time.monotonic_ns(), 48000, 1, "S16_LE", 960,
                          struct.pack("<h", amplitude) * 960)


@contextmanager
def audio_stack(root, *, transcribe=None, synthesize=None, play=None, llm_enabled=True):
    requests = SkillAudioRequests()
    calls = []
    mic = Microphone()
    def played(speech, *, cancel_event):
        assert not cancel_event.is_set()
        calls.append(("played", speech))
        return "test-player"
    service = VoiceConversationService(mic,
        SimpleNamespace(transcribe=transcribe or (lambda utterance: "A konyha")),
        SimpleNamespace(robot_running=lambda: False),
        SimpleNamespace(execute=lambda *args, **kw: calls.append((args, kw))),
        SimpleNamespace(session_id="test", wait_for_turn=lambda *args, **kw: None) if llm_enabled else None,
        SimpleNamespace(synthesize=synthesize or (lambda text: text), model="fake-piper", voice="hu"),
        SimpleNamespace(play=play or played), audio_requests=requests,
        config=VoiceServiceConfig(speaker_settle_s=.001, llm_enabled=llm_enabled))
    server = SkillAudioServer(root, requests, state_reader=lambda: {
        "microphone_state": "CAPTURING", "llm_enabled": service._config.llm_enabled,
        "wake_enabled": service._config.llm_enabled})
    server.start()
    stop = threading.Event()
    def work():
        while not stop.is_set():
            if not service._serve_skill_audio():
                stop.wait(.005)
    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    try:
        yield service, requests, calls
    finally:
        requests.close()
        service.request_stop()
        stop.set()
        thread.join(timeout=1)
        server.close()


class Backend:
    def capabilities(self):
        return {"capabilities": {}}

    def stop(self):
        return {"status": "STOPPED"}

    def read(self, resource):
        return {}


class LocalSDK(AsyncRobotSDK):
    def __init__(self, runtime):
        super().__init__()
        self.runtime = runtime

    async def request(self, operation, *, timeout_s=None, **arguments):
        return await asyncio.to_thread(self.runtime.dispatch, {"operation": operation, **arguments})


def test_sdk_speak_and_listen_cross_host_and_voice_socket_without_robot_commands(tmp_path):
    with audio_stack(tmp_path) as (service, requests, calls):
        adapter = HriAudioAdapter(tmp_path)
        runtime = PublicRobotRuntime(Backend(), hri_audio=adapter)
        robot = LocalSDK(runtime)
        async def scenario():
            from robot_skills import speak, listen
            spoken = await speak.run(robot, "Szia!")
            assert spoken["status"] == "PLAYED" and spoken["delivery"] == "audio"
            heard = await listen.run(robot, timeout_s=1)
            assert heard["status"] == "HEARD" and heard["text"] == "A konyha"
            assert (await robot.read("hri.state"))["available"] is True
        try:
            asyncio.run(scenario())
            # Explicit skill listening must never submit a second agent turn.
            assert calls == [("played", "Szia!")]
            assert service._microphone.reads >= 24
        finally:
            runtime.close()


def test_espeak_hungarian_speech_reaches_existing_hri_player_offline(tmp_path, monkeypatch):
    from r2b4_voice.tts_provider import build_tts_client, diagnose_tts
    from robot_skills import speak
    if not shutil.which("espeak-ng"):
        pytest.skip("optional espeak-ng system package is not installed")
    monkeypatch.setenv("R2B4_TTS_PROVIDER", "espeak-ng")
    monkeypatch.setenv("R2B4_ESPEAK_VOICE", "hu")
    monkeypatch.setenv("R2B4_ESPEAK_SPEED_WPM", "175")
    client = build_tts_client(tmp_path, {}, resident=True)
    assert diagnose_tts(tmp_path, {})["tts_status"] == "PASS"
    with audio_stack(tmp_path, synthesize=client.synthesize, llm_enabled=False) as (_, _, calls):
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        try:
            result = asyncio.run(speak.run(LocalSDK(runtime), "Szia! Árvíztűrő tükörfúrógép."))
            assert result["status"] == "PLAYED"
            speech = calls[0][1]
            assert speech.model == "espeak-ng" and speech.voice == "hu"
            assert speech.channels == 1 and speech.sample_width_bytes == 2
            assert speech.sample_rate_hz > 0 and len(speech.pcm) > 1000
        finally:
            runtime.close()


@pytest.mark.parametrize("transport", ["local", "public"])
def test_accepted_speech_survives_delayed_audio_job_receipt_without_resubmission(tmp_path, monkeypatch, transport):
    with audio_stack(tmp_path) as (_, requests, calls):
        actions = []
        original_request = requests.request
        def delayed_job(action, parameters, **kwargs):
            actions.append(action)
            result = original_request(action, parameters, **kwargs)
            if action == "hri.job" and actions.count(action) == 1:
                time.sleep(.65)  # Exceed the real voice socket's .5 s timeout.
            return result
        monkeypatch.setattr(requests, "request", delayed_job)
        endpoint = tmp_path / "robot.sock"
        runtime = PublicRobotRuntime(Backend(), root=tmp_path, socket_path=endpoint,
                                     hri_audio=HriAudioAdapter(tmp_path))
        stop, thread = threading.Event(), None
        robot = LocalSDK(runtime)
        if transport == "public":
            thread = threading.Thread(target=serve, args=(tmp_path, endpoint),
                                      kwargs={"runtime": runtime, "stop_event": stop}, daemon=True)
            thread.start()
            deadline = time.monotonic() + 2
            while not endpoint.exists() and time.monotonic() < deadline:
                time.sleep(.005)
            robot = AsyncRobotSDK(endpoint, root=tmp_path)
        try:
            result = asyncio.run(robot.hri.speak("Egy szék.", timeout_s=2))
            assert result["status"] == "PLAYED"
            assert actions.count("hri.speak") == 1
            assert actions.count("hri.job") >= 2
            assert calls == [("played", "Egy szék.")]
        finally:
            if thread is not None:
                stop.set()
                thread.join(timeout=2)
                assert not thread.is_alive()
            else:
                runtime.close()


@pytest.mark.parametrize("action", ["speak", "listen", "ask"])
def test_audio_submission_timeout_is_reported_without_resubmission(tmp_path, monkeypatch, action):
    with audio_stack(tmp_path) as (_, requests, calls):
        actions = []
        original_request = requests.request
        def delayed_submission(name, parameters, **kwargs):
            actions.append(name)
            result = original_request(name, parameters, **kwargs)
            if name == "hri." + action:
                time.sleep(.65)  # Admission may already have produced audio.
            return result
        monkeypatch.setattr(requests, "request", delayed_submission)
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        async def scenario():
            method = getattr(LocalSDK(runtime).hri, action)
            args = () if action == "listen" else ("Szia!",)
            with pytest.raises(RuntimeError, match="^HRI_VOICE_SERVICE_TIMEOUT$"):
                await method(*args, timeout_s=2)
        try:
            asyncio.run(scenario())
            assert actions.count("hri." + action) == 1
            assert "hri.job" not in actions
        finally:
            runtime.close()


def test_absent_voice_service_fails_without_audio_retry(tmp_path, monkeypatch):
    adapter = HriAudioAdapter(tmp_path)
    actions = []
    original_call = adapter.call
    def recorded_call(action, parameters, **kwargs):
        actions.append(action)
        return original_call(action, parameters, **kwargs)
    monkeypatch.setattr(adapter, "call", recorded_call)
    runtime = PublicRobotRuntime(Backend(), hri_audio=adapter)
    try:
        with pytest.raises(RuntimeError, match="^HRI_VOICE_SERVICE_UNAVAILABLE$"):
            asyncio.run(LocalSDK(runtime).hri.speak("Szia!"))
        assert actions == ["hri.speak"]
    finally:
        runtime.close()


def test_llm_disabled_preserves_speak_listen_and_ask(tmp_path, monkeypatch):
    from r2b4_voice import llm_provider, conversation_interface
    monkeypatch.setenv("R2B4_LLM_ENABLED", "0")
    with pytest.raises(RuntimeError, match="LLM_DISABLED"):
        llm_provider.build_llm_client(provider="openai")
    with pytest.raises(RuntimeError, match="LLM_DISABLED"):
        conversation_interface.build_voice_interface(tmp_path)
    with audio_stack(tmp_path, llm_enabled=False) as (service, requests, calls):
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        async def scenario():
            from robot_skills import speak, listen, ask
            robot = LocalSDK(runtime)
            state = await robot.read("hri.state")
            assert state["llm_enabled"] is False and state["wake_enabled"] is False
            assert (await speak.run(robot, "Szia!"))["status"] == "PLAYED"
            assert (await listen.run(robot, timeout_s=1))["text"] == "A konyha"
            service._microphone.reads = 0
            assert (await ask.run(robot, "Melyik szoba?", timeout_s=1))["text"] == "A konyha"
        try:
            asyncio.run(scenario())
            assert calls == [("played", "Szia!"), ("played", "Melyik szoba?")]
        finally:
            runtime.close()


@pytest.mark.parametrize("stop_interrupt_enabled", [False, True])
@pytest.mark.parametrize("arguments", [[], ["--hri-only"]])
@pytest.mark.parametrize("tts_provider", ["piper", "espeak-ng"])
def test_request_only_main_builds_no_agent_or_llm_and_idle_does_not_capture(tmp_path, monkeypatch, stop_interrupt_enabled, arguments, tts_provider):
    from r2b4_voice import voice_service
    from v3 import operator_controller, robot_interface, runtime_performance
    monkeypatch.setenv("R2B4_LLM_ENABLED", "1")  # fixture restores process policy after main
    monkeypatch.setenv("R2B4_VOICE_STOP_INTERRUPT_ENABLED", str(int(stop_interrupt_enabled)))
    monkeypatch.setenv("R2B4_TTS_PROVIDER", tts_provider)
    monkeypatch.setenv("R2B4_VOICE_WAKE_ENABLED", "0")
    monkeypatch.setattr(voice_service, "_project_root", lambda: tmp_path)
    monkeypatch.setattr(voice_service, "_load_project_env", lambda root: {"GROQ_API_KEY": "test"})
    def forbidden(*args, **kwargs):
        pytest.fail("HRI-only mode reached a forbidden agent/LLM/idle STT path")
    for name in ("_resolved_llm", "llm_auth_summary", "build_voice_interface", "VoiceActionExecutor"):
        monkeypatch.setattr(voice_service, name, forbidden)
    monkeypatch.setattr(runtime_performance, "apply_host_affinity", lambda *args: None)
    monkeypatch.setattr(operator_controller, "OperatorController", lambda **kw: SimpleNamespace(status=lambda: {}))
    monkeypatch.setattr(robot_interface, "RobotInterface", lambda **kw: SimpleNamespace(execute=forbidden))
    mic = Microphone()
    monkeypatch.setattr(voice_service, "NativeUsbMicrophone", lambda: mic)
    monkeypatch.setattr(voice_service, "GroqWakeTranscriber", lambda **kw: SimpleNamespace(transcribe=forbidden))
    monkeypatch.setattr(voice_service, "build_tts_client", lambda *args, **kw:
                        SimpleNamespace(model="piper-tts", synthesize=lambda text: text))
    monkeypatch.setattr(voice_service, "PcmWavePlayer", lambda: SimpleNamespace(play=forbidden))
    prepared = []
    def recognizer(keyword):
        return SimpleNamespace(prepare=lambda: prepared.append(keyword))
    monkeypatch.setattr(voice_service, "LocalKeywordRecognizer", recognizer)
    original_run = VoiceConversationService.run_forever
    def run(service):
        state = audio_request(tmp_path, "hri.state")
        assert state["llm_enabled"] is False and state["wake_enabled"] is False
        assert state["stop_interrupt_enabled"] is stop_interrupt_enabled
        assert state["stop_provider"] == ("pocketsphinx" if stop_interrupt_enabled else None)
        assert prepared == (["stop"] if stop_interrupt_enabled else [])
        assert state["llm_provider"] is None and state["mode"] == "REQUEST_ONLY"
        service._status_file = None
        for name in ("_wake_cycle", "_conversation_cycle", "_open_session"):
            with pytest.raises(RuntimeError, match="LLM_DISABLED"):
                getattr(service, name)()
        with pytest.raises(RuntimeError, match="LLM_DISABLED"):
            service._execute_selected_plan(None, interaction_id="test")
        timer = threading.Timer(.05, service.request_stop)
        timer.start()
        try:
            assert original_run(service) == 0
        finally:
            timer.cancel()
        assert mic.reads == 0
        return 0
    monkeypatch.setattr(VoiceConversationService, "run_forever", run)
    assert voice_service.main(arguments) == 0


def test_wake_requires_explicit_activation(monkeypatch):
    from r2b4_voice.voice_service import _resolved_wake
    monkeypatch.delenv("R2B4_VOICE_WAKE_ENABLED", raising=False)
    assert _resolved_wake({}) is False
    assert _resolved_wake({"R2B4_VOICE_WAKE_ENABLED": "1"}) is True
    assert _resolved_wake({"R2B4_VOICE_WAKE_ENABLED": "1"}, False) is False
    assert _resolved_wake({}, True) is True


def test_request_only_speech_suspends_normal_capture_and_does_not_open_session(tmp_path):
    stopped = []
    def play(text, *, cancel_event):
        assert stopped
        assert service._microphone.reads == 0
        assert not service._session_open
        return "test-player"
    with audio_stack(tmp_path, play=play, llm_enabled=False) as (service, _, _):
        service._microphone.stop = lambda: stopped.append(True)
        receipt = audio_request(tmp_path, "hri.speak", {"text": "Szia!", "timeout_s": 1})
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            result = audio_request(tmp_path, "hri.job", {"job_id": receipt["job_id"]})
            if result["status"] == "PLAYED":
                break
            time.sleep(.01)
        assert result["status"] == "PLAYED"
        assert service._microphone.reads == 0 and not service._session_open


@pytest.mark.parametrize("stop_interrupt_enabled", [False, True])
@pytest.mark.parametrize("tts_provider", ["piper", "espeak-ng"])
def test_hri_diagnostic_loads_only_enabled_local_keywords(tmp_path, monkeypatch, capsys, stop_interrupt_enabled, tts_provider):
    import json
    from r2b4_voice import voice_service
    from v3.adapters import microphone
    from v3 import runtime_performance
    monkeypatch.setenv("R2B4_LLM_ENABLED", "0")
    monkeypatch.setenv("R2B4_TTS_PROVIDER", tts_provider)
    monkeypatch.delenv("R2B4_VOICE_STOP_INTERRUPT_ENABLED", raising=False)
    monkeypatch.setattr(voice_service, "_project_root", lambda: tmp_path)
    monkeypatch.setattr(voice_service, "_load_project_env", lambda root: {"GROQ_API_KEY": "test"})
    monkeypatch.setattr(runtime_performance, "apply_host_affinity", lambda *args: None)
    monkeypatch.setattr(voice_service, "diagnose_tts", lambda *args, **kwargs: {"tts_status": "PASS"})
    monkeypatch.setattr(microphone, "resolve_usb_microphone", lambda:
                        SimpleNamespace(usb_path="test", alsa_pcm_name="test"))
    monkeypatch.setattr(voice_service, "PcmWavePlayer", lambda: SimpleNamespace(available_player=lambda: "test"))
    prepared = []
    monkeypatch.setattr(voice_service, "LocalKeywordRecognizer", lambda keyword:
                        SimpleNamespace(prepare=lambda: prepared.append(keyword)))
    args = ["--check", "--hri-only"] + (["--stop-interrupt"] if stop_interrupt_enabled else [])
    assert voice_service.main(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["stop_interrupt_enabled"] is stop_interrupt_enabled
    assert result["local_keywords"]["status"] == ("PASS" if stop_interrupt_enabled else "DISABLED")
    assert prepared == (["stop"] if stop_interrupt_enabled else [])


@pytest.mark.parametrize("stop_code", [0, 1])
def test_voice_test_cli_stops_managed_wake_before_hri_only(tmp_path, monkeypatch, stop_code):
    from v3 import launcher_extras
    calls = []
    monkeypatch.setattr(launcher_extras, "_systemctl_value", lambda *args: ("active", 0))
    def systemctl(args):
        calls.append(("systemctl", args))
        return SimpleNamespace(returncode=stop_code)
    def launch(args, **kw):
        calls.append(("launch", args))
        assert args[-1] == "--hri-only"
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(launcher_extras, "_systemctl", systemctl)
    monkeypatch.setattr(launcher_extras.subprocess, "run", launch)
    assert launcher_extras.voice_command(["test"], tmp_path) == stop_code
    assert calls[0] == ("systemctl", ["stop", launcher_extras.VOICE_UNIT])
    assert len(calls) == (1 if stop_code else 2)


def test_ask_keeps_question_and_answer_in_one_audio_request(tmp_path):
    with audio_stack(tmp_path) as (service, requests, calls):
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        async def scenario():
            from robot_skills import ask
            result = await ask.run(LocalSDK(runtime), "Melyik szoba?", timeout_s=1)
            assert result["status"] == "HEARD" and result["text"] == "A konyha"
        try:
            asyncio.run(scenario())
            assert calls == [("played", "Melyik szoba?")]
            assert not service._builder.last_frame_voiced
            # Normal wake capture resumes after the answer, not from its PCM.
            assert service._read_utterance() is None
            assert len(calls) == 1
        finally:
            runtime.close()


def test_saved_skillworker_uses_public_host_and_shared_audio_owner(tmp_path):
    with audio_stack(tmp_path) as (_, requests, calls):
        endpoint = tmp_path / "robot.sock"
        runtime = PublicRobotRuntime(Backend(), root=tmp_path, socket_path=endpoint)
        source = (Path(__file__).resolve().parents[3] / "robot_skills" / "speak.py").read_text()
        runtime.skill_library.create("speak", source)
        stop = threading.Event()
        thread = threading.Thread(target=serve, args=(tmp_path, endpoint),
                                  kwargs={"runtime": runtime, "stop_event": stop}, daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 2
            while not endpoint.exists() and time.monotonic() < deadline:
                time.sleep(.005)
            run = runtime.execute("skill.run", {"name": "speak", "parameters": {"text": "Szia!"}})
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                result = runtime.skills.status(run["run_id"])
                if result["state"] in {"SUCCEEDED", "FAILED", "CANCELLED"} and not result["finalizing"]:
                    break
                time.sleep(.005)
            assert result["state"] == "SUCCEEDED", result
            assert result["result"]["status"] == "PLAYED"
            assert calls == [("played", "Szia!")]
        finally:
            stop.set()
            thread.join(timeout=2)
            assert not thread.is_alive()


def test_listen_silence_timeout_and_cancel_allow_next_request(tmp_path):
    with audio_stack(tmp_path) as (service, requests, calls):
        service._microphone.reads = 100  # silence only
        adapter = HriAudioAdapter(tmp_path)
        robot = LocalSDK(PublicRobotRuntime(Backend(), hri_audio=adapter))
        async def scenario():
            assert (await robot.hri.listen(timeout_s=.1))["status"] == "TIMEOUT"
            task = asyncio.create_task(robot.hri.listen(timeout_s=2))
            await asyncio.sleep(.03)
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
            assert (await robot.hri.speak("Folytatás"))["status"] == "PLAYED"
        try:
            asyncio.run(scenario())
        finally:
            robot.runtime.close()


@pytest.mark.parametrize("phase", ["synthesis", "transcription"])
def test_owner_release_discards_late_audio_or_transcript(tmp_path, phase):
    entered, finish = threading.Event(), threading.Event()
    def blocked(value):
        entered.set()
        assert finish.wait(2)
        return "late-result"
    with audio_stack(tmp_path, synthesize=blocked if phase == "synthesis" else None,
                     transcribe=blocked if phase == "transcription" else None) as (_, requests, calls):
        try:
            action = "hri.speak" if phase == "synthesis" else "hri.listen"
            params = {"text": "Szia!"} if phase == "synthesis" else {}
            receipt = audio_request(tmp_path, action, params, owner="old-invocation")
            assert entered.wait(1)
            audio_request(tmp_path, "hri.release", owner="old-invocation")
            finish.set()
            result = audio_request(tmp_path, "hri.job", {"job_id": receipt["job_id"]}, owner="old-invocation")
            assert result["status"] == "CANCELLED" and "text" not in result
            with pytest.raises(RuntimeError, match="OWNER_RELEASED"):
                audio_request(tmp_path, action, params, owner="old-invocation")
            assert not calls
        finally:
            finish.set()


def test_dead_host_does_not_start_queued_audio_and_other_owner_cannot_cancel():
    requests = SkillAudioRequests()
    requests.request("hri.speak", {"text": "Szia!"}, pid=2_147_483_647, owner="absent")
    assert requests.take() is None
    process = subprocess.Popen([sys.executable, "-c", "pass"])
    try:
        receipt = requests.request("hri.speak", {"text": "Szia!"}, pid=process.pid, owner="a")
        with pytest.raises(RuntimeError, match="JOB_UNAVAILABLE"):
            requests.request("hri.cancel", {"job_id": receipt["job_id"]}, owner="b")
        process.wait(timeout=2)
        assert requests.take() is None
        assert requests.request("hri.state", {})["busy"] is False
    finally:
        process.wait(timeout=2)
        requests.close()


def test_host_stop_cancels_audio_without_waiting_for_blocked_synthesis(tmp_path):
    entered, finish = threading.Event(), threading.Event()
    def blocked(text):
        entered.set()
        assert finish.wait(2)
        return text
    with audio_stack(tmp_path, synthesize=blocked) as (_, requests, calls):
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        try:
            receipt = runtime.dispatch({"operation": "call", "action": "hri.speak", "parameters": {"text": "Szia!"}})
            assert entered.wait(1)
            started = time.monotonic()
            runtime.preempt("USER_STOP")
            assert time.monotonic() - started < .2
            deadline = time.monotonic() + 1
            while requests.request("hri.state", {})["busy"] and time.monotonic() < deadline:
                time.sleep(.005)
            assert requests.request("hri.state", {})["busy"] is False
            finish.set()
            assert not calls
        finally:
            finish.set()
            runtime.close()


def test_cancel_before_submission_receipt_also_releases_admitted_audio(tmp_path):
    synthesizing, finish_synthesis = threading.Event(), threading.Event()
    def blocked(text):
        synthesizing.set()
        assert finish_synthesis.wait(2)
        return text
    with audio_stack(tmp_path, synthesize=blocked) as (_, requests, calls):
        runtime = PublicRobotRuntime(Backend(), hri_audio=HriAudioAdapter(tmp_path))
        async def scenario():
            receipt_ready, return_receipt = asyncio.Event(), asyncio.Event()
            class DelayedSDK(LocalSDK):
                async def call(self, action, **parameters):
                    result = await super().call(action, **parameters)
                    if action == "hri.speak":
                        receipt_ready.set()
                        await return_receipt.wait()
                    return result
            task = asyncio.create_task(DelayedSDK(runtime).hri.speak("Szia!"))
            await asyncio.wait_for(receipt_ready.wait(), 1)
            assert await asyncio.to_thread(synthesizing.wait, 1)
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
            return_receipt.set()
            deadline = time.monotonic() + 1
            while requests.request("hri.state", {})["busy"] and time.monotonic() < deadline:
                await asyncio.sleep(.005)
            assert requests.request("hri.state", {})["busy"] is False
            finish_synthesis.set()
            assert not calls
        try:
            asyncio.run(scenario())
        finally:
            finish_synthesis.set()
            runtime.close()


def test_stop_heard_by_skill_uses_canonical_stop_instead_of_returning_command(tmp_path):
    with audio_stack(tmp_path, transcribe=lambda utterance: "stop") as (_, requests, calls):
        adapter = HriAudioAdapter(tmp_path)
        runtime = PublicRobotRuntime(Backend(), hri_audio=adapter)
        try:
            with pytest.raises(RuntimeError, match="CANCELLED"):
                asyncio.run(LocalSDK(runtime).hri.listen(timeout_s=1))
            assert calls == [(("v3.command.stop",), {})]
        finally:
            runtime.close()


def test_cancellable_player_terminates_running_process(tmp_path):
    pid_file = tmp_path / "player.pid"
    cancel = threading.Event()
    def run():
        with pytest.raises(VoicePlaybackError, match="cancelled"):
            PcmWavePlayer._play_cancellable([sys.executable, "-c",
                "import os,sys,time; from pathlib import Path; "
                "Path(sys.argv[1]).write_text(str(os.getpid())); time.sleep(20)", str(pid_file)], 25, cancel)
    thread = threading.Thread(target=run)
    thread.start()
    deadline = time.monotonic() + 2
    pid_text = ""
    while not pid_text and time.monotonic() < deadline:
        if pid_file.exists():
            pid_text = pid_file.read_text()
        time.sleep(.005)
    assert pid_text
    pid = int(pid_text)
    cancel.set()
    thread.join(timeout=1)
    assert not thread.is_alive()
    assert not Path(f"/proc/{pid}").exists()
