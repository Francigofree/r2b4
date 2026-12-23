"""Skill audio delivery, cancellation and single-owner microphone behavior."""
import asyncio
from contextlib import contextmanager
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.hri_audio import HriAudioAdapter
from r2b4_orchestration.robot_runtime import PublicRobotRuntime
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
def audio_stack(root, *, transcribe=None, synthesize=None, play=None):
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
        SimpleNamespace(session_id="test", wait_for_turn=lambda *args, **kw: None),
        SimpleNamespace(synthesize=synthesize or (lambda text: text), model="fake-piper", voice="hu"),
        SimpleNamespace(play=play or played), audio_requests=requests,
        config=VoiceServiceConfig(speaker_settle_s=.001))
    server = SkillAudioServer(root, requests, state_reader=lambda: {"microphone_state": "CAPTURING"})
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
    while not pid_file.exists() and time.monotonic() < deadline:
        time.sleep(.005)
    assert pid_file.exists()
    pid = int(pid_file.read_text())
    cancel.set()
    thread.join(timeout=1)
    assert not thread.is_alive()
    assert not Path(f"/proc/{pid}").exists()
