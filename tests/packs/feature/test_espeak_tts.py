"""Offline provider selection and the shared PCM output boundary."""
import io
import struct
import subprocess
import wave
from types import SimpleNamespace

import pytest

from r2b4_voice import espeak_tts, tts_provider


def wav_bytes(*, streaming=False, channels=1):
    output = io.BytesIO()
    with wave.open(output, "wb") as wav:
        wav.setnchannels(channels)
        wav.setsampwidth(2)
        wav.setframerate(16000)
        wav.writeframes(b"\x01\x00\x02\x00" * channels)
    payload = bytearray(output.getvalue())
    if streaming:
        struct.pack_into("<I", payload, 4, 0x7FFFF024)
        struct.pack_into("<I", payload, 40, 0x7FFFF000)
    return bytes(payload)


@pytest.mark.parametrize("streaming", [False, True])
def test_espeak_converts_wav_to_shared_pcm_with_utf8_stdin(monkeypatch, streaming):
    monkeypatch.setattr(espeak_tts.shutil, "which", lambda name: "/usr/bin/espeak-ng")
    calls = []
    def run(argv, **kwargs):
        calls.append((argv, kwargs))
        return SimpleNamespace(returncode=0, stdout=wav_bytes(streaming=streaming), stderr=b"")
    monkeypatch.setattr(espeak_tts.subprocess, "run", run)
    client = espeak_tts.EspeakTtsClient(espeak_tts.EspeakTtsConfig(speed_wpm=150))
    text = "Árvíztűrő tükörfúrógép.\n--help; $(false)"
    speech = client.synthesize(text)
    assert speech.pcm == b"\x01\x00\x02\x00"
    assert (speech.sample_rate_hz, speech.channels, speech.sample_width_bytes) == (16000, 1, 2)
    assert (speech.model, speech.voice) == ("espeak-ng", "hu")
    argv, kwargs = calls[0]
    assert "--stdout" in argv and "--stdin" in argv and "-m" not in argv
    assert argv[argv.index("-b") + 1] == "1"
    assert argv[argv.index("-v") + 1] == "hu"
    assert argv[argv.index("-s") + 1] == "150"
    assert text not in argv and kwargs["input"] == text.encode("utf-8")
    assert 0 < kwargs["timeout"] < 30 and not kwargs.get("shell", False)


@pytest.mark.parametrize("text", [None, " ", "x" * 2001])
def test_espeak_rejects_invalid_text_before_starting_process(monkeypatch, text):
    monkeypatch.setattr(espeak_tts.shutil, "which", lambda name: "/usr/bin/espeak-ng")
    def forbidden(*args, **kwargs):
        pytest.fail("invalid text reached eSpeak NG")
    monkeypatch.setattr(espeak_tts.subprocess, "run", forbidden)
    with pytest.raises(ValueError):
        espeak_tts.EspeakTtsClient().synthesize(text)


@pytest.mark.parametrize("failure", ["exit", "timeout", "oserror", "invalid-wav", "stereo"])
def test_espeak_failures_do_not_return_playable_audio(monkeypatch, failure):
    monkeypatch.setattr(espeak_tts.shutil, "which", lambda name: "/usr/bin/espeak-ng")
    def run(argv, **kwargs):
        if failure == "timeout":
            raise subprocess.TimeoutExpired(argv, kwargs["timeout"])
        if failure == "oserror":
            raise OSError("cannot execute")
        return SimpleNamespace(
            returncode=1 if failure == "exit" else 0,
            stdout=b"invalid" if failure == "invalid-wav" else wav_bytes(channels=2 if failure == "stereo" else 1),
            stderr=b"voice unavailable",
        )
    monkeypatch.setattr(espeak_tts.subprocess, "run", run)
    with pytest.raises(espeak_tts.EspeakTtsError):
        espeak_tts.EspeakTtsClient().synthesize("Szia!")


@pytest.mark.parametrize("resident", [False, True])
def test_factory_uses_project_config_and_environment_override_without_piper(tmp_path, monkeypatch, resident):
    for name in ("R2B4_TTS_PROVIDER", "R2B4_ESPEAK_VOICE", "R2B4_ESPEAK_SPEED_WPM"):
        monkeypatch.delenv(name, raising=False)
    conf = tmp_path / "conf"
    conf.mkdir()
    env_file = conf / ".wake.env"
    env_file.write_text("R2B4_TTS_PROVIDER=espeak-ng\nR2B4_ESPEAK_VOICE=hu\nR2B4_ESPEAK_SPEED_WPM=160\n")
    env_file.chmod(0o600)
    configs = []
    def espeak(config):
        configs.append(config)
        return SimpleNamespace(model="espeak-ng", voice=config.voice)
    def forbidden(*args, **kwargs):
        pytest.fail("eSpeak selection reached a neural/cloud provider")
    monkeypatch.setattr(tts_provider, "EspeakTtsClient", espeak)
    for name in ("ensure_piper_importable", "PiperTtsClient", "ResidentPiperTtsClient", "GeminiTtsClient"):
        monkeypatch.setattr(tts_provider, name, forbidden)
    assert tts_provider.build_tts_client(tmp_path, resident=resident).voice == "hu"
    assert configs[-1].speed_wpm == 160
    monkeypatch.setenv("R2B4_ESPEAK_VOICE", "hu+m3")
    monkeypatch.setenv("R2B4_ESPEAK_SPEED_WPM", "180")
    assert tts_provider.build_tts_client(tmp_path, resident=resident).voice == "hu+m3"
    assert configs[-1].speed_wpm == 180


def test_missing_espeak_dependency_is_explicit_and_diagnostic_fails(tmp_path, monkeypatch):
    monkeypatch.setenv("R2B4_TTS_PROVIDER", "espeak-ng")
    monkeypatch.setattr(espeak_tts.shutil, "which", lambda name: None)
    with pytest.raises(espeak_tts.EspeakTtsError, match="install the espeak-ng"):
        tts_provider.build_tts_client(tmp_path, {})
    result = tts_provider.diagnose_tts(tmp_path, {})
    assert result["tts_status"] == "FAIL" and result["tts_api_key"] == "NOT_REQUIRED"
    assert "espeak-ng" in result["tts_error"]
