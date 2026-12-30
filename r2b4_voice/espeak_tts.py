"""Offline eSpeak NG synthesis through the shared GeneratedSpeech contract.

Each bounded CLI call returns WAV on stdout; only the existing voice owner
plays audio. No neural model, resident sidecar or Python dependency is needed.
"""
from __future__ import annotations

import io
import math
import shutil
import subprocess
import wave
from dataclasses import dataclass

from .gemini_tts import GeneratedSpeech


class EspeakTtsError(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class EspeakTtsConfig:
    voice: str = "hu"
    speed_wpm: int = 175
    timeout_s: float = 10.0
    max_text_chars: int = 2000

    def __post_init__(self) -> None:
        if not self.voice.strip():
            raise ValueError("eSpeak NG voice must be non-empty")
        if type(self.speed_wpm) is not int or self.speed_wpm <= 0:
            raise ValueError("eSpeak NG speed_wpm must be a positive integer")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("timeout_s must be finite and positive")
        if self.max_text_chars <= 0:
            raise ValueError("max_text_chars must be positive")


class EspeakTtsClient:
    def __init__(self, config: EspeakTtsConfig | None = None) -> None:
        self._config = config or EspeakTtsConfig()
        self._executable = shutil.which("espeak-ng")
        if self._executable is None:
            raise EspeakTtsError("eSpeak NG executable not found; install the espeak-ng system package")

    @property
    def model(self) -> str:
        return "espeak-ng"

    @property
    def voice(self) -> str:
        return self._config.voice

    def synthesize(self, text: str) -> GeneratedSpeech:
        if not isinstance(text, str) or not text.strip():
            raise ValueError("TTS text must be non-empty")
        spoken = text.strip()
        if len(spoken) > self._config.max_text_chars:
            raise ValueError("TTS text exceeds configured maximum")
        try:
            # Text stays on UTF-8 stdin, never in shell/option arguments. stdout
            # rendering does not open a sound device or bypass PcmWavePlayer.
            result = subprocess.run(
                [self._executable, "--stdin", "--stdout", "-b", "1",
                 "-v", self.voice, "-s", str(self._config.speed_wpm)],
                input=spoken.encode("utf-8"),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=self._config.timeout_s,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            # subprocess.run kills and reaps a timed-out child before returning.
            raise EspeakTtsError(f"eSpeak NG synthesis failed: {type(exc).__name__}") from exc
        if result.returncode != 0:
            detail = result.stderr.decode("utf-8", "replace").strip()[:500]
            raise EspeakTtsError(f"eSpeak NG exited {result.returncode}: {detail}")
        try:
            with wave.open(io.BytesIO(result.stdout), "rb") as wav:
                # The streaming WAV header may advertise more frames than the
                # actual payload. readframes stops at EOF; use the actual PCM.
                pcm = wav.readframes(wav.getnframes())
                return GeneratedSpeech(
                    pcm=pcm,
                    sample_rate_hz=wav.getframerate(),
                    channels=wav.getnchannels(),
                    sample_width_bytes=wav.getsampwidth(),
                    model=self.model,
                    voice=self.voice,
                )
        except (wave.Error, EOFError, ValueError) as exc:
            raise EspeakTtsError(f"eSpeak NG returned invalid audio: {exc}") from exc


__all__ = ["EspeakTtsClient", "EspeakTtsConfig", "EspeakTtsError"]
