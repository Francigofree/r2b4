"""Groq STT transport with shared quota admission and passive request evidence."""

from __future__ import annotations

import array
import io
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
import uuid
import wave
from dataclasses import dataclass
from typing import Callable

from .wake_core import WakeUtterance
from .stt_admission import GROQ_STT_GATE, SttAdmissionBlocked
from .stt_observation import observe_stt


class WakeTranscriptionError(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class GroqWakeSttConfig:
    endpoint: str = "https://api.groq.com/openai/v1/audio/transcriptions"
    # R2B4 live A/B validation 2026-09-23:
    # whisper-large-v3 transcribed the clean Hungarian command correctly while
    # whisper-large-v3-turbo did not. Voice commands are error-sensitive, so
    # accuracy is the production default.
    model: str = "whisper-large-v3"
    language: str = "hu"
    prompt: str = "Magyar nyelvű, robotnak szóló emberi beszéd."
    timeout_s: float = 12.0

    # Conservative host-side preprocessing before upload. The microphone HAL
    # remains native 48 kHz mono S16_LE; this filter is applied only to the
    # bounded utterance sent to STT.
    highpass_hz: float = 80.0

    def __post_init__(self) -> None:
        if not self.endpoint.startswith("https://"):
            raise ValueError("Groq STT endpoint must use https")
        if not self.model.strip():
            raise ValueError("model must be non-empty")
        if not self.language.strip():
            raise ValueError("language must be non-empty")
        if self.timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        if (
            isinstance(self.highpass_hz, bool)
            or not isinstance(self.highpass_hz, (int, float))
            or not math.isfinite(float(self.highpass_hz))
            or float(self.highpass_hz) < 0.0
        ):
            raise ValueError("highpass_hz must be finite and >= 0")


UrlOpen = Callable[..., object]


class GroqWakeTranscriber:
    __slots__ = ("_api_key", "_config", "_urlopen", "_gate", "_observer")

    def __init__(
        self,
        api_key: str | None = None,
        config: GroqWakeSttConfig = GroqWakeSttConfig(),
        *,
        urlopen: UrlOpen = urllib.request.urlopen,
        gate=GROQ_STT_GATE,
        observer=observe_stt,
    ) -> None:
        key = api_key if api_key is not None else os.environ.get("GROQ_API_KEY")
        if not isinstance(key, str) or not key.strip():
            raise WakeTranscriptionError("GROQ_API_KEY is not configured")
        if not isinstance(config, GroqWakeSttConfig):
            raise TypeError("config must be GroqWakeSttConfig")
        if not callable(urlopen):
            raise TypeError("urlopen must be callable")
        self._api_key = key.strip()
        self._config = config
        self._urlopen = urlopen
        self._gate = gate
        self._observer = observer

    def transcribe(self, utterance: WakeUtterance) -> str:
        if not isinstance(utterance, WakeUtterance):
            raise TypeError("utterance must be WakeUtterance")
        fields = {
            "request_id": uuid.uuid4().hex,
            "provider": "groq", "model": self._config.model,
            "audio_duration_ms": utterance.duration_ms,
            "first_sequence": utterance.first_sequence,
            "last_sequence": utterance.last_sequence,
            "pid": os.getpid(), "thread": threading.current_thread().name,
        }
        try:
            self._gate.admit()
        except SttAdmissionBlocked as exc:
            self._observe("STT_REQUEST_SKIPPED", fields, reason=exc.reason, retry_after_s=exc.remaining_s)
            raise WakeTranscriptionError(str(exc)) from exc
        cooldown_s = None
        try:
            return self._request(utterance, fields)
        except urllib.error.HTTPError as exc:
            if exc.code == 429:
                cooldown_s = self._gate.retry_after(exc.headers.get("Retry-After") if exc.headers else None)
            self._observe("STT_REQUEST_FAILED", fields, http_status=exc.code, retry_after_s=cooldown_s)
            exc.close()
            raise WakeTranscriptionError(f"Groq STT HTTP {exc.code}" +
                                         (f"; retry in {cooldown_s:.3f}s" if cooldown_s is not None else "")) from exc
        except Exception as exc:
            self._observe("STT_REQUEST_FAILED", fields, reason=type(exc).__name__)
            if isinstance(exc, WakeTranscriptionError):
                raise
            raise WakeTranscriptionError(f"Groq STT request failed: {type(exc).__name__}") from exc
        finally:
            self._gate.finish(cooldown_s=cooldown_s)

    def _observe(self, event, fields, **extra):
        try:
            self._observer(event, {**fields, **extra, "monotonic_ns": time.monotonic_ns()})
        except Exception:
            pass

    def _request(self, utterance, fields) -> str:
        wav_bytes = self._wav_bytes(utterance)
        boundary = "----r2b4wake" + uuid.uuid4().hex
        body = self._multipart_body(boundary, wav_bytes)
        request = urllib.request.Request(
            self._config.endpoint,
            data=body,
            method="POST",
            headers={
                "Authorization": f"Bearer {self._api_key}",
                "Content-Type": f"multipart/form-data; boundary={boundary}",
                "Accept": "application/json",
                "User-Agent": "r2b4-wake/1",
            },
        )
        self._observe("STT_REQUEST_STARTED", fields)
        response = self._urlopen(request, timeout=self._config.timeout_s)
        try:
            payload = response.read()  # type: ignore[attr-defined]
        finally:
            close = getattr(response, "close", None)
            if callable(close):
                close()
        try:
            decoded = json.loads(payload.decode("utf-8"))
            text = decoded["text"]
        except (UnicodeError, json.JSONDecodeError, KeyError, TypeError) as exc:
            raise WakeTranscriptionError("Groq STT returned an invalid response") from exc
        if not isinstance(text, str):
            raise WakeTranscriptionError("Groq STT response text is not a string")
        self._observe("STT_REQUEST_SUCCEEDED", fields, text_length=len(text.strip()))
        return text.strip()

    def _multipart_body(self, boundary: str, wav_bytes: bytes) -> bytes:
        fields = (
            ("model", self._config.model),
            ("language", self._config.language),
            ("prompt", self._config.prompt),
            ("response_format", "json"),
            ("temperature", "0"),
        )
        chunks: list[bytes] = []
        marker = boundary.encode("ascii")
        for name, value in fields:
            chunks.extend(
                (
                    b"--" + marker + b"\r\n",
                    f'Content-Disposition: form-data; name="{name}"\r\n\r\n'.encode(
                        "utf-8"
                    ),
                    value.encode("utf-8") + b"\r\n",
                )
            )
        chunks.extend(
            (
                b"--" + marker + b"\r\n",
                b'Content-Disposition: form-data; name="file"; filename="wake.wav"\r\n',
                b"Content-Type: audio/wav\r\n\r\n",
                wav_bytes,
                b"\r\n--" + marker + b"--\r\n",
            )
        )
        return b"".join(chunks)

    def _wav_bytes(self, utterance: WakeUtterance) -> bytes:
        pcm = utterance.pcm
        if self._config.highpass_hz > 0.0:
            pcm = self._highpass_s16le(
                pcm,
                sample_rate_hz=utterance.sample_rate_hz,
                cutoff_hz=float(self._config.highpass_hz),
            )

        output = io.BytesIO()
        with wave.open(output, "wb") as wav:
            wav.setnchannels(1)
            wav.setsampwidth(2)
            wav.setframerate(utterance.sample_rate_hz)
            wav.writeframes(pcm)
        return output.getvalue()

    @staticmethod
    def _highpass_s16le(
        payload: bytes,
        *,
        sample_rate_hz: int,
        cutoff_hz: float,
    ) -> bytes:
        """Apply a bounded first-order high-pass to mono S16_LE PCM.

        This removes DC / very-low-frequency fan and chassis rumble before STT.
        It intentionally does not perform aggressive denoising or gain changes,
        because those can destroy speech cues when the live SNR is already low.
        """

        if len(payload) % 2:
            raise ValueError("S16_LE payload must have an even byte count")
        if sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if cutoff_hz <= 0.0:
            return payload
        nyquist = sample_rate_hz / 2.0
        if cutoff_hz >= nyquist:
            raise ValueError("highpass_hz must be below Nyquist frequency")

        samples = array.array("h")
        samples.frombytes(payload)
        if not samples:
            return payload

        dt = 1.0 / float(sample_rate_hz)
        rc = 1.0 / (2.0 * math.pi * cutoff_hz)
        alpha = rc / (rc + dt)

        previous_x = float(samples[0])
        previous_y = 0.0
        output = array.array("h")

        for sample in samples:
            x = float(sample)
            y = alpha * (previous_y + x - previous_x)
            previous_x = x
            previous_y = y
            value = int(round(y))
            if value > 32767:
                value = 32767
            elif value < -32768:
                value = -32768
            output.append(value)

        return output.tobytes()


__all__ = [
    "GroqWakeSttConfig",
    "GroqWakeTranscriber",
    "WakeTranscriptionError",
]
