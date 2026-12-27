"""Local PocketSphinx keyword spotting; no microphone, network or motor owner.

The bundled acoustic model is US English. Hungarian STOP pronunciations below
are aliases, not a claim of measured Hungarian recognition accuracy.
"""

from __future__ import annotations

from pathlib import Path

from .wake_core import EnergyUtteranceBuilder, WakeUtterance


class LocalKeywordRecognizer:
    def __init__(self, keyword: str = "stop", *, decoder_factory=None) -> None:
        self.keyword = keyword.strip().casefold()
        if not self.keyword or len(self.keyword.split()) != 1:
            raise ValueError("local keyword must be one token")
        self._factory = decoder_factory
        self._decoder = None
        self._sequence = 0
        self._samples = 0

    def prepare(self) -> None:
        if self._decoder is not None:
            return
        factory = self._factory
        if factory is None:
            try:
                from pocketsphinx import Decoder
            except ImportError as exc:
                raise RuntimeError("LOCAL_KEYWORDS_UNAVAILABLE: install pocketsphinx from requirements.txt") from exc
            factory = Decoder
        # PocketSphinx's front end accepts native 48 kHz PCM. No HAL resampling
        # or additional audio-device owner is necessary.
        decoder = factory(lm=None, samprate=48000, loglevel="ERROR", kws_threshold=1e-12)
        if self.keyword == "stop":
            if not decoder.lookup_word("allj"):
                decoder.add_word("allj", "AA Y", False)
            if not decoder.lookup_word("meg"):
                decoder.add_word("meg", "M EH G", False)
            decoder.add_kws("local", str(Path(__file__).with_name("assets") / "stop_keywords.list"))
        else:
            if self.keyword == "alba" and not decoder.lookup_word("alba"):
                decoder.add_word("alba", "AA L B AH", False)
            decoder.add_keyphrase("local", self.keyword)
        decoder.activate_search("local")
        decoder.start_utt()
        self._decoder = decoder

    def reset(self) -> None:
        if self._decoder is not None:
            self._decoder.end_utt()
            self._decoder.start_utt()
        self._sequence = 0
        self._samples = 0

    def feed(self, frame) -> str | None:
        EnergyUtteranceBuilder._validate_frame(frame)
        if frame.sample_rate_hz != 48000:
            raise ValueError("local keywords require native 48 kHz PCM")
        if self._sequence and frame.sequence <= self._sequence:
            self.reset()
            return None
        if self._sequence and frame.sequence != self._sequence + 1:
            self.reset()
        self._sequence = frame.sequence
        self.prepare()
        result = self._decode(frame.pcm)
        return result

    def _decode(self, pcm: bytes) -> str | None:
        self._decoder.process_raw(pcm, False, False)
        self._samples += len(pcm) // 2
        hypothesis = self._decoder.hyp()
        if hypothesis is not None and hypothesis.hypstr.strip():
            text = hypothesis.hypstr.strip()
            self.reset()
            return text
        # Bound decoder history even in continuous room noise / long TTS.
        if self._samples >= 48000 * 5:
            self.reset()
        return None

    def transcribe(self, utterance: WakeUtterance) -> str:
        if utterance.sample_rate_hz != 48000:
            raise ValueError("local keywords require native 48 kHz PCM")
        self.prepare()
        self.reset()
        try:
            for offset in range(0, len(utterance.pcm), 1920):
                text = self._decode(utterance.pcm[offset:offset + 1920])
                if text:
                    return text
            return ""
        finally:
            self.reset()
