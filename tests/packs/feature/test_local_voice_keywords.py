"""Motor-free native keyword checks, including negative synthetic speech."""

import io
import math
import shutil
import subprocess
import wave

import pytest

from r2b4_voice.local_keywords import LocalKeywordRecognizer
from r2b4_voice.wake_core import WakeUtterance


@pytest.mark.parametrize("keyword,language,text,expected", [
    ("stop", "en-us", "stop", True),
    ("stop", "hu", "állj meg", True),
    ("robot", "en-us", "robot", True),
    ("stop", "en-us", "hello, how are you today?", False),
    ("stop", "hu", "Figyelek. Indulok a szobába.", False),
    ("robot", "hu", "A személye a személye.", False),
])
def test_native_keyword_search_without_audio_device(keyword, language, text, expected):
    pytest.importorskip("pocketsphinx")
    if not shutil.which("espeak-ng"):
        pytest.skip("offline test speech generator unavailable")
    import numpy as np
    from scipy.signal import resample_poly
    output = subprocess.run(["espeak-ng", "--stdout", "-v", language, "-s", "135", text],
                            capture_output=True, check=True, timeout=5).stdout
    with wave.open(io.BytesIO(output), "rb") as stream:
        samples = np.frombuffer(stream.readframes(stream.getnframes()), dtype="<i2")
        rate = stream.getframerate()
    factor = math.gcd(rate, 48000)
    pcm = resample_poly(samples.astype(float), 48000 // factor, rate // factor).astype("<i2").tobytes()
    pcm += bytes(48000)
    utterance = WakeUtterance(1, 1, 1, 2, 48000, len(pcm) // 2, pcm)
    recognizer = LocalKeywordRecognizer(keyword)
    assert bool(recognizer.transcribe(utterance)) is expected
    # A prior hit cannot remain pending in the next lane/session.
    silence = WakeUtterance(2, 2, 3, 4, 48000, 48000, bytes(96000))
    assert recognizer.transcribe(silence) == ""
