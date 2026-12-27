"""Conservative text-level feedback guards, above the acoustic capture gate."""

from collections import deque
from difflib import SequenceMatcher
import re
import unicodedata


def normalized_words(text: str) -> tuple[str, ...]:
    text = unicodedata.normalize("NFKD", text.casefold())
    return tuple(re.findall(r"[^\W_]+", "".join(c for c in text if not unicodedata.combining(c))))


class VoiceInputGuard:
    def __init__(self):
        self._spoken = deque(maxlen=8)

    def spoken(self, text: str, now_ns: int) -> None:
        self._spoken.append((normalized_words(text), now_ns))

    def rejection(self, text: str, now_ns: int) -> str | None:
        words = normalized_words(text)
        compact = " ".join(words)
        if sum(map(len, words)) < 2 and not compact.isdecimal():
            return "NO_LANGUAGE_CONTENT"
        if len(words) >= 4:
            for size in range(1, len(words) // 2 + 1):
                if len(words) % size == 0 and words == words[:size] * (len(words) // size):
                    return "REPEATED_PHRASE"
        for spoken, stamp in self._spoken:
            if not 0 <= now_ns - stamp <= 15_000_000_000:
                continue
            own = " ".join(spoken)
            if len(compact) >= 2 and compact == own:
                return "RECENT_ROBOT_SPEECH"
            if min(len(compact), len(own)) >= 12 and (
                (compact in own and len(compact) >= .6 * len(own))
                or SequenceMatcher(None, compact, own).ratio() >= .88
            ):
                return "RECENT_ROBOT_SPEECH"
        return None
