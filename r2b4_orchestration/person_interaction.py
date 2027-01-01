"""Stateless HRI qualification; tracking, identity and execution retain their owners."""
import math
import re
import unicodedata

from .person_identity import _context, _fresh_tracks, _source_values, qualified_track_reference


def reference(track_id, state, now):
    context, stamp, _, tracks = _context(state, now)
    if track_id not in _fresh_tracks(tracks, stamp, now, 350_000_000, context[0]):
        raise ValueError("PERSON_SELECTED_TRACK_STALE_OR_UNAVAILABLE")
    return {"target_track_id": track_id, **_source_values(context)}


def view(target, state, now):
    track = qualified_track_reference(target, state, now=now)
    pose = state.get("robot_pose") or {}
    stamp = pose.get("measurement_ns")
    if (track is None or type(stamp) is not int or not 0 <= now-stamp < 350_000_000
            or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
                   for k in ("x_m", "y_m", "yaw_rad"))):
        return None
    dx, dy = track["x_m"]-pose["x_m"], track["y_m"]-pose["y_m"]
    angle = math.atan2(dy, dx)-pose["yaw_rad"]
    return {"distance_m": math.hypot(dx, dy),
            "heading_error_rad": math.atan2(math.sin(angle), math.cos(angle)),
            "person_measurement_ns": track["measurement_monotonic_ns"], "pose_time_ns": stamp,
            "x_m": track["x_m"], "y_m": track["y_m"]}


def at_conversation_distance(result):
    return bool(result and 1.0 <= result["distance_m"] <= 1.3
                and abs(result["heading_error_rad"]) <= .30)


def folded(text):
    return "".join(c for c in unicodedata.normalize("NFD", text.casefold())
                   if unicodedata.category(c) != "Mn")


COLORS = {"red": "piros", "blue": "kék", "green": "zöld", "yellow": "sárga",
          "black": "fekete", "white": "fehér", "gray": "szürke", "purple": "lila",
          "orange": "narancssárga", "brown": "barna"}


def name_reply(text, *, multiple=False, clothing=None):
    """Accept only a short explicit name; never treat an arbitrary ASR sentence as one.

    With several people a matching self-description is required. This is a
    human declaration, not acoustic speaker identification or face recognition.
    """
    normalized = folded(text)
    if re.search(r"\b(nem|ne|hagyj|kesobb|no|leave|later)\b", normalized):
        return {"status": "DECLINED"}
    match = re.fullmatch(r"\s*(?:szia[,.!]?\s*)?(?:az en nevem|a nevem|engem)\s+"
                         r"([\wÁÉÍÓÖŐÚÜŰáéíóöőúüű -]{2,64}?)"
                         r"(?:\s+(?:vagyok|hivnak))?[,.!]?\s*", text, re.IGNORECASE)
    if not match:
        match = re.fullmatch(r"\s*([\wÁÉÍÓÖŐÚÜŰáéíóöőúüű-]{2,32}(?:\s+[\wÁÉÍÓÖŐÚÜŰáéíóöőúüű-]{2,32})?)"
                             r"\s+vagyok[.!]?\s*", text, re.IGNORECASE)
    # A self-description can follow the name in a separate clause.
    if not match and multiple:
        first = re.split(r"[,.;]", text, maxsplit=1)[0]
        parsed = name_reply(first)
        if parsed.get("name"):
            expected = COLORS.get(clothing)
            if expected and re.search(r"\b"+folded(expected)+r"\b", normalized):
                return {**parsed, "attribution": "HUMAN_SELF_DESCRIPTION"}
    if not match:
        return {"status": "UNCLEAR"}
    name = match[1].strip()
    if (any(c.isdigit() or c == "_" for c in name) or len(name.split()) > 3
            or folded(name) in {"nem tudom", "valaki", "robot", "r2b4"}):
        return {"status": "UNCLEAR"}
    if multiple:
        return {"status": "SPEAKER_UNCERTAIN"}
    return {"status": "NAMED", "name": name, "attribution": "ADDRESSED_SINGLE_PERSON"}
