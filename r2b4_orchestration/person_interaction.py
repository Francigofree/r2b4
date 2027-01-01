"""Stateless HRI qualification; tracking, identity and execution retain their owners."""
import math
import re
import unicodedata

from .person_identity import _context, _fresh_tracks, _source_values, qualified_track_reference

# The active shared perception owner marks an observed camera/LiDAR result
# usable for 500 ms. Predictions retain identity longer but cannot pass here.
HRI_OBSERVATION_MAX_AGE_NS = 500_000_000


def reference(track_id, state, now):
    context, stamp, _, tracks = _context(state, now)
    if track_id not in _fresh_tracks(tracks, stamp, now, HRI_OBSERVATION_MAX_AGE_NS, context[0],
            observation_max_age_ns=HRI_OBSERVATION_MAX_AGE_NS):
        raise ValueError("PERSON_SELECTED_TRACK_STALE_OR_UNAVAILABLE")
    return {"target_track_id": track_id, **_source_values(context)}


def view(target, state, now):
    track = qualified_track_reference(target, state, now=now, observation_max_age_ns=HRI_OBSERVATION_MAX_AGE_NS)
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


def retained_target(target, state, now):
    """Existing track continuity during a brief camera gap, never an admission.

    The native tracker may retain a prediction for two seconds. A previously
    admitted fixed approach uses at most one second; it cannot start another
    goal, change its target or prove arrival from this result.
    """
    try:
        context, _, _, tracks = _context(state, now)
    except ValueError:
        return None
    if any(target.get(k) != v for k,v in _source_values(context).items()):
        return None
    matching = [t for t in tracks if t.get("track_id") == target.get("target_track_id")]
    if len(matching) != 1:
        return None
    track = matching[0]
    measured, until = track.get("measurement_monotonic_ns"), track.get("prediction_valid_until_ns")
    if (track.get("estimate_status") not in {"OBSERVED", "PREDICTED"}
            or type(measured) is not int or not 0 <= now-measured < 1_000_000_000
            or type(until) is not int or not now < until <= measured+2_000_000_000
            or type(track.get("confidence")) not in (int,float) or not .2 <= track["confidence"] <= 1
            or any(type(track.get(k)) not in (int,float) or not math.isfinite(track[k]) for k in ("x_m","y_m"))):
        return None
    return track


def at_conversation_distance(result):
    return bool(result and 1.0 <= result["distance_m"] <= 1.3
                and abs(result["heading_error_rad"]) <= .30)


def same_person_source(current, previous):
    return all(current.get(k) == previous.get(k) for k in (
        "tracker_generation", "vision_generation", "odometry_bridge_generation",
        "odometry_source_session_id", "odometry_source_pid", "odometry_generation"))


def conversation_present(target, state, now):
    current = view(target, state, now)
    return (at_conversation_distance(current) if current is not None
            else retained_target(target, state, now) is not None)


def completed_turn_outcome(target, state, status, turn, now):
    from v3.resident_status import stop_is_acknowledged
    qualified = (turn.get("continuous") is True and turn.get("microphone_released") is True
        and turn.get("question_played") is True and stop_is_acknowledged(status)
        and at_conversation_distance(view(target, state, now)))
    return ({"HEARD": "ANSWERED", "TIMEOUT": "SILENCE"}.get(turn.get("status"), "AUDIO_UNCONFIRMED")
            if qualified else "UNCONFIRMED")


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


def fresh_people(life, now):
    env = life.get("environment") or {}
    stamp = env.get("observed_monotonic_ns")
    if (env.get("state") != "OBSERVING" or type(stamp) is not int
            or not 0 <= now-stamp < 500_000_000):
        return []
    maximum_age = env.get("person_max_age_ns", 500_000_000 if life.get("mode") == "home" else 350_000_000)
    return [p for p in env.get("people", ()) if type(p.get("measurement_time_ns")) is int
            and 0 <= now-p["measurement_time_ns"] < maximum_age
            and now < p.get("expires_ns", 0)]


def scene_people(state, now, *, home=False):
    environment = {}
    from .person_identity import _context, _fresh_tracks, _source_values
    try:
        context, measured, _, tracks = _context(dict(state, schema="R2B4_PERSON_STATE_V1"), now)
        maximum_age = 500_000_000 if home else 350_000_000
        people = _fresh_tracks(tracks, measured, now, maximum_age, context[0],
                               observation_max_age_ns=maximum_age)
        environment["people"] = [{"track_id": track["track_id"],
            "measurement_time_ns": track["measurement_monotonic_ns"],
            "expires_ns": track["prediction_valid_until_ns"], **_source_values(context),
            **({**{k: obj.get(k) for obj in state.get("objects", ()) if obj.get("object_id") == track["track_id"]
               for k in ("clothing_color",)},
               "x_m": track["x_m"], "y_m": track["y_m"]} if home else {})}
            for track in people.values()]
    except ValueError:
        environment["people"] = []
    return environment["people"]


def scene_evidence(state, now, *, detailed=False):
    """HRI owns camera freshness and the scene's qualified people projection."""
    people = scene_people(state, now, home=detailed)
    return {"people": people, "person_max_age_ns": HRI_OBSERVATION_MAX_AGE_NS if detailed else 350_000_000,
            "person_count": (state.get("processed_image") or {}).get("person_count", len(people))}


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
