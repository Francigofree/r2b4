"""Follow the person selected by the independent Following perception for a finite interval.

No historical person/location fact can substitute for a current detector track.
Target loss uses the canonical zero-motion hold and never starts room searching.
"""
from robot_skills.room_cruise import _run_timed_behavior, _validate_duration


async def run(robot, duration_s=300, max_v_mps=None, max_omega_rad_s=None,
              capture_mode=None, capture_hz=None, target_track_id=None):
    _validate_duration(duration_s)
    if target_track_id is not None and (not isinstance(target_track_id, str)
            or not target_track_id.startswith("person-") or len(target_track_id) > 256):
        raise ValueError("target_track_id must be a canonical person track")
    # Detector readiness is preparation. A cold camera/model must not consume
    # the requested following interval; the owning SDK session releases demand
    # on success, error or cancellation. No images enter the host/control path.
    async with robot.observe(object_kind="person", ready_timeout_s=15):
        return await _run_timed_behavior(robot, "follow_person", duration_s, max_v_mps,
                                         max_omega_rad_s, capture_mode, capture_hz,
                                         preferences={} if target_track_id is None else
                                         {"target_track_id": target_track_id})
