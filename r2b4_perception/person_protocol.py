"""Small person-state operations on the existing Following service endpoint."""
from __future__ import annotations

MAX_PERSON_PACKET_BYTES = 4096
PERSON_CONSUMER_TTL_NS = 3_000_000_000
PERSON_OPERATIONS = frozenset(f"{kind}_{action}" for kind in ("PERSON", "OBJECT")
    for action in ("ACQUIRE", "RELEASE", "SNAPSHOT"))


def compact_person_snapshot(owner, now_ns, *, objects=False, label=None):
    state = owner.snapshot()
    if objects:
        tracks = state.get("objects", [])
        if label is not None:
            if not isinstance(label, str) or not 0 < len(label) <= 64:
                raise ValueError("invalid object label filter")
            tracks = [t for t in tracks if t["label"] == label]
        return {"schema": "R2B4_OBJECT_STATE_V1", "observed_monotonic_ns": now_ns,
            "box_coordinates": "odom_bearing_rad,image_y_normalized",
            **{key: state.get(key) for key in ("running", "error", "frame_id",
                "tracker_generation", "vision_generation", "odometry_epoch", "robot_pose", "processed_image")},
            "tracks": state.get("tracks", [])[:4],
            "objects": tracks[:4], "truncated": len(tracks)>4}
    return {"schema": "R2B4_PERSON_STATE_V1", "observed_monotonic_ns": now_ns,
        **{key: state.get(key) for key in ("running", "error", "frame_id", "tracker_generation",
            "vision_generation", "odometry_epoch", "robot_pose", "tracks", "processed_image")}}


class PersonConsumers:
    """Bounded renewable demand; a renewal never updates measurement expiry."""
    def __init__(self, owner):
        self.owner, self.leases = owner, {}

    def request(self, packet, now_ns):
        operation, consumer = packet.get("operation"), packet.get("consumer")
        if (operation not in PERSON_OPERATIONS or not isinstance(consumer, str)
                or not 1 <= len(consumer) <= 128):
            raise ValueError("invalid person consumer request")
        label = packet.get("label")
        if label is not None and (not isinstance(label, str) or not 0 < len(label) <= 64):
            raise ValueError("invalid object label filter")
        action = operation.rsplit("_", 1)[-1]
        if action == "RELEASE":
            self.leases.pop(consumer, None)
            self.owner.release(consumer)
        else:
            if action == "ACQUIRE":
                if consumer not in self.leases and len(self.leases) >= 15:
                    raise ValueError("person consumers exceeded bound")
                self.owner.acquire(consumer)
                self.owner.recover(now_ns)
                self.leases[consumer] = now_ns+PERSON_CONSUMER_TTL_NS
            elif consumer not in self.leases:
                raise ValueError("person consumer is not acquired")
        return compact_person_snapshot(self.owner, now_ns, objects=operation.startswith("OBJECT_"),
            label=packet.get("label"))

    def expire(self, now_ns):
        for consumer, expiry in tuple(self.leases.items()):
            if now_ns >= expiry:
                self.leases.pop(consumer)
                self.owner.release(consumer)
