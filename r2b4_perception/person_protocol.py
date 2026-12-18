"""Small person-state operations on the existing Following service endpoint."""
from __future__ import annotations

MAX_PERSON_PACKET_BYTES = 4096
PERSON_CONSUMER_TTL_NS = 3_000_000_000
PERSON_OPERATIONS = frozenset({"PERSON_ACQUIRE", "PERSON_RELEASE", "PERSON_SNAPSHOT"})


def compact_person_snapshot(owner, now_ns):
    state = owner.snapshot()
    return {"schema": "R2B4_PERSON_STATE_V1", "observed_monotonic_ns": now_ns,
        **{key: state.get(key) for key in ("running", "error", "frame_id", "tracker_generation",
            "vision_generation", "odometry_epoch", "robot_pose", "tracks")}}


class PersonConsumers:
    """Bounded renewable demand; a renewal never updates measurement expiry."""
    def __init__(self, owner):
        self.owner, self.leases = owner, {}

    def request(self, packet, now_ns):
        operation, consumer = packet.get("operation"), packet.get("consumer")
        if (operation not in PERSON_OPERATIONS or not isinstance(consumer, str)
                or not 1 <= len(consumer) <= 128):
            raise ValueError("invalid person consumer request")
        if operation == "PERSON_RELEASE":
            self.leases.pop(consumer, None)
            self.owner.release(consumer)
        else:
            if operation == "PERSON_ACQUIRE":
                if consumer not in self.leases and len(self.leases) >= 15:
                    raise ValueError("person consumers exceeded bound")
                self.owner.acquire(consumer)
                self.owner.recover(now_ns)
                self.leases[consumer] = now_ns+PERSON_CONSUMER_TTL_NS
            elif consumer not in self.leases:
                raise ValueError("person consumer is not acquired")
        return compact_person_snapshot(self.owner, now_ns)

    def expire(self, now_ns):
        for consumer, expiry in tuple(self.leases.items()):
            if now_ns >= expiry:
                self.leases.pop(consumer)
                self.owner.release(consumer)
