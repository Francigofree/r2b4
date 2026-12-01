"""Sensor interruption can retain a mission, never its old motion authority."""
import pytest

from v3.nav2_navigation_bridge import NavigationSensorHold


@pytest.mark.parametrize("missing", ("scan", "odom", "tf", "heartbeat", "cancel", "fresh"))
def test_sensor_hold_needs_post_barrier_sources_and_completed_cancellation(missing):
    hold = NavigationSensorHold()
    hold.begin(1_000_000_000)
    sensors, heartbeat = [1_100_000_000] * 3, 1_100_000_000
    if missing in ("scan", "odom", "tf"):
        sensors[("scan", "odom", "tf").index(missing)] = hold.barrier_ns
    elif missing == "heartbeat":
        heartbeat = hold.barrier_ns
    hold.revalidate(1_200_000_000, heartbeat, sensors,
        fresh=missing != "fresh", action_pending=missing == "cancel")
    assert hold.active and hold.resumes == 0
    hold.revalidate(1_300_000_000, 1_300_000_000, [1_300_000_000] * 3,
        fresh=True, action_pending=False)
    assert not hold.active and hold.resumes == 1 and hold.episodes == 1


def test_sensor_hold_budget_survives_fresh_heartbeats_and_exhaustion_is_terminal():
    hold = NavigationSensorHold()
    for episode in range(1, 5):
        now = episode * 1_000_000_000
        hold.begin(now)
        for _ in range(30):
            hold.begin(now + 1)  # Repeated stale turns consume one episode.
        assert hold.episodes == episode
        hold.revalidate(now + 10, now + 5, [now + 5] * 3,
            fresh=True, action_pending=False)
        assert hold.exhausted == (episode == 4)
    assert hold.active and hold.resumes == 3


def test_sensor_hold_deadline_is_not_renewed_by_new_packets():
    hold = NavigationSensorHold()
    hold.begin(1_000_000_000)
    for now in range(2_000_000_000, 4_000_000_001, 100_000_000):
        hold.revalidate(now, now, [now] * 3, fresh=True, action_pending=True)
    assert hold.active and hold.exhausted and hold.deadline_ns == 4_000_000_000
    hold.revalidate(4_000_000_001, 4_000_000_001, [4_000_000_001] * 3,
        fresh=True, action_pending=False)
    assert hold.exhausted and hold.resumes == 0
