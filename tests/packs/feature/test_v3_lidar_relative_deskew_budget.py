"""Delayed relative-scan heading uses the measured scan's freshness budget."""

from dataclasses import replace
import queue
from types import SimpleNamespace

import pytest

from rig import resolved_config
from v3.adapters.native_lidar_port import NativeLidarPort, TimedPoseReference
from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan


START, MID, END = 2_000_000_000, 2_050_000_000, 2_100_000_000


def _relative_owner(input_budget_ns, result_budget_ns):
    scan = RplidarScan(7, END, START, END, MID, (
        RplidarPoint(0., 1., 15, END, START),
        RplidarPoint(90., 1., 15, END, MID),
        RplidarPoint(180., 1., 15, END, END),
    ), time_source="MEASUREMENT_MONOTONIC", timestamp_uncertainty_ns=0)
    state = SimpleNamespace(now=END+10_000_000, heading_ready=False,
                            midpoint_ready=True, heading_reads=0, advance_on_heading=False)
    budget = min(input_budget_ns, result_budget_ns)

    def heading(timestamp):
        state.heading_reads += 1
        if timestamp == MID and not state.midpoint_ready:
            return None
        if timestamp == END:
            if not state.heading_ready:
                return None
            if state.advance_on_heading:
                state.now = MID+budget+1
        return TimedPoseReference(timestamp, 0., 0., (timestamp-MID)/1e9,
                                  generation=1, heading_valid=True)

    class Driver:
        def start(self): return True
        def stop(self): pass
        def get_latest_scan(self): return scan
        def get_runtime_status(self): return {"connected": True}

    config = replace(resolved_config().lidar, global_backend="slam_toolbox",
                     maximum_input_age_ns=input_budget_ns,
                     maximum_result_age_ns=result_budget_ns)
    owner = NativeLidarPort(config, heading, driver=Driver(),
                            monotonic_ns=lambda: state.now)
    # The exact production pump with finite queues; no process or device starts.
    owner._input_queue, owner._result_queue = queue.Queue(1), queue.Queue(1)
    owner._running = True
    return owner, state, scan, budget


def test_revision_filtered_scan_read_skips_old_payload_but_unfiltered_health_stays_fresh(monkeypatch):
    owner, state, scan, _ = _relative_owner(150_000_000, 250_000_000)
    assert owner.get_raw_scan_snapshot(after_revision=0) is None
    owner.poll_once_for_test()
    first = owner.get_raw_scan_snapshot(after_revision=0)
    assert first.raw_scan_id == scan.revision and first.raw_scan is scan.points
    assert first.observed_monotonic_ns == state.now and first.health == "OK"
    with monkeypatch.context() as patch:
        def forbidden():
            pytest.fail("unchanged scan must not poll health or revalidate points")
        patch.setattr(owner._driver, "get_runtime_status", forbidden)
        patch.setattr(owner, "_checked_clock", forbidden)
        assert owner.get_raw_scan_snapshot(after_revision=first.raw_scan_id) is None
    owner._raw_snapshot = replace(owner._raw_snapshot, raw_scan_id=1)
    assert owner.get_raw_scan_snapshot(after_revision=first.raw_scan_id).raw_scan_id == 1
    owner._raw_snapshot = replace(owner._raw_snapshot, raw_scan_id=scan.revision)
    state.now += 1_000_000_000
    assert owner.get_raw_scan_snapshot(after_revision=first.raw_scan_id) is None
    stale = owner.get_raw_scan_snapshot()
    assert stale.health == "STALE" and stale.raw_scan is scan.points
    assert stale.measurement_monotonic_ns == first.measurement_monotonic_ns
    assert stale.observed_monotonic_ns == state.now
    owner._running = False
    assert owner.get_raw_scan_snapshot().health == "ERROR"


@pytest.mark.parametrize("input_budget,result_budget", (
    (150_000_000, 250_000_000), (250_000_000, 150_000_000),
))
def test_relative_heading_may_arrive_after_fixed_guard_until_inclusive_midpoint_budget(
        input_budget, result_budget):
    owner, state, scan, budget = _relative_owner(input_budget, result_budget)
    state.now = END+60_000_000
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_runtime_status()["last_matcher_reason"] == "HEADING_BRACKET_UNAVAILABLE"
    physical = owner.get_raw_scan_snapshot()
    assert physical.health == "OK" and physical.raw_scan is scan.points
    # The forward ray is one metre from the offset laser, so its clearance is
    # measured from the chassis front rather than the optical origin.
    assert physical.summary["minimum_clearance_m"] == pytest.approx(
        1. + owner.config.matcher.lidar_x_offset_m - owner.config.safety_body_bounds_m[1])

    state.now, state.heading_ready = MID+budget, True
    owner.poll_once_for_test()
    packet = owner._input_queue.get_nowait()
    assert packet["source_scan_revision"] == scan.revision
    assert packet["measurement_monotonic_ns"] == MID
    assert packet["pose_reference_monotonic_ns"] == MID
    assert packet["captured_monotonic_ns"] == END
    assert packet["global_matching_enabled"] is False
    assert len(packet["scan"]) == len(scan.points)
    assert packet["scan"][0]["angle"] != scan.points[0].angle_deg
    assert owner.get_raw_scan_snapshot().raw_scan is scan.points
    owner.poll_once_for_test()
    assert owner._input_queue.empty()


@pytest.mark.parametrize("heading_ready", (False, True))
@pytest.mark.parametrize("input_budget,result_budget", (
    (150_000_000, 250_000_000), (250_000_000, 150_000_000),
))
def test_relative_expired_measurement_cannot_reach_worker_even_with_new_heading(
        heading_ready, input_budget, result_budget):
    owner, state, scan, budget = _relative_owner(input_budget, result_budget)
    owner.poll_once_for_test()
    assert owner._input_queue.empty()

    state.now, state.heading_ready = MID+budget+1, heading_ready
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_runtime_status()["last_matcher_reason"] == "HEADING_BRACKET_TIMEOUT"
    assert owner.get_raw_scan_snapshot().raw_scan is scan.points
    assert owner.get_raw_scan_snapshot().health == "OK"

    state.heading_ready = True
    state.now += 1
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_relative_result() is None


def test_relative_measurement_expiring_while_heading_is_read_cannot_reach_worker():
    owner, state, _, budget = _relative_owner(150_000_000, 250_000_000)
    state.now, state.heading_ready = MID+budget, True
    state.advance_on_heading = True
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_runtime_status()["last_matcher_reason"] == "HEADING_BRACKET_TIMEOUT"


@pytest.mark.parametrize("expires", [False, True])
def test_new_physical_scan_cannot_starve_fresh_pending_relative_heading(expires):
    owner, state, scan, budget = _relative_owner(250_000_000, 250_000_000)
    latest = scan
    heading_until = END-1
    original_heading = owner._pose_provider
    owner._driver.get_latest_scan = lambda: latest
    owner._pose_provider = lambda ns: original_heading(ns) if ns <= heading_until else None
    state.heading_ready = True
    owner.poll_once_for_test()
    assert owner._input_queue.empty()

    # The next scan arrives before its own heading endpoint. The old scan
    # now has a complete bracket and is still within its original budget.
    step = 100_000_000
    latest = replace(scan, revision=scan.revision+1,
        captured_monotonic_ns=END+step, scan_start_monotonic_ns=START+step,
        scan_end_monotonic_ns=END+step, measurement_monotonic_ns=MID+step,
        points=tuple(replace(p, received_monotonic_ns=p.received_monotonic_ns+step,
            measurement_monotonic_ns=p.measurement_monotonic_ns+step) for p in scan.points))
    state.now = MID+budget+1 if expires else END+step+10_000_000
    heading_until = END-1 if expires else END
    owner.poll_once_for_test()
    if expires:
        assert owner._input_queue.empty()
        assert owner.get_runtime_status()["last_matcher_reason"] == "HEADING_BRACKET_TIMEOUT"
    else:
        packet = owner._input_queue.get_nowait()
        assert packet["source_scan_revision"] == scan.revision
        assert packet["measurement_monotonic_ns"] == MID
        assert packet["captured_monotonic_ns"] == END
    # Relative work cannot replace the newest physical safety measurement.
    physical = owner.get_raw_scan_snapshot()
    assert physical.raw_scan_id == latest.revision
    assert physical.raw_scan is latest.points and physical.health == "OK"

    heading_until = END+step
    state.now += 10_000_000
    owner.poll_once_for_test()
    assert owner._input_queue.get_nowait()["source_scan_revision"] == latest.revision
    owner.poll_once_for_test()
    assert owner._input_queue.empty()


@pytest.mark.parametrize("input_budget,result_budget", (
    (150_000_000, 250_000_000), (250_000_000, 150_000_000),
))
def test_relative_missing_midpoint_reference_expires_without_retrying_consumed_scan(
        input_budget, result_budget):
    owner, state, scan, budget = _relative_owner(input_budget, result_budget)
    state.midpoint_ready = False
    state.now = MID+budget
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_runtime_status()["last_matcher_reason"] == "POSE_REFERENCE_UNAVAILABLE"
    assert owner.get_raw_scan_snapshot().raw_scan is scan.points
    assert owner.get_raw_scan_snapshot().health == "OK"

    state.now += 1
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert owner.get_runtime_status()["last_matcher_reason"] == "HEADING_BRACKET_TIMEOUT"
    reads_after_expiry = state.heading_reads
    state.midpoint_ready = state.heading_ready = True
    state.now += 1
    owner.poll_once_for_test()
    assert owner._input_queue.empty()
    assert state.heading_reads == reads_after_expiry
    assert owner.get_raw_scan_snapshot().raw_scan is scan.points
