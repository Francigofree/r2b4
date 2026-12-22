"""Unknown-place recovery cannot promote stale/ambiguous poses or resume tasks."""
from copy import deepcopy
from types import SimpleNamespace

from r2b4_hardware.global_relocalization import CandidateGate, NativeGlobalRelocalizer
from r2b4_orchestration.localization_recovery import RelocationTrigger


def test_global_candidate_needs_fresh_distinct_stable_scan_geometry():
    start = 10_000_000_000
    gate = CandidateGate(start)
    pose, covariance = (1., 2., .3), (.01, .01, .01)
    alignment = dict(known=60, ratio=.8)
    assert not gate.observe(start-1, start, pose, covariance, alignment)
    assert not gate.observe(start, start+600_000_000, pose, covariance, alignment)
    assert not gate.observe(start, start, pose, covariance, alignment)
    assert not gate.observe(start, start+3_000_000_000, pose, covariance, alignment)
    # Wide/multimodal posterior and bad geometry cannot accumulate confidence.
    for i in range(1, 5):
        now = start+i*1_000_000_000
        assert not gate.observe(now, now, pose, (4., .01, .01), alignment)
    for i in range(5, 9):
        now = start+i*1_000_000_000
        assert not gate.observe(now, now, pose, covariance, dict(known=60, ratio=.1))
    for i in range(9, 12):
        now = start+i*1_000_000_000
        ready = gate.observe(now, now+100_000_000, pose, covariance, alignment)
        assert ready is (i == 11)
    assert gate.candidate == pose


def test_hint_itself_and_preseed_slam_cannot_qualify_localization():
    # Exercise the actual handoff admission without spawning ROS processes.
    owner = NativeGlobalRelocalizer.__new__(NativeGlobalRelocalizer)
    owner.stage, owner.seed, owner.seeded_ns = 'VERIFYING_SLAM', (1., 2., .3), 10_000_000_000
    owner.confirmations, owner.confirmed_ns, owner.children = 0, None, []
    owner.logs, owner.stop_deadline_ns = [], None
    assert not owner.admit_slam((1., 2., .3), owner.seeded_ns-1)
    assert not owner.admit_slam((8., 2., .3), owner.seeded_ns+1)
    assert not owner.admit_slam((1., 2., .3), owner.seeded_ns+100_000_000)
    assert not owner.admit_slam((1., 2., .3), owner.seeded_ns+350_000_000)
    assert owner.admit_slam((1., 2., .3), owner.seeded_ns+700_000_000)
    assert owner.stage == 'READY'


def sample(scan, *, slip=False, fresh=True):
    return dict(estimate=dict(localization_quality=dict(relative_interval_end_ns=scan,
        encoder_age_ns=0 if fresh else 1_000_000_000, imu_age_ns=0, lidar_age_ns=0,
        slip_suspected=slip, pose_discontinuity=False)))


def slam(stage='READY', *, moved=False, start=1):
    return dict(bridge=dict(global_localization=dict(enabled=True, state=stage,
        relocation_required=moved, started_ns=start)))


def test_automatic_recovery_is_latched_to_a_localized_source_epoch():
    trigger = RelocationTrigger()
    assert trigger.observe(sample(1, slip=True), 123, slam('SEARCHING')) is None
    assert trigger.observe(sample(2), 123, slam()) is None
    assert trigger.observe(sample(3, slip=True, fresh=False), 123, slam()) is None
    assert trigger.observe(sample(4, slip=True), 123, slam()) is None
    assert trigger.observe(sample(4, slip=True), 123, slam()) is None
    assert trigger.observe(sample(1_100_000_004, slip=True), 123, slam()) == 'LOCAL_MOTION_INCONSISTENT'
    assert trigger.observe(sample(2_200_000_004, slip=True), 123, slam()) is None
    # A new current session may detect a new real displacement; the old task
    # identity is never part of recovery, only the runtime/geometry epoch.
    assert trigger.observe(sample(1), 456, slam(start=2)) is None
    assert trigger.observe(sample(2), 456, slam('RELOCATION_REQUIRED', moved=True, start=2)) == 'SCAN_MAP_MISMATCH'
