"""Unknown-place recovery cannot promote stale/ambiguous poses or resume tasks."""
import asyncio

import pytest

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


@pytest.mark.parametrize('interruption', ['none', 'stop_before', 'stop_during', 'replacement', 'shutdown_failure'])
def test_relocation_recovery_revokes_old_work_and_respects_stop(tmp_path, interruption):
    from test_robot_skill_sdk import eventually, finished, robot_service
    from test_skill_runtime_lifecycle import RuntimeOwner

    async def scenario():
        async with robot_service(tmp_path, backend_factory=RuntimeOwner) as (owner, backend, sdk):
            backend.runtime_pid = 123
            await sdk.skill.create('old_motion', '''import asyncio
async def run(robot):
    await robot.call("v3.command.explore")
    while True:
        await asyncio.sleep(.01)
''')
            started = await sdk.skill.run('old_motion')
            await eventually(lambda: backend.active)
            generation = owner._generation
            owner._localization_recovery = dict(state='STOPPING', reason='SCAN_MAP_MISMATCH', runtime_pid=123)
            if interruption == 'stop_before':
                await sdk.stop()
            elif interruption == 'stop_during':
                backend.before_shutdown = lambda: owner.revoke('USER_STOP')
            elif interruption == 'replacement':
                backend.runtime_pid = 456
            elif interruption == 'shutdown_failure':
                backend.fail_shutdown = True
            await asyncio.to_thread(owner._recover_relocation, 123, generation, 'SCAN_MAP_MISMATCH')
            assert backend.runtime_starts == (1 if interruption == 'none' else 0)
            if interruption == 'replacement':
                assert backend.runtime_pid == 456 and backend.runtime_stops == 0
                assert owner._localization_recovery['state'] == 'SUPERSEDED'
                return
            terminal = await finished(owner, sdk, started['run_id'])
            assert terminal['state'] == 'CANCELLED'
            assert not backend.active
            assert len(backend.calls) == 1  # the old command is never submitted again
            if interruption == 'none':
                assert backend.operations.index('STOP') < backend.operations.index('RUNTIME_STOP')
                assert owner._localization_recovery['state'] == 'GLOBAL_SEARCH'
            elif interruption == 'shutdown_failure':
                assert owner._localization_recovery['state'] == 'FAILED'
            else:
                assert owner._localization_recovery['state'] == 'CANCELLED'
    asyncio.run(scenario())
