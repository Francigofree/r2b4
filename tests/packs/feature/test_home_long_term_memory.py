"""H1-M: durable semantic recall, dated history and canonical re-recognition."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys

import pytest

from robot_skills.home_life import choose_home_object
from r2b4_orchestration.spatial_service import spatial_opportunities
from r2b4_orchestration.spatial_service import SpatialQuery
from r2b4_orchestration.world_model import PublicWorldModel, ValidityScope, WorldQuery, WorldQueryResult
from r2b4_orchestration.world_memory import WorldMemoryArchive
from tests.packs.feature.test_persistent_map_memory import Clock, MAP, REVISION, FRAME, localized_status
from tests.packs.feature.test_object_memory import objects, ingest
from r2b4_orchestration.robot_runtime import PublicRobotRuntime

ROOT = Path(__file__).resolve().parents[3]
WALL = 1_798_675_200_000_000_000  # 2026-12-31T00:00:00Z


class QuietInterface:
    def stop(self):
        pass


def owner_at(root, clock, epoch):
    return PublicRobotRuntime(QuietInterface(), root=root, clock_ns=clock,
        world=PublicWorldModel(clock_ns=clock, clock_epoch=epoch, wall_clock_ns=lambda: WALL+clock.now))


def locate(owner, clock, pid=123):
    status, slam = localized_status(clock, pid=pid)
    status['estimate']['localization_quality']['generation'] = 7
    slam['bridge']['generation'] = 7
    # Keep one real source epoch while the observation timestamps advance.
    slam['bridge']['bridge_generation'] = 1
    status['estimate']['map_to_odom'] = dict(frame_id=FRAME, x_m=1., y_m=2., yaw_rad=0.)
    owner.ingest_status(status, runtime_pid=pid, slam_status=slam)


def remember(owner, clock, rows, *, generation='tracker', pid=123):
    base = objects(clock)
    base['tracker_generation'] = generation
    base['odometry_epoch'].update(bridge_generation=1, source_pid=pid+1000)
    original = base['objects'][0]
    for _ in range(3):
        clock.now += 600_000_000
        locate(owner, clock, pid)
        state = deepcopy(base)
        state['observed_monotonic_ns'] = clock.now
        state['objects'] = []
        for track, x, y in rows:
            item = dict(original, object_id=track.split(':')[0]+':'+generation, position_odom_m=[x, y],
                image_measurement_ns=clock.now-50_000_000, range_measurement_ns=clock.now-50_000_000,
                range_scan_ns=clock.now-100_000_000, range_valid_until_ns=clock.now+250_000_000)
            state['objects'].append(item)
        ingest(owner, state)
    return state


def landmarks(owner):
    return {f.entity_id: f for f in owner.world.snapshot().facts.values() if f.domain == 'object_landmark'}


def test_unclean_process_exit_and_new_boot_recall_objects_places_events_and_home_choice(tmp_path):
    # The producer exits without runtime.close()/Python teardown, after the
    # advertised durable boundary. No old object, cache, thread or clock transfers.
    source = '''
import os, sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd()/'tests/packs/feature'))
from tests.packs.feature.test_home_long_term_memory import *
clock = Clock()
owner = owner_at(Path(sys.argv[1]), clock, 'boot-a')
remember(owner, clock, [('chair-a:tracker', 2., 0.), ('chair-b:tracker', 3., 0.)])
owner.execute('spatial.teach_place', dict(entity_id='room:kitchen', name='Kitchen', request_id='teach-1'))
owner.world.observe('task:one', 'result', {'status':'COMPLETED'}, domain='task_outcome',
    measurement_time_ns=clock.now, confidence=1, source='test')
assert owner.execute('world.save', {})['durability'] == 'SAVED'
os._exit(0)
'''
    subprocess.run([sys.executable, '-c', source, str(tmp_path)], cwd=ROOT, check=True, timeout=15)
    clock = Clock()  # A reboot may have a smaller monotonic counter.
    restored = owner_at(tmp_path, clock, 'boot-b')
    old = landmarks(restored)
    assert len(old) == 2 and len({f.value['landmark_id'] for f in old.values()}) == 2
    assert all(f.observation.clock_epoch == 'boot-a' for f in old.values())
    assert not restored.spatial_query(SpatialQuery(require_current=True)).entities
    assert restored.world.read('room:kitchen', 'location').observation
    history = restored.query(WorldQuery(kind='memories', domain='task_outcome')).to_jsonable()
    assert history['memories'][0]['event']['observation']['value']['status'] == 'COMPLETED'
    assert history['memories'][0]['measurement_utc'].startswith('2026-12-31')
    assert history['memories'][0]['memory_view'] == 'HISTORICAL_EVENT'
    locate(restored, clock, pid=456)
    spatial = restored.spatial_query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
    memory = spatial_opportunities(spatial, restored.spatial.context_snapshot(), clock.now)
    life = dict(mode='home', memory_context=memory, environment={})
    first = choose_home_object(life, clock.now)
    assert first['target_evidence']['kind'] == 'last_known'
    identifier = first['target_evidence']['landmark_id']
    assert first['parameters']['entity_id'] == identifier
    assert restored.object_memory.visit_target(first['target_evidence']) is None
    # The second chair remains a separate autonomous objective, even same label.
    memory['home_attempts'] = [dict(target=identifier, landmark_id=identifier)]
    second = choose_home_object(life, clock.now)
    assert second['target_evidence']['landmark_id'] != identifier
    assert all(restored.world.read(key, 'location').observation == fact.observation for key, fact in old.items())
    # A new tracker in the new boot can confirm the original instance, through
    # the existing projection/association owners, without renewing old evidence.
    point = old[identifier].value
    remember(restored, clock, [('new-chair:new', point['x_m']-1, point['y_m']-2)], generation='new', pid=456)
    matched = restored.object_memory.visit_target(first['target_evidence'])
    assert matched['landmark_id'] == identifier and matched['track_id'] == 'new-chair:new'
    assert len(landmarks(restored)) == 2
    assert restored.world.read(identifier, 'location').observation.clock_epoch == 'boot-b'
    assert restored.execute('world.save', {})['durability'] == 'SAVED'
    # Repeated restore/import is idempotent and preserves original archive dates.
    count = len(restored.query(WorldQuery(kind='memories', domain='task_outcome')).memories)
    again = owner_at(tmp_path, clock, 'boot-c')
    assert again.execute('world.save', {})['durability'] == 'SAVED'
    assert len(again.query(WorldQuery(kind='memories', domain='task_outcome')).memories) == count


def test_two_close_chairs_movement_and_uncertain_new_track_do_not_merge_or_duplicate(tmp_path):
    clock = Clock()
    owner = owner_at(tmp_path, clock, 'boot-a')
    remember(owner, clock, [('a', 2., 0.), ('b', 2.4, 0.)])
    original = landmarks(owner)
    assert len(original) == 2
    moved_id = next(key for key, fact in original.items() if fact.value['track_id'] == 'a:tracker')
    remember(owner, clock, [('a', 4., 0.), ('b', 2.4, 0.)])
    assert len(landmarks(owner)) == 2
    assert owner.world.read(moved_id, 'location').value['x_m'] == 5.
    assert owner.world.read(moved_id, 'location').value['state'] == 'STATIONARY'
    before = {key: fact.observation for key, fact in landmarks(owner).items()}
    # With no appearance identity, a distant chair after track replacement may
    # be moved or new: preserve uncertainty rather than invent a third instance.
    clock.now += 3_000_000_000
    remember(owner, clock, [('uncertain', 8., 0.)], generation='replacement')
    assert {key: fact.observation for key, fact in landmarks(owner).items()} == before
    association = owner.world.read('object:uncertain:replacement', 'association').value
    assert association['status'] == 'UNRESOLVED' and len(association['candidate_ids']) == 2
    assert owner.execute('world.save', {})['durability'] == 'SAVED'
    assert owner.query(WorldQuery(kind='memories', entity_id='object:uncertain:replacement')).memories


def test_multi_day_history_outlives_resident_ring_with_date_filter_and_restart_cursor(tmp_path):
    clock = Clock()
    wall = [WALL]
    world = PublicWorldModel(clock_ns=clock, wall_clock_ns=lambda: wall[0], clock_epoch='boot-a', history_capacity=8)
    archive = WorldMemoryArchive(tmp_path/'memory.sqlite3')
    world.memory_archive = archive
    for day in range(3):
        for number in range(220):
            clock.now += 1
            wall[0] = WALL+day*86_400_000_000_000+number*1_000_000_000
            world.observe('task:days', 'result', dict(day=day, number=number), domain='task_outcome',
                measurement_time_ns=clock.now, confidence=1, source='test')
            if number % 100 == 99:
                assert archive.flush()
        assert archive.flush()
    assert len(world.history()) == 8
    restored = PublicWorldModel(clock_ns=clock, clock_epoch='boot-b')
    restored.memory_archive = WorldMemoryArchive(archive.path)
    # UTC offsets are normalized, and until is exclusive.
    cursor, rows = 0, []
    while True:
        result = restored.query(WorldQuery(kind='memories', domain='task_outcome', limit=37,
            since_utc='2027-01-01T01:00:00+01:00', until_utc='2027-01-02T00:00:00Z', after_sequence=cursor))
        wire = result.to_jsonable()
        assert WorldQueryResult.from_jsonable(wire).to_jsonable() == wire
        rows.extend(wire['memories'])
        cursor = wire['memory_status']['next_after_sequence']
        if not result.truncated:
            break
    assert len(rows) == 220
    assert {row['event']['observation']['value']['day'] for row in rows} == {1}
    assert rows[-1]['memory_sequence'] > rows[0]['memory_sequence']
    assert not restored.query(WorldQuery(kind='memories', after_sequence=660)).memories
    with pytest.raises(ValueError):
        WorldQuery(kind='memories', since_utc='2027-01-01T00:00:00')
    with pytest.raises(ValueError):
        WorldQuery(kind='memories', require_current=True)


def test_archive_failure_and_overflow_are_explicit_and_never_undo_world_observations(tmp_path, monkeypatch):
    clock = Clock()
    world = PublicWorldModel(clock_ns=clock, clock_epoch='boot-a')
    archive = WorldMemoryArchive(tmp_path/'memory.sqlite3')
    world.memory_archive = archive
    for number in range(archive.MAX_PENDING+1):
        clock.now += 1
        event = world.observe('task:one', 'result', number, domain='task_outcome',
            measurement_time_ns=clock.now, confidence=1, source='test')
        assert event.accepted
    assert world.read('task:one', 'result').value == archive.MAX_PENDING
    assert archive.status()['pending'] == archive.MAX_PENDING and archive.status()['dropped'] == 1
    def broken():
        raise OSError('disk unavailable')
    monkeypatch.setattr(archive, '_connect', broken)
    assert not archive.flush() and archive.status()['error'] == 'MEMORY_WRITE_FAILED:OSError'
    assert world.query(WorldQuery(kind='memories')).history_gap


@pytest.mark.parametrize('seen', [True, False])
def test_recalled_visit_through_sdk_worker_requires_new_canonical_instance_observation(tmp_path, seen):
    import asyncio
    from tests.packs.feature.test_home_life import HomeBackend, HomeScene, setup_home
    from tests.packs.feature.test_hyperactive_life import poll
    from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
    from robot_skills.query_world import run as query_world
    from tools.golden_life import replay_policy

    clock = Clock()
    previous = owner_at(tmp_path, clock, 'previous-boot')
    previous.world.observe('object_landmark:recalled', 'location', dict(
        landmark_id='object_landmark:recalled', track_id='old:old-tracker', track_epoch='previous-boot',
        label='chair', state='STATIONARY', x_m=2., y_m=0., frame_id=FRAME,
        tracker_generation='old-tracker', vision_generation='old-camera', odometry_epoch={}, motion_authority=False),
        domain='object_landmark', measurement_time_ns=clock.now, confidence=.9, source='object_memory',
        validity_scope=ValidityScope(frame_id=FRAME, map_id=MAP, map_revision=REVISION))
    previous.spatial.sync_world()
    assert previous.execute('world.save', {})['durability'] == 'SAVED'
    previous.close()

    class SavedMapBackend(HomeBackend):
        def slam_status(self):
            value = super().slam_status()
            value['bridge'].update(map_revision=REVISION, slam_mode='localization')
            return value

    async def scenario():
        async with robot_service(tmp_path, backend_factory=SavedMapBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            class RecallScene(HomeScene):
                def snapshot(self):
                    state = super().snapshot()
                    state.update(tracker_generation='new', vision_generation='new-camera')
                    state['objects'][0]['object_id'] = 'chair-return:new'
                    if not seen or not any(a == 'v3.command.navigate' for a, _ in backend.calls):
                        state['objects'] = []  # Navigation must start from memory alone.
                    return state
            owner.object_observation.client_factory = lambda: RecallScene(backend)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run('visit_object', entity_id='object_landmark:recalled', timeout_s=12, announce=False)
                await eventually(lambda: not owner.skills.active, timeout=15)
                result = await sdk.skill.status(run['run_id'])
                assert result['state'] == ('SUCCEEDED' if seen else 'FAILED'), result
                assert sum(a == 'v3.command.navigate' for a, _ in backend.calls) == 1
                attempts = owner.world.read('skill:run:'+run['run_id'], 'visits').value['attempts']
                assert len(attempts) == 1 and attempts[0]['landmark_id'] == 'object_landmark:recalled'
                note = owner.world.read('object_landmark:recalled', 'home_visit')
                if seen:
                    assert result['result']['scope'] == 'OBJECT_VISIT'
                    assert result['result']['result']['inspection']['target_observed'] is True
                    assert note.value['evidence']['inspection']['matched_target']['track_id'] == 'chair-return:new'
                    memories = await query_world(sdk, kind='memories', entity_id='object_landmark:recalled')
                    assert any(row['event']['observation']['attribute'] == 'home_visit' for row in memories['memories'])
                else:
                    assert attempts[0]['status'] == 'UNCONFIRMED' and note.observation is None
                    assert owner.world.read('object_landmark:recalled', 'location').observation.clock_epoch == 'previous-boot'
                assert not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = [json.loads(line) for line in (tmp_path/'runtime/public_world/events.ndjson').read_text().splitlines()]
    assert replay_policy(rows)['verdict'] == 'MATCH'


def test_legacy_undated_memory_import_is_idempotent_and_does_not_invent_dates(tmp_path):
    clock = Clock()
    original = PublicWorldModel(clock_ns=clock, clock_epoch='old')
    original.observe('room:old', 'name', 'Old room', domain='room_topology',
        measurement_time_ns=clock.now, confidence=1, source='human')
    state = original.export_state()
    for raw in [item['observation'] for item in state['facts']] + [item['observation'] for item in state['history']]:
        raw.pop('measurement_utc_ns', None)
        raw.pop('observation_utc_ns', None)
    restored = PublicWorldModel.from_state(state, clock_ns=clock, clock_epoch='new')
    archive = WorldMemoryArchive(tmp_path/'legacy.sqlite3')
    restored.memory_archive = archive
    archive.seed(restored)
    assert archive.flush()
    # The same observation may later survive only as a retained fact, after
    # the small event ring has rolled over. Import must still deduplicate it.
    state['history'] = []
    again = PublicWorldModel.from_state(state, clock_ns=clock, clock_epoch='next')
    archive.seed(again)
    assert archive.flush()
    result = restored.query(WorldQuery(kind='memories')).to_jsonable()
    assert len(result['memories']) == 1
    assert result['memories'][0]['measurement_utc'] is None
    assert result['memories'][0]['date_status'] == 'UNDATED'
    assert not restored.query(WorldQuery(kind='memories', since_utc='2020-01-01T00:00:00Z')).memories


def test_legacy_full_history_byte_budget_remains_restorable_without_utc_inflation():
    clock = Clock()
    world = PublicWorldModel(clock_ns=clock, wall_clock_ns=lambda: 0, clock_epoch='old', history_capacity=8)
    for number in range(12):
        clock.now += 1
        world.observe('task:old', 'result', number, domain='task_outcome',
            measurement_time_ns=clock.now, confidence=1, source='test')
    state = world.export_state()
    assert all('measurement_utc_ns' not in row['observation'] for row in state['history'])
    # Legacy data may fill its configured byte budget exactly. Restoration
    # must not add null UTC fields and reject otherwise valid durable evidence.
    state['max_history_bytes'] = sum(len(json.dumps(row, separators=(',', ':')).encode()) for row in state['history'])
    restored = PublicWorldModel.from_state(state, clock_ns=clock, clock_epoch='new')
    assert len(restored.history()) == 8
    assert restored.read('task:old', 'result').value == 11
