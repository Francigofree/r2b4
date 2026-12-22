"""Restarted map memory needs native asset integrity and current localization."""
import json
from types import SimpleNamespace

import pytest

from tools import slam_toolbox
from r2b4_orchestration.robot_runtime import PublicRobotRuntime
from r2b4_orchestration.spatial_service import SpatialQuery
from r2b4_orchestration.world_model import PublicWorldModel, ValidityScope
from v3.robot_interface import RobotInterface

MAP = 'slam:' + 'a' * 32
REVISION = 'b' * 64
FRAME = 'R2B4_BOOT_ROBOT_MAP'


class Clock:
    now = 10_000_000_000
    def __call__(self):
        return self.now


def localized_status(clock, *, pid=123, map_id=MAP, revision=REVISION, mode='localization'):
    stamp = clock.now - 1
    status = {'monotonic_ns': stamp, 'tick_id': stamp, 'estimate': {
        'global_pose': {'frame_id': FRAME, 'x_m': 1., 'y_m': 2., 'yaw_rad': .2},
        'frame_id': FRAME, 'transform_revision': 1,
        'localization_quality': {'generation': 1, 'global_position': 'GOOD', 'heading': 'GOOD',
            'local_translation': 'GOOD', 'local_pose_continuous': True, 'pose_discontinuity': False,
            'global_fix_last_accepted_ns': stamp - 100}},
        'world': {'frame_id': FRAME, 'map_revision': 9}}
    slam = {'running': True, 'children': {'bridge': 999}, 'bridge': {
        'pid': 999, 'state': 'ACTIVE', 'observed_monotonic_ns': stamp,
        'bridge_generation': stamp - 1_000_000, 'odometry_source_pid': pid+1000, 'session_id': 2,
        'generation': 1, 'map_messages': 1, 'map_id': map_id, 'map_revision': revision,
        'slam_mode': mode}}
    return status, slam


def host(clock, root, epoch):
    return PublicRobotRuntime(object(), root=root,
        world=PublicWorldModel(clock_ns=clock, clock_epoch=epoch), clock_ns=clock)


def current_places(owner):
    return owner.spatial_query(SpatialQuery(entity_id='room:kitchen', require_current=True)).entities


def test_place_survives_reboot_but_requires_localization_in_same_saved_graph(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, 'boot-a')
    status, slam = localized_status(clock)
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    result = owner.execute('spatial.teach_place', {'entity_id': 'room:kitchen', 'name': 'Kitchen', 'request_id': 'human-1'})
    assert result['durability'] == 'SAVED' and result['map_id'] == MAP
    original = current_places(owner)[0].facts[0].observation
    assert original.value['yaw_rad'] == .2
    assert owner.execute('spatial.teach_place', {'entity_id': 'room:kitchen', 'name': 'Kitchen', 'request_id': 'human-1'})['duplicate']
    assert original.validity_scope == ValidityScope(frame_id=FRAME, map_revision=REVISION, map_id=MAP)

    clock.now += 1_000_000_000
    restored = host(clock, tmp_path, 'boot-b')
    assert not current_places(restored)
    assert restored.spatial_query(SpatialQuery(entity_id='room:kitchen')).entities
    # ACTIVE without this runtime's accepted fix cannot revive coordinates.
    status, slam = localized_status(clock, pid=456)
    status['estimate']['localization_quality']['global_fix_last_accepted_ns'] = None
    restored.ingest_status(status, runtime_pid=456, slam_status=slam)
    assert not current_places(restored)
    clock.now += 20_000_000
    status, slam = localized_status(clock, pid=456)
    restored.ingest_status(status, runtime_pid=456, slam_status=slam)
    recalled = current_places(restored)[0].facts[0]
    assert recalled.observation == original  # no timestamp or clock laundering
    assert recalled.age_ns is None
    runtime = {'runtime_running': True, 'runtime_pid': 456, 'capture_mode': 'nincs',
               'capture_hz': 5, 'status': status}
    restored.brain.robot = SimpleNamespace(read=lambda _: runtime, spatial_query=restored.spatial_query)
    fact, parameters = restored.brain._world_navigation_target('room:kitchen')
    assert fact.observation == original and parameters['expected_runtime_pid'] == 456
    assert (parameters['x_m'], parameters['y_m']) == (1., 2.)
    assert parameters['yaw_rad'] == .2
    for changed in ('map', 'revision', 'mapping', 'wrong_generation', 'stale_bridge', 'lost_pose', 'no_supervisor', 'global_search', 'global_failed'):
        clock.now += 20_000_000
        status, slam = localized_status(clock, pid=456)
        if changed == 'map': slam['bridge']['map_id'] = 'slam:' + 'c' * 32
        elif changed == 'revision': slam['bridge']['map_revision'] = 'd' * 64
        elif changed == 'mapping': slam['bridge']['slam_mode'] = 'mapping'
        elif changed == 'wrong_generation': slam['bridge']['generation'] += 1
        elif changed == 'stale_bridge': slam['bridge']['observed_monotonic_ns'] -= 500_000_000
        elif changed == 'lost_pose': status['estimate']['localization_quality']['global_position'] = 'LOST'
        elif changed.startswith('global_'):
            slam['bridge']['global_localization'] = dict(enabled=True,
                state='SEARCHING' if changed == 'global_search' else 'FAILED')
        else: slam['running'] = False
        restored.ingest_status(status, runtime_pid=456, slam_status=slam)
        assert not current_places(restored), changed


def test_map_bound_object_memory_keeps_its_measurement_expiry(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, 'boot-a')
    status, slam = localized_status(clock)
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    owner.world.observe('object:chair', 'location', {'x_m': 1., 'y_m': 2., 'frame_id': FRAME},
        domain='object_position', measurement_time_ns=clock.now-1, confidence=1, source='vision',
        validity_scope=ValidityScope(frame_id=FRAME, runtime_pid=123, map_id=MAP))
    assert owner.spatial_query(SpatialQuery(entity_id='object:chair', require_current=True)).entities
    owner._persist(force=True)
    clock.now += 61_000_000_000
    status, slam = localized_status(clock)
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    assert not owner.spatial_query(SpatialQuery(entity_id='object:chair', require_current=True)).entities
    restored = host(clock, tmp_path, 'boot-b')
    restored.ingest_status(status, runtime_pid=123, slam_status=slam)
    assert restored.spatial_query(SpatialQuery(entity_id='object:chair')).entities
    assert not restored.spatial_query(SpatialQuery(entity_id='object:chair', require_current=True)).entities


def test_full_nav2_localization_teaches_without_a_native_python_geometry_world(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, 'boot-a')
    status, slam = localized_status(clock)
    status['world'] = None  # active full Nav2 path omits native L4
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    result = owner.execute('spatial.teach_place', {
        'entity_id': 'room:kitchen', 'name': 'Kitchen', 'request_id': 'human-nav2'})
    assert result['durability'] == 'SAVED' and result['map_id'] == MAP
    assert current_places(owner)


def native_snapshot(output):
    output.parent.mkdir(parents=True, exist_ok=True)
    for suffix in ('.posegraph', '.data', '.pgm', '.yaml'):
        output.with_suffix(suffix).write_bytes(('native test asset ' + suffix).encode())
    output.with_suffix('.json').write_text(json.dumps({'frame_id': FRAME, 'width': 2, 'height': 2}))


def test_native_selection_persists_identity_and_detects_changed_assets(tmp_path):
    paths = slam_toolbox._paths(tmp_path)
    output = paths['maps'] / 'room'
    native_snapshot(output)
    # A previous native ROS save is adopted once, preserving its lineage.
    selected = slam_toolbox.select_map(tmp_path, 'room', [0., 0., 0.])
    assert selected['localized'] is False
    assert slam_toolbox._selection(paths)['map_id'] == selected['map_id']
    assert slam_toolbox.select_map(tmp_path, 'room', [1., 0., .1])['map_id'] == selected['map_id']
    automatic = slam_toolbox.select_map(tmp_path, 'room')
    assert automatic['global_localization'] is True and automatic['localized'] is False
    assert automatic['map_id'] == selected['map_id']
    assert slam_toolbox._selection(paths)['global_localization'] is True
    with pytest.raises(ValueError, match='explicit initial pose'):
        slam_toolbox.select_map(tmp_path, 'room', mode='mapping')
    other = paths['maps'] / 'other'
    native_snapshot(other)
    assert slam_toolbox.select_map(tmp_path, 'other', [0., 0., 0.])['map_id'] != selected['map_id']
    output.with_suffix('.data').write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='changed'):
        slam_toolbox.select_map(tmp_path, 'room', [0., 0., 0.])
    assert slam_toolbox._selection(paths)['name'] == 'other'
    slam_toolbox.new_map(tmp_path)
    assert slam_toolbox._selection(paths) is None


def test_native_resave_preserves_map_id_but_versions_changed_graph(tmp_path):
    original, continued = tmp_path/'original', tmp_path/'continued'
    native_snapshot(original)
    native_snapshot(continued)
    first = slam_toolbox.finish_map_save(original, MAP)
    continued.with_suffix('.posegraph').write_bytes(b'continued native graph')
    second = slam_toolbox.finish_map_save(continued, first['map_id'])
    assert first['map_id'] == second['map_id']
    assert first['map_revision'] != second['map_revision']


class PlaceMotion:
    name = 'place_test_motion'
    capability_names = frozenset({'operator.status', 'v3.status', 'v3.command.navigate', 'v3.command.stop'})

    def __init__(self):
        self.status = {}
        self.calls = []

    def capabilities(self):
        return {name: {'kind': 'read' if name.endswith('.status') else 'action',
                       'supported': True, 'available': True, 'ready': True} for name in self.capability_names}

    def read(self, resource):
        if resource == 'v3.status':
            return self.status
        return {'runtime_running': True, 'runtime_pid': 456, 'capture_mode': 'nincs', 'capture_hz': 5}

    def execute(self, action, **parameters):
        self.calls.append((action, parameters))
        return {'command_id': 'place-navigation'} if action.endswith('.navigate') else {'status': 'STOPPED'}


@pytest.mark.parametrize('outcome', ['complete', 'revision', 'lost_pose', 'recover_pose', 'changed_place', 'cancel', 'timeout'])
def test_restored_place_navigation_reaches_or_stops_without_restarting(tmp_path, outcome):
    clock = Clock()
    first_motion = PlaceMotion()
    first = PublicRobotRuntime(RobotInterface(tmp_path, controller=first_motion,
        adapters=(first_motion,), upper_runtime=False), root=tmp_path,
        world=PublicWorldModel(clock_ns=clock, clock_epoch='boot-a'), clock_ns=clock)
    status, slam = localized_status(clock)
    first.ingest_status(status, runtime_pid=123, slam_status=slam)
    first.execute('spatial.teach_place', {'entity_id': 'room:kitchen', 'name': 'Kitchen', 'request_id': 'teach-1'})
    first.close()
    # Only the durable file transfers into a new host, not the old context/cache.
    motion = PlaceMotion()
    facade = RobotInterface(tmp_path, controller=motion, adapters=(motion,), upper_runtime=False)
    restored = PublicRobotRuntime(facade, root=tmp_path,
        world=PublicWorldModel(clock_ns=clock, clock_epoch='boot-b'), clock_ns=clock)
    try:
        rejected = restored.behaviors.start('navigate_place', {'entity_id': 'room:kitchen'})
        assert rejected.lifecycle.value == 'FAILED'
        assert not any(action.endswith('.navigate') for action, _ in motion.calls)
        clock.now += 20_000_000
        status, slam = localized_status(clock, pid=456)
        restored.ingest_status(status, runtime_pid=456, slam_status=slam)
        started = restored.behaviors.start('navigate_place', {'entity_id': 'room:kitchen'}, max_duration_s=1)
        assert started.lifecycle.value == 'STARTING', started.reason
        commands = [params for action, params in motion.calls if action.endswith('.navigate')]
        assert len(commands) == 1
        assert (commands[0]['x_m'], commands[0]['y_m']) == (1., 2.)
        assert commands[0]['yaw_rad'] == .2
        assert commands[0]['expected_runtime_pid'] == 456 and commands[0]['capture'] is False
        assert 'wait_for_completion' not in commands[0]
        clock.now += 20_000_000
        status, slam = localized_status(clock, pid=456)
        status.update(state='RUNNING', safety_decision='ALLOW', mission={
            'mission_id': started.mission_id, 'mode': 'NAVIGATE', 'lifecycle': 'ACTIVE'},
            navigation={'mission_id': started.mission_id, 'status': 'ACTIVE'})
        restored.ingest_status(status, runtime_pid=456, slam_status=slam)
        motion.status = status
        assert restored.behaviors.step().lifecycle.value == 'ACTIVE'
        if outcome == 'revision':
            slam['bridge']['map_revision'] = 'c' * 64
        elif outcome in {'lost_pose', 'recover_pose'}:
            status['estimate']['localization_quality']['global_position'] = 'LOST'
        elif outcome == 'changed_place':
            status['estimate']['global_pose']['x_m'] = 3.
            restored.ingest_status(status, runtime_pid=456, slam_status=slam)
            restored.execute('spatial.teach_place', {'entity_id': 'room:kitchen', 'name': 'Kitchen', 'request_id': 'teach-2'})
        elif outcome == 'cancel':
            restored.behaviors.cancel('TEST_CANCEL')
        elif outcome == 'timeout':
            clock.now += 2_000_000_000
        else:
            status['navigation']['status'] = 'COMPLETE'
        restored.ingest_status(status, runtime_pid=456, slam_status=slam)
        if outcome in {'lost_pose', 'recover_pose'}:
            # Even a late COMPLETE cannot prove arrival during localization loss.
            status['navigation']['status'] = 'COMPLETE'
            held = restored.behaviors.step()
            assert held.lifecycle.value == 'ACTIVE' and held.reason == 'PLACE_LOCALIZATION_HOLD'
            if outcome == 'lost_pose':
                clock.now += 2_000_000_000
            else:
                clock.now += 20_000_000
                status['monotonic_ns'] = status['tick_id'] = clock.now-1
                status['estimate']['localization_quality']['global_position'] = 'GOOD'
                slam['bridge']['observed_monotonic_ns'] = clock.now-1
                restored.ingest_status(status, runtime_pid=456, slam_status=slam)
        terminal = restored.behaviors.step()
        assert terminal.lifecycle.value == ('COMPLETED' if outcome in {'complete', 'recover_pose'} else 'CANCELLED' if outcome == 'cancel' else 'FAILED')
        assert motion.calls[-1][0] == 'v3.command.stop'
        if outcome == 'complete':
            assert dict(terminal.result)['entity_id'] == 'room:kitchen'
        # A late successful observation cannot revive a terminal behavior.
        status['navigation']['status'] = 'COMPLETE'
        assert restored.behaviors.step() == terminal
        assert len([a for a, _ in motion.calls if a.endswith('.navigate')]) == 1
    finally:
        restored.close()
