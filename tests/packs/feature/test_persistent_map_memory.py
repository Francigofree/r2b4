"""Restarted map memory needs native asset integrity and current localization."""
import json
from types import SimpleNamespace

import pytest

from tools import slam_toolbox
from r2b4_orchestration.robot_runtime import PublicRobotRuntime
from r2b4_orchestration.spatial_service import SpatialQuery
from r2b4_orchestration.world_model import PublicWorldModel, ValidityScope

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
        'bridge_generation': stamp - 1_000_000, 'odometry_source_pid': pid,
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
    for changed in ('map', 'revision', 'mapping', 'wrong_runtime', 'stale_bridge', 'lost_pose', 'no_supervisor'):
        clock.now += 20_000_000
        status, slam = localized_status(clock, pid=456)
        if changed == 'map': slam['bridge']['map_id'] = 'slam:' + 'c' * 32
        elif changed == 'revision': slam['bridge']['map_revision'] = 'd' * 64
        elif changed == 'mapping': slam['bridge']['slam_mode'] = 'mapping'
        elif changed == 'wrong_runtime': slam['bridge']['odometry_source_pid'] = 123
        elif changed == 'stale_bridge': slam['bridge']['observed_monotonic_ns'] -= 500_000_000
        elif changed == 'lost_pose': status['estimate']['localization_quality']['global_position'] = 'LOST'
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
