"""Durable object knowledge uses real scans and current saved-map localization."""
import pytest

from r2b4_orchestration.robot_runtime import PublicRobotRuntime
from r2b4_orchestration.spatial_service import SpatialQuery
from r2b4_orchestration.spatial_service import spatial_opportunities
from robot_skills.home_life import choose_home_object
from r2b4_orchestration.world_model import PublicWorldModel
from v3.robot_interface import RobotInterface
from test_object_memory import objects
from test_persistent_map_memory import Clock, PlaceMotion, localized_status


def owner_at(root, clock, epoch):
    motion = PlaceMotion()
    facade = RobotInterface(root, controller=motion, adapters=(motion,), upper_runtime=False)
    return PublicRobotRuntime(facade, root=root, world=PublicWorldModel(clock_ns=clock, clock_epoch=epoch),
                              clock_ns=clock), motion


def observe(owner, clock, *, point=(2., 0.), track='chair-1:tracker', scan=None, localized=True,
            mapping=False, source_session_id=2):
    status, slam = localized_status(clock, pid=456, **({'mode': 'mapping', 'revision': None} if mapping else {}))
    status['estimate']['localization_quality']['generation'] = 7
    slam['bridge'].update(generation=7, bridge_generation=1, session_id=source_session_id)
    status['estimate']['map_to_odom'] = dict(frame_id='R2B4_BOOT_ROBOT_MAP', x_m=1., y_m=2., yaw_rad=0.)
    if not localized:
        status['estimate']['localization_quality']['global_position'] = 'LOST'
    owner.ingest_status(status, runtime_pid=456, slam_status=slam)
    state = objects(clock)
    state['odometry_epoch'].update(source_pid=1456, bridge_generation=1, source_session_id=source_session_id)
    obj = state['objects'][0]
    obj.update(object_id=track, position_odom_m=list(point))
    if scan is not None:
        obj['range_scan_ns'] = scan
    owner.ingest_objects(state)
    return obj


def landmarks(owner, current=True):
    return [fact for entity in owner.spatial_query(SpatialQuery(require_current=current, limit=64)).entities
            for fact in entity.facts if fact.domain == 'object_landmark']


def stable(owner, clock, **kwargs):
    for _ in range(6):
        observe(owner, clock, **kwargs)
        clock.now += 250_000_000
    return landmarks(owner)


@pytest.mark.parametrize('mapping', [False, True])
def test_only_distinct_continuous_scans_build_knowledge_and_motion_invalidates_it(tmp_path, mapping):
    clock = Clock()
    owner, motion = owner_at(tmp_path, clock, 'a')
    try:
        sample = observe(owner, clock, mapping=mapping)
        for _ in range(4):
            clock.now += 50_000_000
            observe(owner, clock, scan=sample['range_scan_ns'], mapping=mapping)
        assert not landmarks(owner)
        fact, = stable(owner, clock, mapping=mapping)
        assert (fact.value['x_m'], fact.value['y_m']) == (3., 2.)
        assert fact.value['state'] == 'STATIONARY' and fact.value['motion_authority'] is False
        start = owner.behaviors.start('navigate_object', {'entity_id': fact.entity_id, 'standoff_m': 1.})
        assert start.lifecycle.value == 'STARTING', start.reason
        command, = [params for action, params in motion.calls if action.endswith('.navigate')]
        # Goal lies before the object; the object itself is never a free-space goal.
        assert command['x_m'] == pytest.approx(2.) and command['y_m'] == pytest.approx(2.)
        clock.now += 250_000_000
        observe(owner, clock, point=(3., 0.), mapping=mapping)
        motion.status = {'monotonic_ns': clock.now-1}
        assert not landmarks(owner)
        terminal = owner.behaviors.step()
        assert terminal.lifecycle.value == 'FAILED'
        assert terminal.reason == 'OBJECT_TARGET_UNAVAILABLE'
        assert any(action.endswith('.stop') for action, _ in motion.calls)
        moved, = stable(owner, clock, point=(3., 0.), mapping=mapping)
        assert moved.entity_id == fact.entity_id and moved.value['x_m'] == 4.
    finally:
        owner.close()


def test_restart_preserves_measurement_and_needs_fresh_same_map_localization(tmp_path):
    clock = Clock()
    owner, _ = owner_at(tmp_path, clock, 'a')
    fact, = stable(owner, clock)
    assert owner._persist(force=True)
    owner.close()
    clock.now += 5_000_000_000
    restored, _ = owner_at(tmp_path, clock, 'b')
    try:
        assert not landmarks(restored)
        assert landmarks(restored, False)[0].observation == fact.observation
        observe(restored, clock, localized=False)
        assert not landmarks(restored)
        observe(restored, clock)
        recalled, = landmarks(restored)
        assert recalled.observation == fact.observation
        assert recalled.age_ns is None
    finally:
        restored.close()


def test_distinct_same_class_objects_are_not_merged(tmp_path):
    clock = Clock()
    owner, _ = owner_at(tmp_path, clock, 'a')
    try:
        for _ in range(6):
            observe(owner, clock)
            observe(owner, clock, track='chair-2:tracker', point=(5., 0.))
            clock.now += 250_000_000
        facts = landmarks(owner)
        assert len(facts) == 2 and len({fact.entity_id for fact in facts}) == 2
    finally:
        owner.close()


def test_local_stability_survives_global_hold_but_cannot_save_unmapped_coordinates(tmp_path):
    clock = Clock()
    owner, _ = owner_at(tmp_path, clock, 'a')
    try:
        stable(owner, clock, localized=False)
        assert not landmarks(owner, False)
        observe(owner, clock)
        fact, = landmarks(owner)
        assert fact.value['state'] == 'STATIONARY'
        assert (fact.value['x_m'], fact.value['y_m']) == (3., 2.)
    finally:
        owner.close()


@pytest.mark.parametrize("change", ["expired", "moved", "source", "runtime", "generation", "context_stale"])
def test_current_object_approach_is_bound_to_original_source_and_stops_when_invalid(tmp_path, change):
    clock = Clock()
    owner, motion = owner_at(tmp_path, clock, "a")
    def scene():
        status, _ = localized_status(clock, pid=456)
        status["estimate"]["localization_quality"]["generation"] = 7
        status["estimate"]["local_pose"] = dict(frame_id="R2B4_ODOM_LOCAL", x_m=0., y_m=0., yaw_rad=0.)
        owner.ingest_status(status, runtime_pid=456)  # No persistent map.
        state = objects(clock)
        owner.ingest_objects(state)
        return state
    try:
        state = scene()
        started = owner.behaviors.start("navigate_object", {"entity_id": "object:chair-1:tracker"})
        assert started.lifecycle.value == "STARTING", started.reason
        command, = [p for a, p in motion.calls if a.endswith(".navigate")]
        assert command["frame_id"] == "R2B4_ODOM_LOCAL"
        assert (command["x_m"], command["y_m"]) == (1., 0.)
        clock.now += 100_000_000
        state = scene()
        if change == "expired":
            clock.now += 300_000_000
        elif change == "moved":
            state["objects"][0].update(position_odom_m=[3., 0.], range_scan_ns=clock.now-1,
                                       range_measurement_ns=clock.now-1, image_measurement_ns=clock.now-1)
            owner.ingest_objects(state)
        elif change == "source":
            owner.spatial.completed_object_state({**state, "vision_generation": "replacement"})
        elif change in {"runtime", "generation"}:
            status, _ = localized_status(clock, pid=456)
            status["estimate"]["localization_quality"]["generation"] = 8 if change == "generation" else 7
            owner.ingest_status(status, runtime_pid=789 if change == "runtime" else 456)
        elif change == "context_stale":
            clock.now += 600_000_000
            state = objects(clock)
            owner.ingest_objects(state)
        motion.status = {"monotonic_ns": clock.now-1}
        terminal = owner.behaviors.step()
        assert terminal.lifecycle.value == "FAILED", terminal
        assert any(a.endswith(".stop") for a, _ in motion.calls)
        assert sum(a.endswith(".navigate") for a, _ in motion.calls) == 1
    finally:
        owner.close()


@pytest.mark.parametrize('boundary', ['camera', 'map', 'session', 'generation', 'revision', 'restart'])
def test_run_map_knowledge_outlives_visual_expiry_only_in_its_original_scope(tmp_path, boundary):
    clock = Clock()
    owner, motion = owner_at(tmp_path, clock, 'a')
    try:
        fact, = stable(owner, clock, mapping=True)
        assert fact.observation.validity_scope.runtime_pid == 456
        assert fact.observation.validity_scope.map_revision is None
        original = fact.observation
        if boundary == 'restart':
            assert owner._persist(force=True)
            owner.close()
            owner, motion = owner_at(tmp_path, clock, 'a')  # Even the same boot/PID cannot revive a restored session anchor.
        clock.now += 1_000_000_000
        status, slam = localized_status(clock, pid=456, revision=None, mode='mapping')
        status['estimate']['localization_quality']['generation'] = 7
        slam['bridge'].update(generation=7, bridge_generation=1)
        if boundary == 'map':
            slam['bridge']['map_id'] = 'slam:'+'c'*32
        elif boundary == 'session':
            slam['bridge']['session_id'] = 3
        elif boundary == 'generation':
            status['estimate']['localization_quality']['generation'] = 8
            slam['bridge']['generation'] = 8
        elif boundary == 'revision':
            slam['bridge'].update(map_revision='c'*64, slam_mode='localization')
        owner.ingest_status(status, runtime_pid=456, slam_status=slam)
        owner.spatial.completed_object_state(dict(running=False, error='CAMERA_ABSENT'))
        current = landmarks(owner)
        assert bool(current) is (boundary == 'camera')
        assert landmarks(owner, False)[0].observation == original
        assert not owner.spatial_query(SpatialQuery(entity_id='object:chair-1:tracker', require_current=True)).entities
        memory = spatial_opportunities(owner.spatial_query(SpatialQuery(require_current=True, limit=64)).to_jsonable(),
            owner.spatial.context_snapshot(), clock.now)
        candidate = choose_home_object(dict(memory_context=memory, environment={}), clock.now)
        assert bool(candidate) is (boundary == 'camera')
        assert memory['qualified'] is (boundary == 'revision')  # Saved-place qualification stays distinct.
        if candidate:
            assert candidate['target_evidence']['kind'] == 'last_known'
            assert candidate['parameters']['entity_id'] == fact.entity_id
        started = owner.behaviors.start('navigate_object', {'entity_id': fact.entity_id})
        assert started.lifecycle.value == ('STARTING' if boundary == 'camera' else 'FAILED')
        assert any(action.endswith('.navigate') for action, _ in motion.calls) is (boundary == 'camera')
    finally:
        owner.close()


def test_saved_landmark_candidate_survives_reused_track_id_without_new_association(tmp_path):
    clock = Clock()
    owner, _ = owner_at(tmp_path, clock, 'a')
    try:
        fact, = stable(owner, clock)
        clock.now += 1_000_000_000
        status, slam = localized_status(clock, pid=456)
        status['estimate']['localization_quality']['generation'] = 7
        status['estimate']['local_pose'] = dict(frame_id='R2B4_ODOM_LOCAL', x_m=0., y_m=0., yaw_rad=0.)
        slam['bridge'].update(generation=7, bridge_generation=1)
        owner.ingest_status(status, runtime_pid=456, slam_status=slam)
        state = objects(clock)
        state['odometry_epoch'].update(source_pid=1456, bridge_generation=1)
        state.update(vision_generation='new-camera')
        state['objects'][0]['position_odom_m'] = [8., 0.]
        owner.ingest_objects(state)  # Same track string; new evidence is not this landmark's identity.
        memory = spatial_opportunities(owner.spatial_query(SpatialQuery(require_current=True, limit=64)).to_jsonable(),
            owner.spatial.context_snapshot(), clock.now)
        assert any(obj['kind'] == 'live' for obj in memory['objects'])
        candidate = choose_home_object(dict(memory_context=memory, environment={}), clock.now)
        assert candidate['parameters']['entity_id'] == fact.entity_id
        assert candidate['target_evidence']['kind'] == 'last_known'
        assert owner.object_memory.visit_target(candidate['target_evidence']) is None
        assert owner.world.read(fact.entity_id, 'location').observation == fact.observation
    finally:
        owner.close()


def test_new_observations_in_replaced_odometry_session_cannot_revive_old_run_map_target(tmp_path):
    clock = Clock()
    owner, _ = owner_at(tmp_path, clock, 'a')
    try:
        previous, = stable(owner, clock, mapping=True)
        current, = stable(owner, clock, mapping=True, source_session_id=3)
        assert current.entity_id != previous.entity_id
        assert current.value['odometry_epoch']['source_session_id'] == 3
        assert not owner.spatial_query(SpatialQuery(entity_id=previous.entity_id, require_current=True)).entities
        assert owner.world.read(previous.entity_id, 'location').observation == previous.observation
    finally:
        owner.close()
