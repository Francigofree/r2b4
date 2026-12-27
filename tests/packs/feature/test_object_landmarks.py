"""Durable object knowledge uses real scans and current saved-map localization."""
import pytest

from r2b4_orchestration.robot_runtime import PublicRobotRuntime
from r2b4_orchestration.spatial_service import SpatialQuery
from r2b4_orchestration.world_model import PublicWorldModel
from v3.robot_interface import RobotInterface
from test_object_memory import objects
from test_persistent_map_memory import Clock, PlaceMotion, localized_status


def owner_at(root, clock, epoch):
    motion = PlaceMotion()
    facade = RobotInterface(root, controller=motion, adapters=(motion,), upper_runtime=False)
    return PublicRobotRuntime(facade, root=root, world=PublicWorldModel(clock_ns=clock, clock_epoch=epoch),
                              clock_ns=clock), motion


def observe(owner, clock, *, point=(2., 0.), track='chair-1:tracker', scan=None, localized=True):
    status, slam = localized_status(clock, pid=456)
    status['estimate']['localization_quality']['generation'] = 7
    slam['bridge'].update(generation=7, bridge_generation=1)
    status['estimate']['map_to_odom'] = dict(frame_id='R2B4_BOOT_ROBOT_MAP', x_m=1., y_m=2., yaw_rad=0.)
    if not localized:
        status['estimate']['localization_quality']['global_position'] = 'LOST'
    owner.ingest_status(status, runtime_pid=456, slam_status=slam)
    state = objects(clock)
    state['odometry_epoch'].update(source_pid=1456, bridge_generation=1)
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


def test_only_distinct_continuous_scans_build_knowledge_and_motion_invalidates_it(tmp_path):
    clock = Clock()
    owner, motion = owner_at(tmp_path, clock, 'a')
    try:
        sample = observe(owner, clock)
        for _ in range(4):
            clock.now += 50_000_000
            observe(owner, clock, scan=sample['range_scan_ns'])
        assert not landmarks(owner)
        fact, = stable(owner, clock)
        assert (fact.value['x_m'], fact.value['y_m']) == (3., 2.)
        assert fact.value['state'] == 'STATIONARY' and fact.value['motion_authority'] is False
        start = owner.behaviors.start('navigate_object', {'entity_id': fact.entity_id, 'standoff_m': 1.})
        assert start.lifecycle.value == 'STARTING', start.reason
        command, = [params for action, params in motion.calls if action.endswith('.navigate')]
        # Goal lies before the object; the object itself is never a free-space goal.
        assert command['x_m'] == pytest.approx(2.) and command['y_m'] == pytest.approx(2.)
        clock.now += 250_000_000
        observe(owner, clock, point=(3., 0.))
        motion.status = {'monotonic_ns': clock.now-1}
        assert not landmarks(owner)
        terminal = owner.behaviors.step()
        assert terminal.lifecycle.value == 'FAILED'
        assert any(action.endswith('.stop') for action, _ in motion.calls)
        moved, = stable(owner, clock, point=(3., 0.))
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
