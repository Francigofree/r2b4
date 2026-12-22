"""One observed object reaches durable memory, without becoming motion evidence."""
from copy import deepcopy

from r2b4_orchestration.spatial_service import SpatialQuery
from test_persistent_map_memory import Clock, MAP, host, localized_status


def objects(clock):
    return dict(schema="R2B4_OBJECT_STATE_V1", running=True, error=None,
        observed_monotonic_ns=clock.now, frame_id="R2B4_ODOM_LOCAL",
        tracker_generation="tracker", vision_generation="camera",
        odometry_epoch=dict(bridge_generation=clock.now-1-1_000_000, source_session_id=2,
                            source_pid=1123, odom_generation=7),
        objects=[dict(object_id="chair-1:tracker", label="chair", confidence=.9,
            image_measurement_ns=clock.now-50_000_000, range_measurement_ns=clock.now-50_000_000,
            range_scan_ns=clock.now-100_000_000, range_status="FRESH",
            range_valid_until_ns=clock.now+250_000_000, position_odom_m=[2., 0.])])


def ingest(owner, state):
    owner.projector.completed_object_state(state)
    owner.spatial.completed_object_state(state)
    owner.spatial.sync_world()


def test_observed_object_survives_restart_as_history_without_renewing_range(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, "boot-a")
    status, slam = localized_status(clock)
    status["estimate"]["localization_quality"]["generation"] = 7
    slam["bridge"]["generation"] = 7
    status["estimate"]["map_to_odom"] = dict(frame_id="R2B4_BOOT_ROBOT_MAP", x_m=1., y_m=2., yaw_rad=0.)
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    state = objects(clock)
    ingest(owner, state)
    entity = "object:chair-1:tracker"
    fact = owner.spatial_query(SpatialQuery(entity_id=entity, require_current=True)).entities[0].facts[0]
    assert fact.value["label"] == "chair" and fact.value["motion_authority"] is False
    assert (fact.value["x_m"], fact.value["y_m"]) == (3., 2.)
    assert fact.observation.validity_scope.map_id == MAP
    assert fact.observation.measurement_time_ns == state["objects"][0]["range_scan_ns"]
    revision = owner.world.revision
    ingest(owner, state)
    assert owner.world.revision == revision
    assert owner._persist(force=True)
    restored = host(clock, tmp_path, "boot-b")
    assert restored.spatial_query(SpatialQuery(entity_id=entity)).entities
    assert not restored.spatial_query(SpatialQuery(entity_id=entity, require_current=True)).entities
    clock.now += 300_000_000
    ingest(owner, {**state, "observed_monotonic_ns": clock.now})
    assert owner.world.read(entity, "location").observation == fact.observation
    assert not owner.spatial_query(SpatialQuery(entity_id=entity, require_current=True)).entities


def test_owner_epoch_and_unqualified_map_cannot_relabel_object_coordinates(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, "boot-a")
    state = objects(clock)
    ingest(owner, state)
    entity = "object:chair-1:tracker"
    fact = owner.spatial_query(SpatialQuery(entity_id=entity, require_current=True)).entities[0].facts[0]
    assert fact.value["frame_id"] == "R2B4_ODOM_LOCAL"
    assert fact.observation.validity_scope.map_id is None
    owner.spatial.completed_object_state({**state, "tracker_generation": "replacement"})
    assert not owner.spatial_query(SpatialQuery(entity_id=entity, require_current=True)).entities
    assert owner.world.read(entity, "location").observation == fact.observation
    broken = deepcopy(state)
    broken["objects"][0]["range_scan_ns"] = None
    ingest(owner, broken)
    assert owner.world.read(entity, "location").observation == fact.observation


def test_runtime_poll_records_existing_objects_without_acquiring_vision(tmp_path, monkeypatch):
    from tools import slam_toolbox
    clock = Clock()
    state = objects(clock)
    owner = host(clock, tmp_path, "boot-a")
    class Interface:
        def read(self, resource):
            if resource == "v3.status":
                return None
            raise KeyError(resource)
    owner.interface = Interface()
    monkeypatch.setattr(owner._object_sampler, "sample", lambda now: dict(
        available=True, following=dict(perception=state)))
    monkeypatch.setattr(slam_toolbox, "status", lambda root: {})
    owner.poll()
    assert owner._object_client is None and owner._person_client is None
    assert owner.spatial_query(SpatialQuery(entity_id="object:chair-1:tracker")).entities
