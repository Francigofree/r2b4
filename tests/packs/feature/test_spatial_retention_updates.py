"""A derived-index eviction cannot turn unchanged World evidence into an update."""
from r2b4_orchestration.spatial_service import SpatialQuery, SpatialService
from r2b4_orchestration.world_model import KnowledgeState, PublicWorldModel


def populated(*, sync=True):
    now = [1_000_000_000]
    world = PublicWorldModel(clock_ns=lambda: now[0], clock_epoch="retention-test")
    spatial = SpatialService(world, clock_ns=lambda: now[0])

    def observe(entity, value, *, revision=None):
        return world.observe(entity, "name", value, domain="room_topology",
            measurement_time_ns=now[0], confidence=1, source="user", revision=revision)

    # Default World knowledge quota is 96; the derived spatial quota is 64.
    # Insert the lexically first key last, so snapshot order cannot stand in
    # for the order of genuinely accepted updates.
    for index in range(100, 164):
        observe(f"room:{index}", f"Room {index}")
        if sync:
            spatial.sync_world()
    observe("room:000", "Current target")
    if sync:
        spatial.sync_world()
    return now, world, spatial, observe


def test_initial_source_snapshot_retains_the_latest_accepted_fact():
    _, _, spatial, _ = populated(sync=False)
    result = spatial.query(SpatialQuery(limit=64))
    assert len(result.entities) == 64 and result.facts_evicted == 1
    entities = {entity.entity_id for entity in result.entities}
    assert "room:000" in entities and "room:100" not in entities


def test_unrelated_world_updates_do_not_reimport_spatial_retention_evictions():
    now, world, spatial, _ = populated()
    before = spatial.query(SpatialQuery(limit=64))
    assert before.facts_evicted == 1
    assert len(before.entities) == 64
    expected = {entity.entity_id for entity in before.entities}
    assert "room:000" in expected and "room:100" not in expected

    for sequence in range(10):
        now[0] += 1_000_000
        world.observe("robot", "mission", sequence, domain="robot_state",
            measurement_time_ns=now[0], confidence=1, source="v3")
        current = spatial.query(SpatialQuery(limit=64))
        assert current.revision == before.revision
        assert current.facts_evicted == before.facts_evicted
        assert {entity.entity_id for entity in current.entities} == expected


def test_new_source_measurement_and_conflict_requalify_an_evicted_key():
    now, _, spatial, observe = populated()
    assert not spatial.query(SpatialQuery(entity_id="room:100")).entities
    now[0] += 1_000_000
    accepted = observe("room:100", "Updated room", revision=1)
    assert accepted.accepted
    current = spatial.query(SpatialQuery(entity_id="room:100"))
    fact = current.entities[0].facts[0]
    assert fact.value == "Updated room" and fact.freshness == "FRESH"
    assert fact.observation.measurement_time_ns == now[0]
    assert current.facts_evicted == 2

    # A same-time accepted source revision must propagate its uncertainty;
    # the index may neither suppress the update nor manufacture freshness.
    conflict = observe("room:100", "Conflicting room", revision=2)
    assert conflict.accepted and conflict.reason == "SAME_TIME_CONFLICT"
    updated = spatial.query(SpatialQuery(entity_id="room:100"))
    fact = updated.entities[0].facts[0]
    assert fact.world_revision == conflict.world_revision
    assert fact.state is KnowledgeState.CONFLICTING and fact.conflicts
    assert fact.observation.measurement_time_ns == now[0]
    assert updated.facts_evicted == current.facts_evicted
