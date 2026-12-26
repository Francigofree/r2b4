"""S3 closes decisions over real spatial/memory owners and SDK worker calls."""
import asyncio
import json
import time
from copy import deepcopy
from types import SimpleNamespace

from r2b4_orchestration.life_policy import choose_opportunity, spatial_opportunities
from r2b4_orchestration.spatial_service import SpatialQuery
from tests.packs.feature.test_persistent_map_memory import Clock, host, localized_status, MAP
from tests.packs.feature.test_hyperactive_life import LifeBackend, configure, poll, ROOT
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tools.golden_life import evaluate, replay_policy


def test_autonomous_anchor_survives_restart_and_requires_same_qualified_map(tmp_path):
    clock = Clock()
    owner = host(clock, tmp_path, "boot-a")
    status, slam = localized_status(clock)
    owner.ingest_status(status, runtime_pid=123, slam_status=slam)
    place = owner.spatial.remember_place(entity_id="place:anchor", name="Anchor", request_id="life-anchor")
    assert place["map_id"] == MAP and place["motion_authority"] is False
    original = owner.world.read("place:anchor", "location").observation
    assert original.source == "place_memory:AUTONOMOUS" and original.value["yaw_rad"] == .2
    assert owner._persist(force=True)
    clock.now += 1_000_000_000
    restored = host(clock, tmp_path, "boot-b")
    assert not restored.spatial_query(SpatialQuery(require_current=True)).entities
    status, slam = localized_status(clock, pid=456)
    restored.ingest_status(status, runtime_pid=456, slam_status=slam)
    entities = restored.spatial_query(SpatialQuery(require_current=True)).to_jsonable()
    context = restored.spatial.context_snapshot()
    context["global_pose"]["x_m"] += 2
    opportunities = spatial_opportunities(entities, context, clock.now)
    life = {"started_ns": clock.now, "activity_s": 20, "memory_context": opportunities}
    choice = choose_opportunity(life, clock.now)
    assert choice["skill"] == "go_to_place" and choice["parameters"]["entity_id"] == "place:anchor"
    assert restored.world.read("place:anchor", "location").observation == original
    stale = deepcopy(context)
    stale["status_time_ns"] -= 1_000_000_000
    assert not spatial_opportunities(entities, stale, clock.now)["places"]
    context["persistent_map"]["map_id"] = "different-map"
    assert not spatial_opportunities(entities, context, clock.now)["places"]


def test_fresh_people_object_changes_and_persisted_experience_change_choice():
    now = 40_000_000_000
    obj = dict(entity_id="object:chair", track_id="chair-1:tracker", distance_m=2,
               label="chair", world_revision=1)
    memory = dict(objects=[obj], places=[], episodes=[], clock_epoch="boot-a")
    life = dict(started_ns=now, activity_s=20, memory_context=memory,
                environment=dict(state="OBSERVING", observed_monotonic_ns=now,
                    fresh_object_ids=[obj["track_id"]], people=[]))
    assert choose_opportunity(life, now)["skill"] == "approach_object"
    obj["distance_m"] = 1.5
    assert choose_opportunity(life, now)["skill"] == "observe_objects"
    person = dict(track_id="person-1:tracker", measurement_time_ns=now, expires_ns=now+100_000_000)
    life["environment"]["people"] = [person]
    assert choose_opportunity(life, now)["skill"] == "follow_person"
    # Old native time is not renewed by a fresh owner envelope.
    person["measurement_time_ns"] -= 1_000_000_000
    assert choose_opportunity(life, now)["skill"] == "observe_objects"
    memory["episodes"] = [{"type": "object_inspection", "target": obj["entity_id"],
        "clock_epoch": "boot-a", "time_ns": now}]
    assert choose_opportunity(life, now) is None
    # Durable experience is a conservative cooldown across a new boot;
    # historical time is never treated as the new boot's monotonic clock.
    memory["clock_epoch"] = "boot-b"
    assert choose_opportunity(life, now) is None


class PlaceBackend(LifeBackend):
    actions = LifeBackend.actions | {"v3.command.navigate"}
    capability_names = LifeBackend.capability_names | {"v3.command.navigate"}

    def __init__(self, root):
        super().__init__(root)
        self.x, self.started = 3., 0

    def localization(self):
        clock = SimpleNamespace(now=time.monotonic_ns())
        status, slam = localized_status(clock)
        status["estimate"]["global_pose"].update(x_m=self.x, y_m=2.)
        slam["bridge"]["bridge_generation"] = 1
        return status, slam

    def read(self, resource):
        state = super().read(resource)
        if resource == "v3.status":
            localized, _ = self.localization()
            state.update(monotonic_ns=localized["monotonic_ns"], tick_id=localized["tick_id"])
            state["estimate"].update(localized["estimate"])
            state["world"] = localized["world"]
            if self.active and self.calls[-1][0] == "v3.command.navigate":
                state["mission"]["mode"] = "NAVIGATE"
                if time.monotonic()-self.started > .3:
                    state["navigation"]["status"] = "COMPLETE"
                    self.x = self.calls[-1][1]["x_m"]
        return state

    def execute(self, action, **parameters):
        if action == "v3.command.navigate":
            self.started = time.monotonic()
        return super().execute(action, **parameters)


def test_worker_uses_remembered_place_then_persists_owner_verified_outcome(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlaceBackend) as (owner, backend, sdk):
            await configure(owner)
            owner.skill_library.create("go_to_place", (ROOT/"robot_skills/go_to_place.py").read_text())
            owner._slam_status_reader = lambda root: backend.localization()[1]
            owner.ingest_status(backend.read("v3.status"), runtime_pid=123, slam_status=backend.localization()[1])
            owner.spatial.remember_place(entity_id="place:anchor", name="Anchor", request_id="anchor")
            backend.x = 1.
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False,
                    announce=False, duration_s=1.8, activity_s=.2)
                await eventually(lambda: not owner.skills.active)
                assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
                assert any(action == "v3.command.navigate" for action, _ in backend.calls)
                episodes = owner.world.read("life:experience", "activities").value["episodes"]
                assert any(e["type"] == "place_return" and e["target"] == "place:anchor" for e in episodes)
                assert not backend.active
                assert (await sdk.call("world.save"))["durability"] == "SAVED"
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
    assessment = evaluate(rows)
    assert assessment["s1_scope"]["verdict"] == "PASS", assessment
    assert assessment["s3_scope"]["verified_memory_uses"]
    assert replay_policy(rows)["verdict"] == "MATCH"
    altered = deepcopy(rows)
    for row in altered:
        if row.get("kind") == "life_memory_input":
            row["value"]["spatial"]["entities"] = []
    assert evaluate(altered)["s1_scope"]["verdict"] != "PASS"
