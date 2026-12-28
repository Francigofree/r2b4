"""Each skill releases its own shared perception demand, including late replies."""
import asyncio
from contextlib import asynccontextmanager
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.object_observation import ObjectObservationAdapter
from robot_skills.approach_object import run as approach
from robot_skills.observe_objects import run as observe
from r2b4_perception.person_protocol import compact_person_snapshot


class Client:
    def __init__(self):
        self.closed = False
    def snapshot(self):
        return {'running': True, 'objects': []}
    def close(self):
        self.closed = True


@pytest.mark.parametrize("new_image", [False, True])
def test_empty_frame_requires_original_new_measurement_not_snapshot_renewal(new_image):
    after_ns = time.monotonic_ns()
    image = {"measurement_ns": after_ns + (1 if new_image else -1)}
    source = dict(running=True, error=None, objects=[], tracker_generation="tracker",
                  vision_generation="camera", odometry_epoch={"odom_generation": 1}, processed_image=image)
    closed = []

    async def snapshot():
        return compact_person_snapshot(SimpleNamespace(snapshot=lambda: source), time.monotonic_ns(), objects=True)

    @asynccontextmanager
    async def objects():
        try:
            yield SimpleNamespace(snapshot=snapshot)
        finally:
            closed.append(True)

    async def scenario():
        if new_image:
            result = await observe(SimpleNamespace(objects=objects), timeout_s=.05, after_ns=after_ns)
            assert result["objects"] == [] and result["processed_image"] == image
        else:
            with pytest.raises(TimeoutError):
                await observe(SimpleNamespace(objects=objects), timeout_s=.05, after_ns=after_ns)
    asyncio.run(scenario())
    assert closed and source["processed_image"] == image


def test_invocation_revocation_preserves_other_consumer_and_rejects_late_reply():
    clients, consumed = [], []
    def factory():
        client = Client()
        clients.append(client)
        return client
    adapter = ObjectObservationAdapter(factory, consumed.append)
    a = adapter.call('objects.open', {}, 'a')
    b = adapter.call('objects.open', {}, 'b')
    with pytest.raises(RuntimeError, match='REVOKED'):
        adapter.call('objects.snapshot', a, 'b')
    entered, finish = threading.Event(), threading.Event()
    def delayed():
        entered.set()
        assert finish.wait(2)
        return {'objects': []}
    clients[0].snapshot = delayed
    errors = []
    def snapshot():
        try:
            adapter.call('objects.snapshot', a, 'a')
        except RuntimeError as exc:
            errors.append(str(exc))
    thread = threading.Thread(target=snapshot)
    thread.start()
    assert entered.wait(1)
    adapter.close_invocation('a')
    finish.set()
    thread.join(2)
    assert errors == ['OBJECT_SESSION_REVOKED'] and not consumed
    assert clients[0].closed and not clients[1].closed
    assert adapter.call('objects.snapshot', b, 'b')['running'] is True
    adapter.close()
    assert clients[1].closed


def test_label_ambiguity_fails_before_preparing_or_moving():
    class Robot:
        async def spatial_query(self, **kw):
            return {'entities': [dict(entity_id='object_landmark:'+str(i), facts=[
                dict(domain='object_landmark', value={'label': 'chair'})]) for i in range(2)]}
        async def call(self, *a, **kw):
            pytest.fail('ambiguous knowledge must not prepare or move')
    with pytest.raises(ValueError, match='OBJECT_AMBIGUOUS'):
        asyncio.run(approach(Robot(), label='chair'))
