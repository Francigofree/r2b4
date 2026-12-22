"""Each skill releases its own shared perception demand, including late replies."""
import asyncio
import threading

import pytest

from r2b4_orchestration.object_observation import ObjectObservationAdapter
from robot_skills.approach_object import run as approach


class Client:
    def __init__(self):
        self.closed = False
    def snapshot(self):
        return {'running': True, 'objects': []}
    def close(self):
        self.closed = True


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
