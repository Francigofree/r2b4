"""Bounded mapping and stationary-object exploration via the public Robot SDK."""
import asyncio
import math
import time
import uuid


async def run(robot, duration_s=600, cruise_s=12, navigation_timeout_s=60,
              return_timeout_s=120, capture_mode='full', capture_hz=5,
              max_objects=40):
    for value, lo, hi in ((duration_s, 30, 1800), (cruise_s, 5, 30),
                          (navigation_timeout_s, 10, 120), (return_timeout_s, 10, 180)):
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('Invalid time budget')
    if type(max_objects) is not int or not 1 <= max_objects <= 64:
        raise ValueError('max_objects must be 1..64')
    tag = 'explore_' + uuid.uuid4().hex[:12]
    home = 'place:' + tag
    if (await robot.maps.status()).get('running'):
        raise RuntimeError('STOP_SLAM_AND_ITS_CONSUMERS_BEFORE_NEW_MAP')
    if (await robot.maps.new()).get('state') != 'NEW_MAP_ON_START':
        raise RuntimeError('NEW_MAP_NOT_ACCEPTED')
    await robot.call('motion.prepare', navigation=True, capture_mode=capture_mode,
                     capture_hz=capture_hz)
    async def invoke(skill_name, **kwargs):
        return await robot.skill.invoke(skill_name, **kwargs)
    async def save(suffix):
        result = await robot.maps.save(tag + suffix)
        if result.get('state') != 'SAVED':
            raise RuntimeError('MAP_NOT_SAVED')
        return result
    # Wait for the native mapping owner to produce a localized map.
    deadline = time.monotonic() + 90
    while True:
        state = await robot.maps.status()
        if state.get('running') and state.get('slam_mode') == 'mapping' and state.get('bridge', {}).get('localized') is True:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError('NEW_MAP_NOT_READY')
        await asyncio.sleep(.5)
    initial = await save('_start')
    # SDK SkillClient.invoke also reserves `name`; use the same canonical
    # spatial action and bounded retry as the repository teach_place skill.
    teach_deadline = time.monotonic() + 90
    while True:
        try:
            taught = await robot.call('spatial.teach_place', entity_id=home,
                                      name='Explorer start', request_id=tag)
            break
        except RuntimeError as exc:
            if 'PLACE_TEACHING_REQUIRES_LOCALIZED_SAVED_MAP' not in str(exc):
                raise
            if time.monotonic() >= teach_deadline:
                raise TimeoutError('PLACE_LOCALIZATION_TIMEOUT') from exc
            await asyncio.sleep(.2)
    if taught.get('durability') != 'SAVED':
        raise RuntimeError('HOME_NOT_SAVED')
    known, visited, attempted = {}, [], set()
    errors = []
    deadline = time.monotonic() + duration_s
    async def collect(objects):
        state = await objects.snapshot()
        if state.get('error'):
            raise RuntimeError('OBJECT_OBSERVATION_FAILED:' + str(state['error']))
        spatial = await robot.spatial_query(limit=64)
        if spatial.get('truncated'):
            raise RuntimeError('OBJECT_QUERY_TRUNCATED')
        for entity in spatial.get('entities', ()):
            for fact in entity.get('facts', ()):
                v = fact.get('value', {})
                if (fact.get('domain') == 'object_landmark' and v.get('state') == 'STATIONARY'
                    and fact.get('measurement_time_ns', 0) >= started_ns
                    and v.get('label') != 'person'):
                    key = entity['entity_id']
                    if key not in known and len(known) >= max_objects:
                        continue
                    known[key] = {k: v[k] for k in ('label', 'x_m', 'y_m')}
    started_ns = time.monotonic_ns()
    async with robot.objects() as objects:
        async def cruise(seconds):
            async with asyncio.TaskGroup() as group:
                task = group.create_task(invoke('room_cruise', duration_s=seconds,
                    capture_mode=capture_mode, capture_hz=capture_hz))
                async def observe():
                    while not task.done():
                        await collect(objects)
                        await asyncio.sleep(.5)
                group.create_task(observe())
            if task.result().get('status') != 'COMPLETED':
                raise RuntimeError('CRUISE_NOT_COMPLETED')
        while deadline - time.monotonic() >= cruise_s + 10 and len(attempted) < max_objects:
            await cruise(cruise_s)
            await collect(objects)
            pending = set(known) - attempted
            if not pending:
                continue
            pose = (await robot.read('spatial.context'))['global_pose']
            key = min(pending, key=lambda k: (math.hypot(known[k]['x_m']-pose['x_m'], known[k]['y_m']-pose['y_m']), k))
            attempted.add(key)
            saved = await robot.call('world.save')
            if saved.get('durability') != 'SAVED':
                raise RuntimeError('OBJECT_MEMORY_NOT_DURABLE')
            left = deadline - time.monotonic()
            if left < 10:
                break
            result = await invoke('approach_object', entity_id=key, standoff_m=1.0,
                                  timeout_s=min(navigation_timeout_s, left))
            if result.get('status') != 'COMPLETED':
                errors.append({'entity_id': key, 'status': result.get('status')})
                break  # do not continue motion after an unverified navigation result
            speech = await invoke('speak', text=known[key]['label'], timeout_s=30)
            if speech.get('status') != 'PLAYED':
                raise RuntimeError('SPEECH_NOT_PLAYED')
            visited.append(key)
        await collect(objects)
    saved = await robot.call('world.save')
    if saved.get('durability') != 'SAVED':
        raise RuntimeError('OBJECT_MEMORY_NOT_DURABLE')
    # Do not initiate another motion after a failed approach.
    returned = None
    if not errors:
        returned = await invoke('go_to_place', entity_id=home, timeout_s=return_timeout_s)
    final_map = await save('_final')
    home_ok = bool(returned and returned.get('status') == 'COMPLETED')
    return {'status': 'COMPLETED' if home_ok and visited and not errors else 'PARTIAL',
            'home': home, 'initial_map': initial, 'final_map': final_map,
            'same_map_id': initial.get('map_id') == final_map.get('map_id'),
            'objects': known, 'visited': visited, 'unvisited': sorted(set(known)-set(visited)),
            'return_result': returned, 'returned_home': home_ok, 'errors': errors}
