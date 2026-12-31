"""Replay admitted object observations against an initial persisted world.

The original MCAP remains the measurement source. This checks the semantic
memory boundary, not the camera tracker, SLAM, or physical object identity.
"""
import argparse
from collections import deque
from hashlib import sha256
import json
from pathlib import Path

from r2b4_orchestration.object_memory import ObjectMemory
from r2b4_orchestration.world_model import PublicWorldModel, WorldObservation
from v3.mcap_reader import McapReader


def replay(source, initial_state):
    initial_bytes = Path(initial_state).read_bytes()
    initial = json.loads(initial_bytes)
    now = [0]
    world = PublicWorldModel.from_state(initial, clock_ns=lambda: now[0],
                                        clock_epoch=initial['clock_epoch'])
    memory = ObjectMemory(world)
    reader = McapReader(source)
    structure = reader.inspect()
    if not structure.valid:
        raise ValueError('invalid source MCAP: '+str(structure.errors))
    predicted, seen = deque(), set()
    inputs = outputs = matched = 0
    mismatch = None
    producer = None
    for message, event in reader.iter_json_messages(topics=('/r2b4/event',)):
        if event.get('source_topic') != 'v3.public_runtime_event':
            continue
        envelope = event['payload']
        if envelope.get('kind') != 'observation':
            continue
        value = envelope['value']
        identity = value['event_id']
        if (identity in seen or not value.get('accepted')
                or value['world_revision'] <= initial['revision']):
            continue
        seen.add(identity)
        observation = WorldObservation(**value['observation'])
        now[0] = observation.observation_time_ns
        if observation.domain == 'object_position':
            if producer != envelope['producer_id']:
                if world.clock_epoch != observation.clock_epoch:
                    world = PublicWorldModel.from_state(world.export_state(), clock_ns=lambda: now[0],
                                                        clock_epoch=observation.clock_epoch)
                memory = ObjectMemory(world)  # Host restart drops track bindings.
                producer = envelope['producer_id']
            inputs += 1
            result = memory.observe(observation)
            if result is not None and result.accepted:
                predicted.append(result.observation.to_jsonable())
        elif observation.domain in {'object_landmark', 'observation'} and observation.source == 'object_memory':
            outputs += 1
            expected = observation.to_jsonable()
            actual = predicted.popleft() if predicted else None
            # The host clock is read a few microseconds later for the derived
            # write. Measurement time, epoch, coordinates and lineage stay exact.
            expected.pop('observation_time_ns')
            expected.pop('observation_utc_ns', None)
            if actual is not None:
                actual.pop('observation_time_ns')
                actual.pop('observation_utc_ns', None)
            if actual == expected:
                matched += 1
            elif mismatch is None:
                mismatch = dict(message_sequence=message.sequence, expected=expected, actual=actual)
    status = ('DIVERGENCE' if mismatch or predicted else 'MATCH' if outputs else 'INCONCLUSIVE')
    return dict(schema='R2B4_OBJECT_MEMORY_REPLAY_V1', status=status,
        scope='admitted_object_observations_to_landmarks_and_association_uncertainty',
        source=str(Path(source).resolve()), source_sha256=reader.sha256(),
        initial_state=str(Path(initial_state).resolve()), initial_state_sha256=sha256(initial_bytes).hexdigest(),
        input_observations=inputs, outputs=outputs, matched=matched,
        unmatched_predictions=len(predicted), first_mismatch=mismatch,
        comparison='exact_except_derived_observation_times', continuous_tracking_replay=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--initial-state', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    result = replay(args.source, args.initial_state)
    with args.output.open('x') as output:
        json.dump(result, output, indent=2, allow_nan=False)
    print(json.dumps({k: v for k, v in result.items() if k != 'first_mismatch'}))
    return 0 if result['status'] == 'MATCH' else 1


if __name__ == '__main__':
    raise SystemExit(main())
