from __future__ import annotations
import base64
import json
from pathlib import Path
import struct
import pytest
from tools.mcap.reader import Capture, CaptureError
from tools.mcap.query import query
from tools.mcap.scanner import Scanner
from tools.mcap.verify import verify
from v3.mcap_reader import McapReader, McapReadError
from v3.mcap_writer import StdlibMcapWriter

def capture(path, rows=None, *, chunk_bytes=200):
    if rows is None:
        rows = [('/r2b4/tick', json.dumps({'tick_id': i, 'expected': {'layers': {
            'L11': {'output': i / 10, 'new_field': [None, {}, []]}}}}).encode()) for i in range(5)]
    with path.open('wb') as stream:
        writer = StdlibMcapWriter(stream, chunk_target_bytes=chunk_bytes)
        writer.start()
        channels = {topic: writer.register_channel(topic) for topic in dict(rows)}
        writer.add_metadata('test', {'purpose': 'offline evidence contract'})
        for i, (topic, raw) in enumerate(rows):
            writer.add_message(channels[topic], log_time_ns=2**63 + i, data=raw, sequence=i)
        writer.finish()
    return path


def records(raw):
    pos = 8
    while pos < len(raw) - 8:
        opcode, length = struct.unpack_from('<BQ', raw, pos)
        yield pos, opcode, length
        pos += 9 + length



def test_direct_query_preserves_payload_bytes_fields_and_lineage(tmp_path):
    points = [[i, i * .01, i % 255] for i in range(1024)]
    rows = [('/r2b4/tick', b'{"tick_id":1505,"expected":{"layers":{"L11":{"new_field":2}}},"inputs":{"raw_devices":{"samples":[{"kind":"lidar_health","revision":99}]}}}'),
            ('/r2b4/raw_lidar', json.dumps({'points': points, 'revision': 12}).encode()),
            ('/unexpected/a.b', b'{"x/y":{"~key":[null,{},[]]},"tick_id":0}'),
            ('/binary', b'\xff\x00'), ('/broken', b'{not-json'), ('/duplicate', b'{"a":1,"a":2}')]
    source = capture(tmp_path / 'input.mcap', rows)
    before = source.read_bytes()
    recording = Capture.open(source)
    assert verify(recording)['messages'] == len(rows)
    assert verify(recording)['quarantined'] == 3
    row = list(query(recording, tick_id=1505, field='expected.layers.L11.*', layer='L11'))[0]
    assert base64.b64decode(row['payload_base64']) == rows[0][1]
    assert recording.source_message(row['message_id']) == row
    assert len(list(query(recording, sensor='lidar_health'))) == 1
    assert next(recording.iter_view('layers/L11')).payload == {'new_field': 2}
    assert next(recording.iter_view('lidar/raw_scans')).payload['points'] == points
    assert len(list(query(recording, field='/x~1y/~0key/*'))) == 1
    assert len(list(query(recording, start_ns=2**63, end_ns=2**63+1))) == 2
    assert list(query(recording, field='/points/999/2'))
    assert not list(query(recording, field='/points/9999/2'))
    reopened = Capture.open(source)
    assert [row.as_dict() for row in recording.iter_view("ticks")] == [row.as_dict() for row in reopened.iter_view("ticks")]
    assert list(query(recording)) == list(query(reopened))
    assert source.read_bytes() == before
    assert set(tmp_path.iterdir()) == {source}


def test_crc_and_truncated_chunk_preserve_every_complete_message(tmp_path):
    source = capture(tmp_path / 'input.mcap', chunk_bytes=100000)
    original = source.read_bytes()
    chunk, _, length = next(r for r in records(original) if r[1] == 6)
    raw = bytearray(original)
    raw[chunk + 9 + 24] ^= 1
    source.write_bytes(raw)
    crc = Capture.open(source)
    assert crc.summary['scan_status'] == 'PARTIAL' and crc.message_count() == 5
    assert verify(crc)['status'] == 'PASS'
    nested = chunk + 9 + 40
    first_length = struct.unpack_from('<Q', original, nested+1)[0]
    source.write_bytes(original[:nested+9+first_length+15])
    partial = Capture.open(source)
    assert partial.summary['source_integrity'] == 'TRUNCATED' and partial.message_count() == 1
    assert len(list(query(partial))) == 1
    assert sum(partial.integrity['byte_ranges'].values()) == source.stat().st_size
    assert partial.integrity['byte_ranges']['unrecoverable'] > 0
    with pytest.raises(McapReadError): McapReader(source)


def test_missing_framing_unknown_records_and_malformed_message(tmp_path):
    source = capture(tmp_path / 'input.mcap')
    raw = source.read_bytes()
    footer = next(offset for offset, op, _ in records(raw) if op == 2)
    source.write_bytes(raw[8:footer])
    result = Capture.open(source)
    assert result.summary['scan_status'] == 'PARTIAL' and result.message_count() == 5
    header = b'\x01' + struct.pack('<QII',8,0,0)
    malformed = b'\x05' + struct.pack('<Q',2) + b'ab'
    unknown = b'\x80' + struct.pack('<Q',3) + b'xyz'
    source.write_bytes(raw[:8]+header+malformed+unknown+raw[8:])
    emitted = []
    integrity = Scanner(source, on_record=lambda kind,row: emitted.append((kind,row))).scan()
    assert integrity['recovered_messages'] == 5
    assert any(row.get('content_base64') == base64.b64encode(b'xyz').decode() for _,row in emitted)
    assert any(row['reason']=='MALFORMED_RECORD' for row in integrity['issues'])


@pytest.mark.parametrize('mutation', ['replace', 'payload'])
def test_source_changes_invalidate_existing_locators(tmp_path, mutation):
    source = capture(tmp_path / 'input.mcap')
    recording = Capture.open(source)
    if mutation == 'replace':
        replacement = capture(tmp_path / 'replacement.mcap')
        replacement.replace(source)
    else:
        raw = bytearray(source.read_bytes()); raw[40] ^= 1; source.write_bytes(raw)
    with pytest.raises(CaptureError, match='changed'):
        list(recording.iter_view('ticks'))
    with pytest.raises(CaptureError, match='changed'):
        verify(recording)


def test_view_order_is_source_time_then_identity_query_is_source_order(tmp_path):
    source = tmp_path / 'unordered.mcap'
    with source.open('wb') as stream:
        writer=StdlibMcapWriter(stream); writer.start(); channel=writer.register_channel('/r2b4/tick')
        for i,timestamp in enumerate((30,10,10,20)):
            writer.add_message(channel, log_time_ns=timestamp, data=json.dumps({'tick_id':i}).encode(), sequence=i)
        writer.finish()
    recording=Capture.open(source)
    assert [row.tick_id for row in recording.iter_view('ticks')] == [1,2,3,0]
    assert [row['sequence'] for row in query(recording)] == [0,1,2,3]
    assert [row.tick_id for row in recording.iter_view('ticks',start_ns=10,end_ns=20,limit=2)] == [1,2]

def test_capture_process_shutdown_has_no_evidence_dependency(tmp_path, monkeypatch):
    from v3.interface_cli import _execute, _parser
    from v3.interface_adapters import build_adapters
    from v3.launcher_cli import command_catalog
    class Interface:
        def execute(self, action):
            assert action == 'operator.runtime.stop'
            return {'state': 'STOPPED'}
    result = _execute(Interface(), _parser().parse_args(['shutdown']),
                      capture_mode='alap', capture_hz=5, no_trigger=False)
    assert result == {'state': 'STOPPED'}
    assert not any('testhub' in adapter.capability_names for adapter in build_adapters(object(), tmp_path))
    assert not any(c['name'] == 'testhub' for c in command_catalog()['robot'])
    from rig import ROOT
    root = ROOT
    assert not list((root / 'v3').glob('test_hub*.py'))
    for name in ('v3/process_sidecars.py', 'v3_process_runtime.py', 'v3/operator_controller.py', 'v3/replay.py'):
        text = (root / name).read_text()
        assert 'test_hub' not in text and 'tools.mcap' not in text

    # Exercise both real capture finalizers without hardware or a mock worker.
    from types import SimpleNamespace
    from rig import resolved_config
    from v3.composition.full_fake import OfflineMotorSink
    from v3.composition.native_control import NativeControlComposition
    from v3.contracts import CommandMode, CommandRequest, LifecycleState, RawDeviceBatch, TickContext
    from v3.engine import TickInputs
    from v3.execution import ExecutionRecord
    from v3.mcap_capture import McapCaptureConfig
    from v3.process_sidecars import ProcessMcapCaptureSession
    from v3_process_runtime import McapCaptureSession
    from v3.replay import inspect_capture

    composition = NativeControlComposition(OfflineMotorSink(), resolved_config().runtime.composition.live_control.control)
    context = TickContext(0, 1_000_000_000)
    inputs = composition.close_inputs(TickInputs(
        context, RawDeviceBatch(context, (), ()),
        CommandRequest(context, 'offline-stop', CommandMode.STOP, (), 0), LifecycleState.IDLE))
    result = composition.run_tick(inputs)
    record = ExecutionRecord(inputs, result)
    config = McapCaptureConfig(mode='append_only', tick_sample_hz=10)
    ticks = []
    for cls, name in ((McapCaptureSession, 'direct'), (ProcessMcapCaptureSession, 'process')):
        kwargs = {'project_root': tmp_path} if name == 'process' else {}
        session = cls(name, tmp_path / (name + '.mcap'), configuration={}, config=config, **kwargs)
        session.start()
        try:
            session.observe(record)
        finally:
            path = session.finalize(SimpleNamespace(status=0))
        assert path is not None and not session.failed
        assert inspect_capture(path)['status'] == 'PASS'
        ticks.append([payload for _, payload in McapReader(path).iter_json_messages(topics=['/r2b4/tick'])])
        assert not path.with_suffix('.evidence').exists()
    assert len(ticks[0]) == 1 and ticks[0] == ticks[1]

    # The production LiDAR publication loop must seal its direct raw lane
    # before a slow driver/matcher cleanup. Use real sidecar transport with
    # a device-free producer; no serial driver is opened by this test.
    import queue
    import sys
    import threading
    from v3.adapters import process_lidar_port
    entered, release = threading.Event(), threading.Event()
    class SlowCleanupPort:
        def get_raw_scan_snapshot(self): return None
        def get_matcher_result(self): return None
        def get_runtime_status(self): return {'running': True}
        def stop(self):
            entered.set()
            release.wait(10)
    monkeypatch.setitem(sys.modules, 'serial', SimpleNamespace(Serial=None))
    monkeypatch.setattr(process_lidar_port, 'open_native_lidar_port',
                        lambda *args, **kwargs: SlowCleanupPort())
    resolved = resolved_config()
    session = ProcessMcapCaptureSession('raw-close', tmp_path / 'raw-close.mcap',
        configuration={}, project_root=tmp_path, expect_raw_lidar_end=True,
        config=McapCaptureConfig(mode='append_only', tick_sample_hz=50,
                                 require_raw_lidar_transport_end=True))
    session.start()
    stop = threading.Event()
    stop.set()
    producer = threading.Thread(target=process_lidar_port._lidar_owner_process_main,
        args=(resolved.lidar, None, None, None, None, queue.Queue(2),
              session.raw_lidar_queue, threading.Event(), stop, None, None, False,
              .08, 3., 96, resolved.edges.lidar_process))
    producer.start()
    try:
        assert entered.wait(2), 'producer did not begin cleanup'
        session.observe(record)
        path = session.finalize(SimpleNamespace(status=0))
        integrity = McapReader(path).capture_integrity()['integrity']
        assert integrity['raw_transport_end'] is True
        assert integrity['raw_transport_produced_count'] == integrity['raw_transport_superseded_count'] == 0
        assert 'RAW_LIDAR_TRANSPORT_END_MISSING' not in integrity['raw_integrity_reasons']
        assert not release.is_set() and producer.is_alive()
    finally:
        release.set()
        producer.join(5)
    assert not producer.is_alive()



def test_compressed_chunk_lineage_and_decoder_failure(tmp_path):
    import importlib.util
    # Build a legal summary-free MCAP without weakening the production reader.
    from tools.mcap.records import MAGIC
    def rec(op, body):
        return struct.pack('<BQ', op, len(body)) + body
    def string(value):
        data = value.encode()
        return struct.pack('<I', len(data)) + data
    header = rec(1, string('test') + string('test'))
    channel = rec(4, struct.pack('<HH', 1, 0) + string('/topic') + string('json') + struct.pack('<I', 0))
    nested = rec(5, struct.pack('<HIQQ', 1, 7, 10, 11) + b'{"tick_id":7}')
    def write_chunk(compression, data):
        import zlib
        body = struct.pack('<QQQI', 10, 10, len(nested), zlib.crc32(nested))
        body += string(compression) + struct.pack('<Q', len(data)) + data
        source = tmp_path / (compression + '.mcap')
        source.write_bytes(MAGIC + header + channel + rec(6, body)
                          + rec(15, struct.pack('<I', 0)) + rec(2, struct.pack('<QQI', 0, 0, 0)) + MAGIC)
        return source
    with pytest.raises(RuntimeError, match='unsupported'):
        Capture.open(write_chunk('unknown', nested))
    assert not (tmp_path / 'unsupported').exists()
    if importlib.util.find_spec('lz4') is not None:
        import lz4.frame
        source = write_chunk('lz4', lz4.frame.compress(nested))
        result = Capture.open(source).inspect()
        assert result['scan_status'] == 'COMPLETE'
        verify(source, source=source)
        row = list(query(source, tick_id=7))[0]
        assert row['source_offset'] == row['chunk_offset']
        assert row['nested_offset'] == 0
        assert row['payload'] == {'tick_id': 7}

        nested = rec(5, b'ab') + nested
        source = write_chunk('lz4', lz4.frame.compress(nested))
        partial = Capture.open(source).inspect()
        assert partial['scan_status'] == 'PARTIAL' and partial['messages'] == 1
        verify(source, source=source)
        assert any(row['reason']=='MALFORMED_RECORD' for row in Capture.open(source).integrity['issues'])


def test_append_keeps_verified_prefix_and_does_not_add_later_messages(tmp_path):
    source = capture(tmp_path / 'input.mcap')
    recording = Capture.open(source)
    original = list(query(recording))
    size = source.stat().st_size
    with source.open('ab') as stream:
        stream.write(b'later bytes')
    assert list(query(recording)) == original
    checked = verify(recording, source=source)
    assert checked['status'] == 'PASS' and checked['source_changed_since_snapshot']
    assert checked['source_size_now'] > size
    assert recording.summary['source']['snapshot_size'] == size
    reopened = Capture.open(source)
    assert reopened.summary['scan_status'] == 'PARTIAL'
    assert reopened.summary['source']['snapshot_size'] > size


def test_growth_during_scan_is_a_fixed_eof_snapshot(tmp_path, monkeypatch):
    source = capture(tmp_path / 'input.mcap')
    before = source.stat().st_size
    real_content = Scanner.content
    grown = False
    def content(scanner, *args, **kwargs):
        nonlocal grown
        if not grown:
            with source.open('ab') as stream:
                stream.write(b'not in the starting snapshot')
            grown = True
        return real_content(scanner, *args, **kwargs)
    monkeypatch.setattr(Scanner, 'content', content)
    recording = Capture.open(source)
    assert recording.summary['scan_status'] == 'COMPLETE'
    assert recording.summary['source']['snapshot_size'] == before
    assert recording.integrity['source_changed_since_snapshot']
    assert recording.integrity['source_size_after_scan'] > before
    assert recording.message_count() == len(list(query(recording))) == 5


def test_views_reuse_verified_work_without_sharing_mutable_results(tmp_path, monkeypatch):
    import tools.mcap.reader as reader
    source = capture(tmp_path / 'input.mcap')
    hashes, decodes, encodes = [], [], []
    real_hash, real_decode, real_base64 = reader.snapshot_sha256, reader.decode, reader.base64.b64encode
    def hashed(path, size):
        hashes.append(size)
        return real_hash(path, size)
    monkeypatch.setattr(reader, 'snapshot_sha256', hashed)
    recording = Capture.open(source)
    def decoded(raw):
        decodes.append(len(raw))
        return real_decode(raw)
    def encoded(raw):
        encodes.append(len(raw))
        return real_base64(raw)
    monkeypatch.setattr(reader, 'decode', decoded)
    monkeypatch.setattr(reader.base64, 'b64encode', encoded)
    with recording.read_session():
        layers = list(recording.iter_view('layers/L11'))
        layers[0].payload['output'] = 999
        assert next(recording.iter_view('layers/L11')).payload['output'] == 0
        assert len(list(recording.iter_view('ticks'))) == 5
    assert len(hashes) == 3 and len(decodes) == 5 and not encodes
    # A metadata change cannot let the cached chunk/decoded data hide mutation.
    raw = bytearray(source.read_bytes())
    raw[40] ^= 1
    source.write_bytes(raw)
    with pytest.raises(CaptureError, match='changed'):
        next(recording.iter_view('layers/L11'))


def test_session_closing_hash_rejects_edits_even_with_unchanged_stat(tmp_path, monkeypatch):
    import tools.mcap.reader as reader
    source = capture(tmp_path / 'input.mcap')
    recording = Capture.open(source)
    frozen = reader._stat(source.stat())
    monkeypatch.setattr(reader, '_stat', lambda info: frozen)
    with pytest.raises(CaptureError, match='changed'):
        with recording.read_session():
            list(recording.iter_view('ticks'))
            raw = bytearray(source.read_bytes())
            raw[40] ^= 1
            source.write_bytes(raw)
