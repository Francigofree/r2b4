"""Optional independent MCAP wire checks; never a production dependency."""
import base64
import importlib.util
import json

import pytest

if importlib.util.find_spec("mcap") is None:
    pytest.skip("install test-only requirements-interop.txt to run independent MCAP checks", allow_module_level=True)

# A broken installation is an error, not an unavailable optional dependency.
from mcap.reader import make_reader
from mcap.writer import Writer, CompressionType, IndexType
from mcap.stream_reader import CRCValidationError

from tools.mcap.reader import Capture
from tools.mcap.query import query
from v3.mcap_reader import McapReader
from v3.mcap_writer import StdlibMcapWriter


ROWS = [("/a" if i % 2 == 0 else "/b", i + 7, 2**63 + i * 10, 2**63 + i * 10 + 1,
         json.dumps({"tick_id": i, "text": "interop payload " + str(i)}, ensure_ascii=False).encode()) for i in range(8)]


def write_native(path):
    with path.open("wb") as stream:
        writer = StdlibMcapWriter(stream, chunk_target_bytes=150)
        writer.start()
        channels = {topic: writer.register_channel(topic) for topic in ("/a", "/b")}
        for topic, sequence, log, publish, raw in ROWS:
            writer.add_message(channels[topic], log_time_ns=log, publish_time_ns=publish, sequence=sequence, data=raw)
        writer.add_metadata("interop", {"scope": "wire fixture"})
        writer.finish()


def test_native_writer_is_readable_with_independent_indexes_and_crc(tmp_path):
    path = tmp_path / "native.mcap"
    write_native(path)
    with path.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        assert [(channel.topic, message.sequence, message.log_time, message.publish_time, message.data)
                for _, channel, message in reader.iter_messages(log_time_order=False)] == ROWS
        summary = reader.get_summary()
        assert summary.chunk_indexes and summary.metadata_indexes
        assert summary.statistics.message_count == len(ROWS)
        selected = list(reader.iter_messages(topics=["/a"], start_time=ROWS[2][2], end_time=ROWS[6][2]))
        assert [message.sequence for _, _, message in selected] == [ROWS[i][1] for i in (2, 4)]


def test_upstream_uncompressed_subset_keeps_exact_bytes_in_both_native_readers(tmp_path):
    path = tmp_path / "upstream.mcap"
    with path.open("wb") as stream:
        writer = Writer(stream, compression=CompressionType.NONE, index_types=IndexType.ALL,
                        chunk_size=150, enable_crcs=True, enable_data_crcs=True)
        writer.start(profile="r2b4-v3")
        channels = {topic: writer.register_channel(topic, "json", schema_id=0) for topic in ("/a", "/b")}
        for topic, sequence, log, publish, raw in ROWS:
            writer.add_message(channels[topic], log_time=log, publish_time=publish, sequence=sequence, data=raw)
        writer.add_metadata("interop", {"scope": "wire fixture"})
        writer.finish()
    reader = McapReader(path)
    assert reader.inspect(verify_chunks=True).valid
    assert [(row.topic, row.sequence, row.log_time_ns, row.publish_time_ns, row.data)
            for row in reader.iter_messages()] == ROWS
    capture = Capture.open(path)
    assert capture.summary["scan_status"] == "COMPLETE"
    assert [(row["topic"], row["sequence"], row["log_time_ns"], row["publish_time_ns"], base64.b64decode(row["payload_base64"]))
            for row in query(capture)] == ROWS


def test_independent_crc_check_rejects_payload_corruption_salvage_stays_partial(tmp_path):
    path = tmp_path / "corrupt.mcap"
    write_native(path)
    raw = bytearray(path.read_bytes())
    position = raw.index(b"interop payload 0")
    raw[position] ^= 1  # Preserve record framing and JSON syntax; violate chunk CRC.
    path.write_bytes(raw)
    with path.open("rb") as stream:
        with pytest.raises(CRCValidationError):
            list(make_reader(stream, validate_crcs=True).iter_messages())
    assert not McapReader(path).inspect(verify_chunks=True).valid
    salvaged = Capture.open(path)
    assert salvaged.summary["scan_status"] == "PARTIAL"
    assert salvaged.message_count() == len(ROWS)
