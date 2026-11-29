"""Source-order MCAP queries; all fields, identifiers and original bytes survive."""
from fnmatch import fnmatchcase

from .normalize import identifier_entries, leaves, samples
from .reader import Capture


def query(capture, *, topic=None, message_id=None, tick_id=None, layer=None, sensor=None,
          field=None, channel=None, sequence=None, source_offset=None, start_ns=None, end_ns=None, limit=100):
    if limit < 1:
        raise ValueError("limit must be positive")
    source = capture if isinstance(capture, Capture) else Capture.open(capture)
    if field is not None and not field.startswith("/") and field != "":
        field = "/" + field.replace(".", "/")
    def selected(row, _):
        return (all(value is None or row.get(key) == value for key, value in (
            ("topic", topic), ("message_id", message_id), ("channel_id", channel),
            ("sequence", sequence), ("source_offset", source_offset)))
            and (start_ns is None or row["log_time_ns"] >= start_ns)
            and (end_ns is None or row["log_time_ns"] <= end_ns))
    count = 0
    for row in source._sources(selected):
        payload = row.get("payload")
        wanted = [(kind, str(value)) for kind, value in (("tick", tick_id), ("layer", layer), ("sensor", sensor)) if value is not None]
        identifiers = set(identifier_entries(payload)) if wanted else set()
        if sensor is not None:
            identifiers.update(("sensor", sample["kind"]) for _, sample in samples(payload))
        if wanted and not set(wanted) <= identifiers:
            continue
        if field is not None and not (payload is not None and row["decode_status"] == "JSON" and any(fnmatchcase(path, field) for path, _ in leaves(payload))):
            continue
        yield row
        count += 1
        if count >= limit:
            return
