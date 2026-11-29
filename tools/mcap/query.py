"""Source-order MCAP queries; all fields, identifiers and original bytes survive."""
from fnmatch import fnmatchcase

from .normalize import identifier_entries, leaves, samples
from .reader import Capture


def query(capture, *, topic=None, message_id=None, tick_id=None, layer=None, sensor=None,
          field=None, channel=None, sequence=None, source_offset=None, start_ns=None, end_ns=None, limit=100,
          select_fields=None, include_raw=True, after_message_id=None):
    if limit < 1:
        raise ValueError("limit must be positive")
    source = capture if isinstance(capture, Capture) else Capture.open(capture)
    if field is not None and not field.startswith("/") and field != "":
        field = "/" + field.replace(".", "/")
    if select_fields is not None:
        if not isinstance(select_fields, (list, tuple)) or not select_fields or any(not isinstance(item, str) for item in select_fields):
            raise ValueError("select_fields must be a non-empty list of field globs")
        select_fields = [item if item.startswith("/") or item == "" else "/" + item.replace(".", "/") for item in select_fields]
    if type(include_raw) is not bool:
        raise ValueError("include_raw must be a boolean")
    if after_message_id is not None and not isinstance(after_message_id, str):
        raise ValueError("after_message_id must be a message id")
    def selected(row, _):
        return ((after_message_id is None or row["message_id"] > after_message_id)
            and all(value is None or row.get(key) == value for key, value in (
            ("topic", topic), ("message_id", message_id), ("channel_id", channel),
            ("sequence", sequence), ("source_offset", source_offset)))
            and (start_ns is None or row["log_time_ns"] >= start_ns)
            and (end_ns is None or row["log_time_ns"] <= end_ns))
    count = 0
    for row in source._sources(selected, include_raw=include_raw):
        payload = row.get("payload")
        wanted = [(kind, str(value)) for kind, value in (("tick", tick_id), ("layer", layer), ("sensor", sensor)) if value is not None]
        identifiers = set(identifier_entries(payload)) if wanted else set()
        if sensor is not None:
            identifiers.update(("sensor", sample["kind"]) for _, sample in samples(payload))
        if wanted and not set(wanted) <= identifiers:
            continue
        if field is not None and not (payload is not None and row["decode_status"] == "JSON" and any(fnmatchcase(path, field) for path, _ in leaves(payload))):
            continue
        if select_fields is not None:
            row = {key: value for key, value in row.items() if key != "payload"}
            row["selected_fields"] = {path: value for path, value in leaves(payload)
                                      if any(fnmatchcase(path, pattern) for pattern in select_fields)} if row["decode_status"] == "JSON" else {}
        yield row
        count += 1
        if count >= limit:
            return
