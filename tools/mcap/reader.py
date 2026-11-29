"""Read-only diagnostic projections over the original MCAP.

Only message locators and small census data are indexed. Payloads stay in MCAP;
iteration decodes one message at a time with at most one cached chunk. A partial
scan is useful evidence, independently of canonical capture/replay eligibility.
"""
from __future__ import annotations

import base64
from collections import Counter, OrderedDict
from copy import deepcopy
from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
import io
import json
import os
from pathlib import Path
import re
import struct

from .decode import decode
from .normalize import leaves, views
from .records import CHUNK, Cursor
from .scanner import Scanner


class CaptureError(RuntimeError):
    pass


def _stat(info):
    return [info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns]


def snapshot_sha256(path, size):
    digest = hashlib.sha256()
    remaining = size
    with Path(path).open("rb") as stream:
        while remaining:
            block = stream.read(min(1 << 20, remaining))
            if not block:
                raise CaptureError("MCAP is shorter than the verified snapshot")
            digest.update(block)
            remaining -= len(block)
    return digest.hexdigest()


def decompress(raw, compression):
    if not compression:
        return raw
    if compression == "zstd":
        import zstandard
        with zstandard.ZstdDecompressor().stream_reader(io.BytesIO(raw)) as stream:
            return stream.read()
    if compression == "lz4":
        import lz4.frame
        return lz4.frame.decompress(raw)
    raise CaptureError(f"unsupported MCAP compression: {compression}")


@dataclass(frozen=True, slots=True)
class ViewRow:
    view: str
    message_id: str
    source_pointer: str
    topic: str | None
    log_time_ns: int
    tick_id: object | None
    payload: object

    def as_dict(self):
        return {name: getattr(self, name) for name in self.__slots__}


class Capture:
    @classmethod
    def open(cls, path: str | Path, *, verification="full"):
        if verification != "full":
            raise ValueError("MCAP verification must be 'full'")
        raw = Path(path).expanduser().absolute()
        if raw.is_symlink() or not raw.is_file():
            raise CaptureError(f"capture must be a regular, non-symlink MCAP file: {raw}")
        self = cls()
        self.root = raw.resolve()
        self._messages = []
        self._views = Counter()
        self._fields = Counter()
        self._topics = Counter()
        self._times = {}
        self._json_count = 0
        self._chunk_offset = None
        self._chunk_records = None
        # One shared chunk and a small decoded working set, never a run of payloads.
        self._decoded = OrderedDict()
        self._decoded_bytes = 0
        self._read_session_depth = 0

        def message(row, payload_bytes):
            status, payload = decode(payload_bytes) if row["message_encoding"] == "json" else ("BINARY", None)
            row["decode_status"] = status
            row.pop("payload_base64")
            names = set()
            if status == "JSON":
                self._json_count += 1
                source = {**row, "payload": payload}
                for name, _, _ in views(source):
                    self._views[name] += 1
                    names.add(name)
                # Count exact paths without retaining values or dense per-message postings.
                for pointer, _ in leaves(payload):
                    self._fields[pointer] += 1
            self._messages.append((row, frozenset(names)))
            topic, timestamp = row["topic"], row["log_time_ns"]
            self._topics[topic or "<unknown>"] += 1
            count, first, last = self._times.get(topic, (0, timestamp, timestamp))
            self._times[topic] = (count + 1, min(first, timestamp), max(last, timestamp))

        try:
            self.integrity = Scanner(self.root, on_message=message).scan()
            self._identity = self.integrity["source_stat_before"]
            self._verified_stat = self._identity
            self._check_source(verify_hash=True)
        except (OSError, ValueError, RuntimeError) as exc:
            raise CaptureError(str(exc)) from exc
        status = "COMPLETE" if self.integrity["source_integrity"] == "COMPLETE" else "PARTIAL"
        self.summary = {
            "schema": "R2B4_MCAP_SUMMARY", "scan_status": status,
            "source_integrity": self.integrity["source_integrity"],
            "source": {"path": str(self.root), "snapshot_size": self._identity[2],
                       "sha256": self.integrity["source_snapshot_sha256"], "hash_scope": "snapshot_prefix"},
        }
        self.summary["self_sha256"] = hashlib.sha256(json.dumps(
            self.summary, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
        total = len(self._messages)
        self.coverage = {
            "messages": {"recovered": total, "json_decoded": self._json_count,
                         "quarantined": total - self._json_count},
            "normalized_views": sum(self._views.values()),
            "byte_ranges": self.integrity["byte_ranges"],
            "invariants": {"all_recovered_messages_accounted_for": total == self.integrity["recovered_messages"]},
        }
        self.verification = {"status": "PASS", "scope": "MCAP_SNAPSHOT_SCAN",
                             "source_checked": True, "scan_status": status,
                             "messages": total, "quarantined": total - self._json_count}
        self._ordered_messages = sorted(self._messages,
            key=lambda item: (item[0]["log_time_ns"], item[0]["message_id"]))
        return self

    def _check_source(self, *, verify_hash=False):
        current = _stat(self.root.stat())
        if self.root.is_symlink() or current[:2] != self._identity[:2] or current[2] < self._identity[2]:
            raise CaptureError("MCAP changed since the verified scan; reopen the capture")
        if verify_hash or current != self._verified_stat:
            if snapshot_sha256(self.root, self._identity[2]) != self.integrity["source_snapshot_sha256"]:
                raise CaptureError("MCAP changed since the verified scan; reopen the capture")
            self._verified_stat = current
        self.integrity["source_size_now"] = current[2]
        self.integrity["source_changed_since_snapshot"] = current != self._identity

    @contextmanager
    def read_session(self):
        """Share verification within one analysis, verify again before publication.

        Stats alone cannot detect a same-size edit within a filesystem timestamp
        quantum. A completed session therefore always re-hashes the prefix.
        Callers must not publish a verified result until this context exits.
        """
        outer = self._read_session_depth == 0
        if outer:
            self._check_source(verify_hash=True)
        self._read_session_depth += 1
        try:
            yield self
        finally:
            self._read_session_depth -= 1
            if outer:
                self._check_source(verify_hash=True)

    def _sources(self, selected=None, *, messages=None, include_raw=True,
                 cache_decoded=False, raw_offset=0, raw_limit_bytes=None):
        # A session shares its opening/closing hashes. Independent reads still
        # force verification, including on coarse-timestamp filesystems.
        self._check_source(verify_hash=self._read_session_depth == 0)
        with self.root.open("rb") as stream:
            opened = _stat(os.fstat(stream.fileno()))
            if opened[:2] != self._identity[:2] or opened[2] < self._identity[2]:
                raise CaptureError("MCAP changed before reading")
            for row, names in self._messages if messages is None else messages:
                if selected is not None and not selected(row, names):
                    continue
                offset = row.get("chunk_offset")
                if offset is None or row["source_offset"] != offset:
                    stream.seek(row["source_offset"] + 9 + 22)
                    raw = stream.read(row["payload_size"])
                else:
                    if self._chunk_offset != offset:
                        stream.seek(offset)
                        header = stream.read(9)
                        if len(header) != 9 or header[0] != CHUNK:
                            raise CaptureError("invalid chunk locator")
                        body = stream.read(min(struct.unpack_from("<Q", header, 1)[0], self._identity[2] - offset - 9))
                        cursor = Cursor(body)
                        cursor.unpack("<QQQI")
                        compression = cursor.string()
                        size = cursor.unpack("<Q")[0]
                        self._chunk_records = decompress(body[cursor.pos:cursor.pos + size], compression)
                        self._chunk_offset = offset
                    start = row["nested_offset"] + 9 + 22
                    raw = self._chunk_records[start:start + row["payload_size"]]
                if len(raw) != row["payload_size"] or hashlib.sha256(raw).hexdigest() != row["payload_sha256"]:
                    raise CaptureError("MCAP payload no longer matches verified source")
                cached = self._decoded.get(row["message_id"]) if cache_decoded else None
                if cached is not None:
                    self._decoded.move_to_end(row["message_id"])
                    status, payload, _ = cached
                else:
                    status, payload = decode(raw) if row["message_encoding"] == "json" else ("BINARY", None)
                    if cache_decoded and len(raw) <= 1 << 20:
                        while self._decoded and (len(self._decoded) >= 8 or self._decoded_bytes + len(raw) > 1 << 20):
                            _, (_, _, removed_size) = self._decoded.popitem(last=False)
                            self._decoded_bytes -= removed_size
                        self._decoded[row["message_id"]] = (status, payload, len(raw))
                        self._decoded_bytes += len(raw)
                if status != row["decode_status"]:
                    raise CaptureError("MCAP decoding changed since scan")
                self._check_source()
                result = {**row, **({"payload": payload} if status == "JSON" else {})}
                if include_raw:
                    selected_raw = raw[raw_offset:] if raw_limit_bytes is None else raw[raw_offset:raw_offset + raw_limit_bytes]
                    result["payload_base64"] = base64.b64encode(selected_raw).decode("ascii")
                    if raw_limit_bytes is not None:
                        result["raw_range"] = {"offset_bytes": raw_offset, "returned_bytes": len(selected_raw),
                            "total_bytes": len(raw), "next_offset_bytes": raw_offset + len(selected_raw)
                            if raw_offset + len(selected_raw) < len(raw) else None}
                yield result
            self._check_source(verify_hash=self._read_session_depth == 0)

    @staticmethod
    def _validate_view(view):
        if not view or view.startswith("/") or ".." in Path(view).parts or not re.fullmatch(r"[A-Za-z0-9_./-]+", view):
            raise ValueError(f"invalid view name: {view!r}")
        return view

    def view_names(self):
        return tuple(sorted(self._views))

    def has_view(self, view):
        return self._validate_view(view) in self._views

    def view_count(self, view):
        return self._views[self._validate_view(view)]

    def view_counts(self):
        return dict(sorted(self._views.items()))

    def iter_view(self, view, *, start_ns=None, end_ns=None, limit=None):
        self._validate_view(view)
        if limit is not None and limit < 1:
            raise ValueError("limit must be positive")
        selected = lambda row, names: (view in names
            and (start_ns is None or row["log_time_ns"] >= start_ns)
            and (end_ns is None or row["log_time_ns"] <= end_ns))
        # Match the previous diagnostic ordering, including out-of-order topics.
        count = 0
        for source in self._sources(selected, messages=self._ordered_messages,
                                    include_raw=False, cache_decoded=True):
            payload = source.get("payload")
            tick_id = payload.get("tick_id") if isinstance(payload, dict) else None
            for name, pointer, value in sorted(views(source), key=lambda item: item[1]):
                if name == view:
                    # Callers own their projection; mutating a view must not
                    # alter another view or the internal decoded working set.
                    yield ViewRow(view, source["message_id"], pointer, source["topic"], source["log_time_ns"], tick_id, deepcopy(value))
                    count += 1
                    if limit is not None and count >= limit:
                        return

    def source_message(self, message_id, *, include_raw=True, raw_offset=0, raw_limit_bytes=None):
        if type(raw_offset) is not int or raw_offset < 0:
            raise ValueError("raw_offset must be a non-negative integer")
        if raw_limit_bytes is not None and (type(raw_limit_bytes) is not int or raw_limit_bytes < 1):
            raise ValueError("raw_limit_bytes must be a positive integer")
        with self.read_session():
            return next(self._sources(lambda row, _: row["message_id"] == message_id,
                include_raw=include_raw, raw_offset=raw_offset, raw_limit_bytes=raw_limit_bytes), None) or self._missing(message_id)

    @staticmethod
    def _missing(message_id):
        raise KeyError(f"unknown MCAP message_id: {message_id}")

    def topic_counts(self):
        return dict(sorted(self._topics.items()))

    def message_count(self):
        return len(self._messages)

    def message_time_bounds(self):
        if not self._times:
            return None, None
        return min(value[1] for value in self._times.values()), max(value[2] for value in self._times.values())

    def topic_rate_hz(self, topic):
        count, first, last = self._times.get(topic, (0, 0, 0))
        return (count - 1) * 1e9 / (last - first) if count > 1 and last > first else None

    def view_alignment(self, names):
        names = tuple(self._validate_view(name) for name in names)
        counts = {name: sum(name in views for _, views in self._messages) for name in names}
        return {"views": list(names), "per_view_messages": counts,
                "common_messages": sum(set(names) <= views for _, views in self._messages) if names else 0}

    def field_census(self, *, prefix=None):
        return {path: count for path, count in sorted(self._fields.items()) if prefix is None or path.startswith(prefix)}

    def inspect(self):
        return {**self.summary, "messages": self.message_count(), "verification": self.verification, "coverage": self.coverage,
                "integrity": self.integrity, "topics": self.topic_counts(), "views": self.view_counts()}
