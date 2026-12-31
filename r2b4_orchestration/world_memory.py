"""Indexed long-term evidence for PublicWorld, not a second current world.

Only semantic changes enter this archive. Enqueue is bounded and does no I/O;
its caller's passive storage worker flushes batches. Queries page original
observations, never grant spatial validity, and never load the archive into RAM.
"""
from collections import OrderedDict, deque
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import threading

from .world_model import WorldEvent, retention_class, utc_query_ns, utc_text


class WorldMemoryArchive:
    MAX_PENDING = 256
    MAX_PENDING_BYTES = 1_048_576
    SAMPLE_NS = 300_000_000_000

    def __init__(self, path):
        self.path = Path(path)
        self._pending = deque()
        self._pending_bytes = 0
        self._recent = OrderedDict()
        self._lock = threading.Lock()
        self._writer_lock = threading.Lock()
        self.dropped = 0
        self.error = None

    def enqueue(self, event, *, size_bytes=None):
        observation = event.observation
        if not event.accepted or (retention_class(observation.domain) == "transient"
                and observation.domain not in {"observation", "person_position"}):
            return
        value = observation.value
        key = observation.entity_id, observation.attribute
        # Repeated detections are a sampled encounter, not a frame journal.
        sampled = observation.domain in {"object_landmark", "person_position", "observation"}
        signature = (observation.clock_epoch, observation.validity_scope,
                     tuple(value.get(k) for k in ("label", "state", "status", "tracker_generation", "vision_generation"))
                     if hasattr(value, "get") else value)
        if observation.domain == "observation":
            signature = observation.clock_epoch, observation.validity_scope, value
        point = tuple(value.get(k) for k in ("x_m", "y_m")) if hasattr(value, "get") else (None, None)
        with self._lock:
            previous = self._recent.get(key)
            if sampled and previous is not None:
                old_signature, old_point, old_ns = previous
                unchanged_point = (point == old_point or all(type(v) in (int, float) for v in (*point, *old_point))
                    and sum((a-b)**2 for a, b in zip(point, old_point)) <= .25**2)
                if (signature == old_signature and unchanged_point
                        and 0 <= observation.measurement_time_ns-old_ns < self.SAMPLE_NS):
                    return
            if size_bytes is None:
                size_bytes = len(json.dumps(event.to_jsonable(), separators=(",", ":")).encode())
            if (len(self._pending) >= self.MAX_PENDING
                    or self._pending_bytes+size_bytes > self.MAX_PENDING_BYTES):
                self.dropped += 1
                return
            self._pending.append((event, size_bytes))
            self._pending_bytes += size_bytes
            self._recent[key] = signature, point, observation.measurement_time_ns
            self._recent.move_to_end(key)
            while len(self._recent) > 256:
                self._recent.popitem(last=False)

    def seed(self, world):
        """Idempotently import legacy retained evidence, without inventing dates."""
        history = world.history()
        for event in history:
            self.enqueue(event)
        covered = {(event.observation.entity_id, event.observation.attribute) for event in history if event.accepted}
        for fact in world.snapshot().facts.values():
            if fact.observation is None or (fact.entity_id, fact.attribute) in covered:
                continue
            observation = fact.observation
            digest = sha256(json.dumps(observation.to_jsonable(), sort_keys=True).encode()).hexdigest()
            self.enqueue(WorldEvent("legacy:"+digest, 0, fact.world_revision, observation, True, "LEGACY_IMPORT"))

    def _connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path, timeout=1.)
        # Single small writer, bounded transactions. EXTRA also syncs the
        # rollback-journal directory entry (SQLite's documented power-loss mode).
        db.execute("PRAGMA synchronous=EXTRA")
        db.execute("PRAGMA cache_size=-512")
        if db.execute("PRAGMA user_version").fetchone()[0] not in {0, 1}:
            db.close()
            raise sqlite3.DatabaseError("unsupported semantic memory schema")
        if db.execute("PRAGMA user_version").fetchone()[0] == 0:
            db.execute("PRAGMA user_version=1")
        db.execute("CREATE TABLE IF NOT EXISTS memories ("
            "memory_sequence INTEGER PRIMARY KEY, event_key TEXT UNIQUE NOT NULL,"
            "entity_id TEXT NOT NULL, attribute TEXT NOT NULL, domain TEXT NOT NULL,"
            "measurement_utc_ns INTEGER, observation_utc_ns INTEGER, event_json TEXT NOT NULL)")
        db.execute("CREATE INDEX IF NOT EXISTS memory_dates ON memories(measurement_utc_ns, memory_sequence)")
        db.execute("CREATE INDEX IF NOT EXISTS memory_entities ON memories(entity_id, memory_sequence)")
        db.execute("CREATE INDEX IF NOT EXISTS memory_domains ON memories(domain, memory_sequence)")
        return db

    def flush(self):
        """Commit pending semantics; failure keeps the batch for a later retry."""
        with self._writer_lock:
            with self._lock:
                batch = tuple(self._pending)
            if not batch:
                return self.error is None
            try:
                with closing(self._connect()) as db, db:
                    for event, _ in batch:
                        observation = event.observation
                        payload = json.dumps(event.to_jsonable(), allow_nan=False, separators=(",", ":"), sort_keys=True)
                        # A crash can restore an older same-boot event counter;
                        # source observations distinguish those events safely.
                        identity = sha256(json.dumps(observation.to_jsonable(), sort_keys=True).encode()).hexdigest()
                        db.execute("INSERT OR IGNORE INTO memories(event_key,entity_id,attribute,domain,"
                            "measurement_utc_ns,observation_utc_ns,event_json) VALUES(?,?,?,?,?,?,?)",
                            (identity, observation.entity_id, observation.attribute, observation.domain,
                             observation.measurement_utc_ns, observation.observation_utc_ns, payload))
            except (OSError, sqlite3.Error, ValueError) as exc:
                self.error = "MEMORY_WRITE_FAILED:"+type(exc).__name__
                return False
            with self._lock:
                for _ in batch:
                    _, size = self._pending.popleft()
                    self._pending_bytes -= size
            self.error = None
            return True

    def status(self):
        with self._lock:
            return {"available": True, "pending": len(self._pending), "pending_bytes": self._pending_bytes,
                    "dropped": self.dropped,
                    "error": self.error, "date_source": "SYSTEM_UTC_CLOCK",
                    "integrity": "INCOMPLETE" if self.dropped or self.error else "OK",
                    "source": "PUBLIC_WORLD_SEMANTIC_ARCHIVE"}

    def query(self, query):
        clauses, args = ["memory_sequence > ?"], [query.after_sequence]
        for name in ("entity_id", "attribute", "domain"):
            if getattr(query, name) is not None:
                clauses.append(name+" = ?")
                args.append(getattr(query, name))
        for value, comparison in ((query.since_utc, ">="), (query.until_utc, "<")):
            if value is not None:
                clauses.append("measurement_utc_ns "+comparison+" ?")
                args.append(utc_query_ns(value))
        if not self.path.exists():
            return (), False, self.status()
        try:
            # Queries do not flush, create tables, or hold the production lock.
            with closing(sqlite3.connect(self.path.resolve().as_uri()+"?mode=ro", uri=True, timeout=.2)) as db:
                db.execute("PRAGMA cache_size=-512")
                rows = db.execute("SELECT memory_sequence,event_json FROM memories WHERE "
                    + " AND ".join(clauses)+" ORDER BY memory_sequence LIMIT ?", (*args, query.limit+1)).fetchall()
            result = []
            used_bytes = 0
            for sequence, payload in rows[:query.limit]:
                used_bytes += len(payload.encode()) + 512
                if used_bytes > 512 * 1024:
                    break  # Keep SDK replies below the existing wire budget.
                event = json.loads(payload)
                observation = event["observation"]
                result.append({"memory_sequence": sequence, "memory_view": "HISTORICAL_EVENT",
                    "measurement_utc": utc_text(observation.get("measurement_utc_ns")),
                    "observation_utc": utc_text(observation.get("observation_utc_ns")),
                    "date_status": "SYSTEM_CLOCK" if observation.get("measurement_utc_ns") is not None else "UNDATED",
                    "event": event})
            status = self.status()
            status["next_after_sequence"] = result[-1]["memory_sequence"] if result else query.after_sequence
            return tuple(result), len(rows) > len(result), status
        except (OSError, sqlite3.Error, ValueError, OverflowError) as exc:
            return (), False, {**self.status(), "error": "MEMORY_QUERY_FAILED:"+type(exc).__name__,
                               "integrity": "INCOMPLETE"}
