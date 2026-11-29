"""Bounded historical visit and strategy outcome memory; no geometry owner."""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

from .world_model import _freeze, _jsonable


@dataclass(frozen=True, slots=True)
class SpatialCoverage:
    map_id: str
    entity_id: str
    frame_id: str
    source_clock_epoch: str
    source_runtime_pid: int
    source_generation: int
    source_map_revision: int | str | None
    source_sequence: int | None
    source_revision: int | str | None
    last_visit_ns: int | None
    last_observation_ns: int
    confidence: float
    source: str
    lineage: object
    last_attempt_ns: int | None = None
    attempt_outcome: str | None = None
    cooldown_until_ns: int | None = None
    last_attempt_behavior_id: str | None = None
    last_attempt_command_id: str | None = None

    def to_jsonable(self):
        return {**{name: getattr(self, name) for name in self.__dataclass_fields__},
                "lineage": _jsonable(self.lineage), "freshness": "HISTORICAL_KNOWLEDGE",
                "motion_authority": False}

    @classmethod
    def from_jsonable(cls, value):
        if not isinstance(value, Mapping):
            raise ValueError("invalid spatial coverage")
        item = {key: value[key] for key in cls.__dataclass_fields__}
        for key in ("map_id", "entity_id", "frame_id", "source_clock_epoch", "source"):
            if not isinstance(item[key], str) or not 0 < len(item[key]) <= 256:
                raise ValueError("invalid spatial coverage identity")
        for key in ("source_runtime_pid", "source_generation", "last_observation_ns"):
            if type(item[key]) is not int or item[key] < 0:
                raise ValueError("invalid spatial coverage lineage")
        for key in ("last_visit_ns", "last_attempt_ns", "cooldown_until_ns"):
            if item[key] is not None and (type(item[key]) is not int or item[key] < 0):
                raise ValueError("invalid spatial coverage time")
        sequence = item["source_sequence"]
        if sequence is not None and (type(sequence) is not int or sequence < 0):
            raise ValueError("invalid spatial source sequence")
        for key in ("source_map_revision", "source_revision"):
            revision = item[key]
            if revision is not None and not (type(revision) is int and revision >= 0
                    or isinstance(revision, str) and 0 < len(revision) <= 256):
                raise ValueError("invalid spatial map revision")
        confidence = item["confidence"]
        if type(confidence) not in (int, float) or not math.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError("invalid spatial coverage confidence")
        outcome = item["attempt_outcome"]
        if outcome is not None and outcome not in {"ACTIVE", "COMPLETED", "FAILED", "CANCELLED"}:
            raise ValueError("invalid spatial attempt outcome")
        for key in ("last_attempt_behavior_id", "last_attempt_command_id"):
            if item[key] is not None and (not isinstance(item[key], str) or not 0 < len(item[key]) <= 256):
                raise ValueError("invalid spatial attempt identity")
        item["lineage"] = _freeze(item["lineage"])
        return cls(**item)
