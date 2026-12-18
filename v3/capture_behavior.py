"""Small immutable system-behavior observations for sampled capture.

Projection is shallow and performed only for requested capture ticks, before
IPC. Raw sensor values, costmap cells and rollout geometry are never walked or
retained. A compact, already closed decision replay sample can be passed by
reference; its encoding remains a consumer responsibility.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

from .capture_encoding import encode_value
from .contracts import TickContext
from .execution import CaptureRecord, EdgeFaultRecord, ExecutionRecord, WriterFailureRecord


@dataclass(frozen=True, slots=True)
class BehaviorFields:
    values: tuple[tuple[str, object], ...]


@dataclass(frozen=True, slots=True)
class DecisionReplaySample:
    """One decision's original closed inputs and state immediately before it.

    Successive samples are independent. Omitted control ticks are neither
    interpolated nor reconstructed by carrying the previous sample's state.
    The producer owns the bounded immutable contract of these three values.
    """

    inputs: object
    state_before: object
    expected: object


@dataclass(frozen=True, slots=True)
class BehaviorCaptureRecord:
    context: TickContext
    record_type: str
    inputs: BehaviorFields
    layers: tuple[tuple[str, BehaviorFields], ...]
    fault_layer: str | None
    trigger_reason: str | None
    edge_fault: BehaviorFields | None = None
    writer_failure: BehaviorFields | None = None
    evidence: tuple[object, ...] = ()
    replay_sample: DecisionReplaySample | None = None
    stage_order: tuple[str, ...] | None = None


def _fields(value: object, *, omit: tuple[str, ...] = (),
            extra: tuple[tuple[str, object], ...] = ()) -> BehaviorFields:
    return BehaviorFields(tuple(
        (field.name, getattr(value, field.name))
        for field in fields(value) if field.name not in omit
    ) + extra)


def _layer_fields(layer: str, value: object) -> BehaviorFields:
    if layer == "L1":
        return _fields(value, omit=("samples",), extra=(("sample_count", len(value.samples)),))
    if layer == "L2":
        return _fields(value, omit=("accepted",), extra=(("accepted_count", len(value.accepted)),))
    if layer == "L4":
        costmap = value.local_costmap
        return _fields(value, omit=("obstacle_tracks", "local_costmap", "global_visited_cells"), extra=(
            ("obstacle_track_count", len(value.obstacle_tracks)),
            ("global_visited_cell_count", len(value.global_visited_cells)),
            ("latest_global_visit", value.global_visited_cells[-1] if value.global_visited_cells else None),
            ("local_costmap", None if costmap is None else _fields(
                costmap, omit=("occupied_cells",),
                extra=(("occupied_cell_count", len(costmap.occupied_cells)),))),
        ))
    if layer == "L6":
        return _fields(value, omit=("route", "trajectory_candidates"), extra=(
            ("route_waypoint_count", len(value.route)),
            ("trajectory_candidate_count", len(value.trajectory_candidates)),
        ))
    if layer == "L7":
        trajectory = value.trajectory
        return _fields(value, omit=("trajectory",), extra=(
            ("trajectory", None if trajectory is None else _fields(
                trajectory, omit=("samples",),
                extra=(("sample_count", len(trajectory.samples)),))),
        ))
    # Pose/covariance, mission, requested/constrained motion, wheels and final
    # actuation are already small immutable system-state values.
    return _fields(value)


def project_behavior_record(record: CaptureRecord) -> BehaviorCaptureRecord:
    """Retain behavior and lineage without copying any sensor/geometry payload."""
    closed = getattr(record, "inputs", None)
    context = closed.context if closed is not None else record.context
    raw = closed.raw_devices if closed is not None else record.raw_devices
    inputs = BehaviorFields((
        ("context", context),
        ("lifecycle", closed.lifecycle if closed is not None else record.lifecycle),
        ("command", closed.command if closed is not None else None),
        # Completed external velocity is already a bounded scalar contract.
        # Preserve its original target/time lineage in low-rate observations.
        ("navigation_input", closed.navigation_input if closed is not None else None),
        ("raw_devices", BehaviorFields((
            ("device_health", raw.device_health if raw is not None else ()),
        ))),
    ))
    if isinstance(record, WriterFailureRecord):
        return BehaviorCaptureRecord(
            context, "system_behavior_tick", inputs, (), "L12", record.reason,
            writer_failure=BehaviorFields((
                ("reason", record.reason), ("attempted_actuation", record.attempted_actuation),
            )),
        )
    result = record.result
    fault = result.trace.fault_layer
    trigger = None
    edge = None
    if isinstance(record, EdgeFaultRecord):
        trigger = record.reason
        edge = BehaviorFields((("reason", record.reason), ("fault_layer", record.fault_layer)))
    elif fault is not None or result.final_actuation.safety_decision.value == "FAULT":
        trigger = result.final_actuation.reason or fault or "FAULT"
    return BehaviorCaptureRecord(
        context, "system_behavior_tick", inputs,
        tuple((layer.layer, _layer_fields(layer.layer, layer.output)) for layer in result.trace.layers),
        fault, trigger, edge_fault=edge,
        evidence=record.evidence if isinstance(record, ExecutionRecord) else (),
        replay_sample=record.replay_sample if isinstance(record, ExecutionRecord) else None,
        stage_order=getattr(result.trace, "stage_order", None),
    )


def _encode_fields(value: BehaviorFields, *, compact_data_fields: bool = False) -> dict[str, object]:
    def encode(item: object) -> object:
        if isinstance(item, BehaviorFields):
            return _encode_fields(item, compact_data_fields=compact_data_fields)
        if isinstance(item, tuple):
            return [encode(child) for child in item]
        return encode_value(item, compact_data_fields=compact_data_fields)

    return {
        name: encode(item)
        for name, item in value.values
    }


def encode_behavior_record(record: BehaviorCaptureRecord, *, compact_data_fields: bool = False) -> dict[str, object]:
    def encode(value: BehaviorFields) -> dict[str, object]:
        return _encode_fields(value, compact_data_fields=compact_data_fields)

    expected = {
        "fault_layer": record.fault_layer,
        "layers": {name: encode(value) for name, value in record.layers},
    }
    if record.stage_order is not None:
        expected["stage_order"] = list(record.stage_order)
    if record.writer_failure is not None:
        expected["writer_failure"] = encode(record.writer_failure)
    row = {
        "record_type": record.record_type,
        "tick_id": record.context.tick_id,
        "monotonic_ns": record.context.monotonic_ns,
        "inputs": encode(record.inputs),
        "expected": expected,
    }
    if record.edge_fault is not None:
        row["edge_fault"] = encode(record.edge_fault)
    if record.evidence:
        row["tick_evidence"] = encode_value(record.evidence, compact_data_fields=compact_data_fields)
    if record.replay_sample is not None:
        if not isinstance(record.replay_sample, DecisionReplaySample):
            raise TypeError("replay_sample must be DecisionReplaySample")
        row["sample_replay"] = encode_value(record.replay_sample,
            compact_data_fields=compact_data_fields)
    return row
