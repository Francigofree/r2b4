"""Optional map codecs and closed-tick replay without sensor-owner capture."""
from dataclasses import replace
import math
import os
import queue
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from rig import ROOT, healthy_localization, resolved_config
from test_flight_recorder import closed_stop_record
from tools.mcap.reader import Capture
from tools.mcap.query import query
from tools.mcap.verify import verify
from v3.adapters import process_lidar_port
from v3.adapters.native_lidar_port import NativeRawLidarSnapshot
from v3.adapters.rplidar_c1 import RplidarPoint
from v3.mcap_capture import EVENT_TOPIC, RAW_LIDAR_TOPIC, McapCaptureConfig
from v3.mcap_reader import McapReader, McapReadError
from v3.navigation_map_capture import (
    NAVIGATION_MAP_MAX_POINTS, NAVIGATION_MAP_TOPIC, navigation_map_observation,
    validate_navigation_map,
)
from v3.process_sidecars import ProcessMcapCaptureSession


def _grid_record(*, missing=False, empty=False):
    from v3.contracts import CostmapCell, LOCAL_FRAME_ID, RobotEstimate, RollingLocalCostmap, WorldSnapshot
    from v3.engine import LayerRecord

    record = closed_stop_record()
    context = record.inputs.context
    estimate = RobotEstimate(context, LOCAL_FRAME_ID, 0., 0., 0., 0., 0., (0.,) * 25,
                             localization_quality=healthy_localization(generation=7))
    cells = () if empty else (CostmapCell(-4, 2, 1), CostmapCell(3, -7, 4), CostmapCell(9, 0, 2))
    grid = None if missing else RollingLocalCostmap(LOCAL_FRAME_ID, 73, .05, 2.5, cells, 91, 40_000_000)
    world = WorldSnapshot(context, LOCAL_FRAME_ID, 61, (), 0, grid)
    # The device-free STOP helper ends at L2 without sensor evidence. Supply
    # explicit typed completed L3/L4 outputs for this capture-boundary fixture.
    layers = record.result.trace.layers[:-1] + (
        LayerRecord("L3", estimate), LayerRecord("L4", world), record.result.trace.layers[-1])
    return replace(record, result=replace(record.result, trace=replace(record.result.trace, layers=layers))), grid


def _retime_record(record, tick, stamp):
    from v3.contracts import TickContext

    context = TickContext(tick, stamp)
    inputs = replace(record.inputs, context=context,
        raw_devices=replace(record.inputs.raw_devices, context=context),
        command=replace(record.inputs.command, context=context, expiry_tick=tick), planner_input=None,
        navigation_input=(replace(record.inputs.navigation_input, context=context)
                          if record.inputs.navigation_input is not None else None))
    layers = tuple(replace(row, output=replace(row.output, context=context))
                   for row in record.result.trace.layers)
    return replace(record, inputs=inputs, result=replace(record.result,
        final_actuation=replace(record.result.final_actuation, context=context),
        trace=replace(record.result.trace, context=context, layers=layers)))


def _scan(sequence, measured, *, health="OK", count=360):
    end = measured + 40_000_000
    return NativeRawLidarSnapshot(sequence, end / 1e9, measured - 40_000_000,
        end, measured, health,
        tuple(RplidarPoint(i * 360. / count, 1. + (i % 3) * .1, 10)
              for i in range(count)), {}, observed_monotonic_ns=end + 10_000_000)


def _map(scan):
    compact = process_lidar_port._wire_control_raw(scan, minimum_range_m=.08,
        maximum_range_m=3., maximum_points=NAVIGATION_MAP_MAX_POINTS)
    return navigation_map_observation(scan, compact[6], minimum_range_m=.08,
        maximum_range_m=3., x_offset_m=-.005, y_offset_m=.012)


def _events(path):
    rows = list(McapReader(path).iter_json_messages(topics=[EVENT_TOPIC]))
    integrity = next(row["integrity"] for _, row in rows
                     if row.get("event_type") == "capture_finalized")
    return rows, integrity


def test_observation_hard_96_bound_and_invalid_lineage_fail_closed():
    scan = _scan(1, 1_100_000_000)
    points = tuple((point.angle_deg, point.distance_m, point.quality) for point in scan.raw_scan)
    observation = navigation_map_observation(scan, points, minimum_range_m=.08,
        maximum_range_m=3., x_offset_m=-.005, y_offset_m=0.)
    assert len(observation["points_xy_m"]) == 96
    for bad in ({**observation, "points_xy_m": ((1., 0.),) * 97},
                {**observation, "measurement_monotonic_ns": scan.scan_end_monotonic_ns + 1},
                {**observation, "motion_authority": True},
                {**observation, "points_xy_m": ((float("nan"), 0.),)}):
        with pytest.raises(ValueError):
            validate_navigation_map(bad)


def test_closed_tick_replay_needs_no_lidar_owner_or_raw_capture_lane(tmp_path):
    from v3.replay import replay_capture
    control = resolved_config().runtime.composition.live_control.control
    session = ProcessMcapCaptureSession("closed-ticks", tmp_path/"closed.mcap",
        configuration={"production_control": control}, project_root=tmp_path,
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=50, raw_lidar_requested=False))
    session.start()
    session.observe(closed_stop_record())
    path = session.finalize(SimpleNamespace(status=0))
    _, integrity = _events(path)
    assert integrity["complete"] and integrity["replay_complete"]
    assert not integrity["raw_evidence_requested"] and not integrity["raw_evidence_complete"]
    assert not list(McapReader(path).iter_json_messages(topics=[RAW_LIDAR_TOPIC]))
    replay = replay_capture(path, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


@pytest.mark.parametrize("case", ("occupied", "empty", "missing"))
def test_optional_native_grid_codec_preserves_actual_cells(case):
    from v3.local_costmap_capture import pack_local_costmap, unpack_local_costmap
    record, grid = _grid_record(missing=case == "missing", empty=case == "empty")
    packed = pack_local_costmap(record)
    assert type(packed.cells) is bytes
    decoded = unpack_local_costmap(packed)
    assert decoded["available"] is (case != "missing")
    assert decoded["occupied_cells"] == ([] if grid is None else
        [[c.grid_x, c.grid_y, c.observation_count] for c in grid.occupied_cells])


@pytest.mark.parametrize("kind", ("direct", "process"))
def test_ten_hz_capture_packs_at_most_five_physical_grid_buckets_even_with_forced_faults(tmp_path, monkeypatch, kind):
    from v3 import process_sidecars
    from v3.contracts import LifecycleState, TickContext
    from v3.execution import WriterFailureRecord
    from v3.local_costmap_capture import LOCAL_COSTMAP_TOPIC, pack_local_costmap
    import v3_process_runtime

    packed, enqueued = [], []

    def counted(record):
        packed.append(record.inputs.context if getattr(record, "inputs", None) is not None else record.context)
        return pack_local_costmap(record)

    module = process_sidecars if kind == "process" else v3_process_runtime
    cls = module.ProcessMcapCaptureSession if kind == "process" else module.McapCaptureSession
    monkeypatch.setattr(module, "pack_local_costmap", counted)
    session = cls(kind, tmp_path / (kind + ".mcap"), configuration={}, project_root=tmp_path,
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=10, navigation_map_hz=5))
    if kind == "process":
        monkeypatch.setattr(ProcessMcapCaptureSession, "_send",
            lambda self, key, value: enqueued.append((key, value)) or True)
        # Exercise the passive worker's projection/cadence directly; normal
        # publication only transfers the immutable reference to that worker.
        monkeypatch.setattr(ProcessMcapCaptureSession, "_enqueue",
            lambda self, key, value: self._dispatch(key, value))
    else:
        subscription = session.hub.subscribe_reliable("cadence-test", capacity=64, required=True)
    record, _ = _grid_record()
    anchor = record.inputs.context.monotonic_ns // 1_000_000_000 * 1_000_000_000
    for tick, offset in enumerate((0, 50_000_000, 100_000_000, 150_000_000, 200_000_000, 250_000_000)):
        context = TickContext(tick, anchor + offset)
        session.observe(_retime_record(record, tick, context.monotonic_ns))
        session.observe(WriterFailureRecord(context, LifecycleState.IDLE, "OFFLINE_TEST", None))
    assert [context.monotonic_ns for context in packed] == [anchor, anchor + 200_000_000]
    if kind == "process":
        assert len(enqueued) == 12
        assert sum(key == "behavior_with_map" for key, _ in enqueued) == 2
        assert all(type(value[1].cells) is bytes for key, value in enqueued if key == "behavior_with_map")
    else:
        frames = subscription.drain()
        assert sum(frame.topic == LOCAL_COSTMAP_TOPIC for frame in frames) == 2
        assert sum(frame.topic == "v3.capture_record" for frame in frames) == 12
        session.hub.close()


@pytest.mark.parametrize("kind", ("direct", "process"))
@pytest.mark.parametrize("hz", (5, 50))
def test_grid_packer_is_never_called_without_sampled_map_demand(tmp_path, monkeypatch, kind, hz):
    from v3 import process_sidecars
    import v3_process_runtime

    module = process_sidecars if kind == "process" else v3_process_runtime
    cls = module.ProcessMcapCaptureSession if kind == "process" else module.McapCaptureSession
    monkeypatch.setattr(module, "pack_local_costmap",
        lambda record: pytest.fail("grid packing without sampled map demand"))
    session = cls(kind, tmp_path / (kind + ".mcap"), configuration={}, project_root=tmp_path,
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=hz, navigation_map_hz=0))
    if kind == "process":
        monkeypatch.setattr(ProcessMcapCaptureSession, "_send", lambda *args: True)
        monkeypatch.setattr(ProcessMcapCaptureSession, "_enqueue",
            lambda self, key, value: self._dispatch(key, value))
    session.observe(closed_stop_record())
    if kind == "direct":
        session.hub.close()
