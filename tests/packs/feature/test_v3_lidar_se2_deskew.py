"""Independent moving-wall truth and fail-closed production geometry routing."""
from dataclasses import replace
import math
import multiprocessing
import queue
import threading

import pytest

from rig import resolved_config
from v3.adapters.lidar_deskew import se2_deskew_points
from v3.adapters.native_lidar_port import (
    NativeLidarPort, NativeRawLidarSnapshot, TimedPoseReference, _sector_summary,
)
from v3.adapters.process_lidar_port import _SharedPoseHistory, _unwire_raw
from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan
from v3.adapters.slam_toolbox_transport import decode_packet, encode_scan
from v3.lidar_geometry import lidar_point_xy


START, MID, END = 2_000_000_000, 2_050_000_000, 2_100_000_000
OFFSET = (.08, -.03)
NORMAL = (math.cos(.4), math.sin(.4))


def _pose(timestamp, motion="arc"):
    t = (timestamp-MID)/1e9
    yaw = math.pi + .02
    if motion == "straight":
        x, y = .4*t, .1*t
    elif motion == "arc":
        x, y, yaw = .4*math.sin(1.2*t), .4*(1-math.cos(1.2*t)), yaw+1.2*t
    else:
        x, y = 0., 0.
        yaw += 1.2*t if motion == "rotation" else 0.
    # Rotate/translate the entire local frame to expose transform sign errors.
    base = math.pi + .02
    c, s = math.cos(base), math.sin(base)
    return TimedPoseReference(timestamp, 2+c*x-s*y, -1+s*x+c*y,
        math.atan2(math.sin(yaw), math.cos(yaw)), 7, True, True)


def _wall_scan(motion="arc"):
    points = []
    ref = _pose(MID, motion)
    c, s = math.cos(ref.yaw_rad), math.sin(ref.yaw_rad)
    for index in range(101):
        timestamp = START+index*1_000_000
        pose = _pose(timestamp, motion)
        angle = -55+index
        cp, sp = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)
        dx = pose.x_m+cp*OFFSET[0]-sp*OFFSET[1]-ref.x_m
        dy = pose.y_m+sp*OFFSET[0]+cp*OFFSET[1]-ref.y_m
        origin = (c*dx+s*dy, -s*dx+c*dy)
        bearing = pose.yaw_rad-ref.yaw_rad-math.radians(angle)
        direction = (math.cos(bearing), math.sin(bearing))
        distance = (2.4-sum(a*b for a, b in zip(NORMAL, origin)))/sum(
            a*b for a, b in zip(NORMAL, direction))
        # All receipt times coincide after the scan; only measurement times
        # can explain the actual motion. Acquisition order is never re-binned.
        points.append(RplidarPoint(angle % 360, distance, 15, END+5_000_000, timestamp))
    return tuple(points)


def _history(motion="arc"):
    return tuple(_pose(t, motion) for t in range(START-20_000_000, END+20_000_001, 20_000_000))


def _deskew(points, poses=None, **changes):
    arguments = dict(scan_start_ns=START, scan_end_ns=END, measurement_ns=MID,
        timestamp_uncertainty_ns=0, maximum_uncertainty_ns=0,
        poses=_history() if poses is None else poses,
        lidar_x_m=OFFSET[0], lidar_y_m=OFFSET[1], minimum_range_m=.05, maximum_range_m=12.)
    arguments.update(changes)
    return se2_deskew_points(points, **arguments)


def _errors(points):
    return sorted(abs(sum(a*b for a, b in zip(NORMAL, lidar_point_xy(
        math.radians(p.angle_deg), p.distance_m, *OFFSET)))-2.4) for p in points if p.quality)


@pytest.mark.parametrize("motion", ("straight", "arc", "rotation", "stationary"))
def test_independent_slanted_wall_truth_translation_rotation_and_stationary_holdout(motion):
    original = _wall_scan(motion)
    corrected, reason = _deskew(original, _history(motion))
    assert reason == "APPLIED" and len(corrected) == len(original)
    before, after = _errors(original), _errors(corrected)
    assert after[-1] < .00004  # linear odometry interpolation on a 20 ms arc
    if motion != "stationary":
        assert before[len(before)//2] > .002
        assert after[len(after)//2] < before[len(before)//2]*.8
    else:
        assert after[-1] < 1e-12
    assert all(p.measurement_monotonic_ns == MID for p in corrected)
    assert all(p.received_monotonic_ns == END+5_000_000 for p in corrected)
    assert original[0].measurement_monotonic_ns == START


@pytest.mark.parametrize("failure", (
    "unknown_time", "excess_uncertainty", "negative_uncertainty", "receipt_only",
    "out_of_scan", "reordered_times", "missing_before", "missing_after",
    "pose_gap", "reset", "translation_lost", "heading_lost", "untyped_generation",
    "uncertainty_crosses_reset",
))
def test_entire_scan_is_withheld_for_invalid_time_pose_or_generation(failure):
    points, poses, changes = _wall_scan(), list(_history()), {}
    if failure == "unknown_time": changes["timestamp_uncertainty_ns"] = None
    elif failure == "excess_uncertainty": changes["timestamp_uncertainty_ns"] = 1
    elif failure == "negative_uncertainty": changes["timestamp_uncertainty_ns"] = -1
    elif failure in {"receipt_only", "out_of_scan", "reordered_times"}:
        value = None if failure == "receipt_only" else END+1 if failure == "out_of_scan" else START
        points = points[:70]+(replace(points[70], measurement_monotonic_ns=value),)+points[71:]
    elif failure == "missing_before": poses = poses[2:]
    elif failure == "missing_after": poses = poses[:-2]
    elif failure == "pose_gap": poses = [poses[0], poses[-1]]
    elif failure == "reset": poses[3] = replace(poses[3], generation=8)
    elif failure == "translation_lost": poses[3] = replace(poses[3], local_translation_valid=False)
    elif failure == "heading_lost": poses[3] = replace(poses[3], heading_valid=False)
    elif failure == "untyped_generation": poses = [replace(p, generation=None) for p in poses]
    elif failure == "uncertainty_crosses_reset":
        poses[0] = replace(poses[0], generation=6)
        changes.update(timestamp_uncertainty_ns=1, maximum_uncertainty_ns=1)
    result, reason = _deskew(points, tuple(poses), **changes)
    assert result is points and reason != "APPLIED"


def test_invalid_returns_remain_invalid_under_translation_and_offset():
    points = _wall_scan()+tuple(RplidarPoint(0., d, q, END, END) for d, q in ((0., 0), (1., 0), (13., 15)))
    corrected, reason = _deskew(points)
    assert reason == "APPLIED" and corrected[-3:] == points[-3:]


def _shared_history(capacity=16):
    context = multiprocessing.get_context("spawn")
    return _SharedPoseHistory(capacity, context.Lock(), context.RawValue("Q", 0),
        context.RawArray("q", capacity*3), context.RawArray("d", capacity*3), .05)


def test_shared_history_keeps_invalid_samples_and_clears_on_local_generation_change():
    history = _shared_history()
    poses = list(_history())
    poses[3] = replace(poses[3], heading_valid=False)
    for pose in poses: history.publish(pose)
    assert history.snapshot() == tuple(poses)
    interpolated = history.lookup(poses[3].monotonic_ns+1)
    assert interpolated.generation == 7 and not interpolated.heading_valid
    new = replace(poses[-1], monotonic_ns=END+40_000_000, generation=8)
    history.publish(new)
    assert history.snapshot() == (new,)
    assert history.lookup(MID) is None
    with pytest.raises(ValueError): history.publish(new)


def test_shared_history_snapshots_preserve_source_times_across_reset_and_ring_wrap():
    history = _shared_history(capacity=2)
    first = _pose(START)
    history.publish(first)
    original = history.snapshot()
    assert history.snapshot() == original == (first,)
    # Both generations have sequence=1; a cached earlier history must expire.
    reset = replace(first, monotonic_ns=START+1, generation=8, heading_valid=False)
    history.publish(reset)
    assert history.snapshot() == (reset,) and original == (first,)
    newer = [replace(reset, monotonic_ns=START+i) for i in range(2, 6)]
    for pose in newer:
        history.publish(pose)
    assert history.snapshot() == tuple(newer[-2:])
    assert history.lookup(START+1) is None
    assert history.snapshot()[-1].monotonic_ns == START+5


def _raw(points):
    config = replace(resolved_config().lidar, matcher=replace(resolved_config().lidar.matcher,
        lidar_x_offset_m=OFFSET[0], lidar_y_offset_m=OFFSET[1]))
    physical = RplidarScan(17, END, START, END, MID, points,
        time_source="MEASUREMENT_MONOTONIC", timestamp_uncertainty_ns=0, generation=3)
    raw = NativeRawLidarSnapshot(17, END/1e9, START, END, MID, "OK", points,
        _sector_summary(physical, config), END+5_000_000)
    return config, physical, raw


@pytest.mark.parametrize("outcome", ("ready", "pending", "late_ready", "expired"))
def test_production_common_geometry_reaches_local_and_ros_once_preserving_raw_safety(monkeypatch, outcome):
    import v3.adapters.process_lidar_port as owner
    points = _wall_scan()
    config, _, raw = _raw(points)
    stop, ready = threading.Event(), threading.Event()
    class Port:
        calls = 0
        def get_raw_scan_snapshot(self, *, after_revision=None):
            self.calls += 1
            if self.calls == 2:
                if outcome == "late_ready":
                    for pose in _history(): history.publish(pose)
                stop.set()
            return raw if after_revision != raw.raw_scan_id else None
        def get_matcher_result(self): return None
        def get_relative_result(self): return None
        def get_runtime_status(self):
            return dict(running=True, health="OK", driver_connected=True, matcher_process_alive=True)
        def stop(self): pass
    history = _shared_history()
    if outcome == "ready":
        for pose in _history(): history.publish(pose)
    exported = []
    class Sender:
        sent_packets, dropped_packets = 0, 0
        def __init__(self, *args, **kwargs): pass
        def publish_scan(self, snapshot, **kwargs):
            exported.append(snapshot)
            assert _errors(snapshot.raw_scan)[-1] < .00004
            # The existing ROS transport receives midpoint virtual geometry;
            # it only converts CW to CCW/rebins and does not deskew it again.
            packet = decode_packet(encode_scan(snapshot, session_id=11, source_pid=22,
                minimum_range_m=.05, maximum_range_m=12., lidar_x_m=OFFSET[0], lidar_y_m=OFFSET[1]))
            assert packet.measurement_ns == MID
            return True
        def receive(self): return ()
        def close(self): pass
    monkeypatch.setattr(owner, "_SharedPoseHistory", lambda *args: history)
    monkeypatch.setattr(owner, "SlamToolboxSender", Sender)
    port = Port()
    monkeypatch.setattr(owner, "open_native_lidar_port", lambda *args, **kwargs: port)
    monkeypatch.setattr(owner.time, "monotonic_ns", lambda: MID+config.maximum_input_age_ns+1
        if outcome == "expired" and port.calls >= 2 else END+60_000_000)
    output = queue.Queue(8)
    owner._lidar_owner_process_main(config, None, None, None, None, output,
        ready, stop, None, None, False, .05, 12., 96,
        resolved_config().edges.lidar_process, slam_session_id=11)
    state = output.get_nowait()
    if outcome in {"late_ready", "expired"}:
        assert _unwire_raw(state[1]).raw_scan == ()
        state = output.get_nowait()
    compact = _unwire_raw(state[1])
    assert raw.raw_scan is points
    assert compact.summary["lidar_safety_evidence"] == raw.summary["lidar_safety_evidence"]
    assert compact.summary["deskew_model"] == "SE2_LOCAL_ODOMETRY"
    if outcome in {"ready", "late_ready"}:
        assert _errors(compact.raw_scan)[-1] < .00004
        assert compact.summary["geometry_reference_monotonic_ns"] == MID
        assert compact.summary["deskew_odom_generation"] == 7
        assert len(exported) == 1
    else:
        assert compact.raw_scan == () and exported == []
        assert compact.summary["local_geometry_pending"] is True
        if outcome == "expired":
            assert compact.summary["rotation_deskew"] == "ODOMETRY_BRACKET_TIMEOUT"


def test_new_scan_safety_is_visible_before_any_deskew_work(monkeypatch):
    import v3.adapters.process_lidar_port as owner
    config, _, raw = _raw(_wall_scan())
    stop = threading.Event()
    history = _shared_history()
    for pose in _history():
        history.publish(pose)

    class Port:
        calls = 0
        def get_raw_scan_snapshot(self, *, after_revision=None):
            self.calls += 1
            if self.calls == 1:
                return None
            stop.set()
            return raw
        def get_matcher_result(self): return None
        def get_relative_result(self): return None
        def get_runtime_status(self):
            return dict(running=True, health="OK", driver_connected=True, matcher_process_alive=True)
        def stop(self): pass

    class Sender:
        sent_packets, dropped_packets = 0, 0
        def __init__(self, *args, **kwargs): pass
        def publish_scan(self, snapshot, **kwargs): return True
        def receive(self): return ()
        def close(self): pass

    output = queue.Queue(8)
    visible_before_compute = []

    def deskew(*args, **kwargs):
        assert output.get_nowait()[1] is None  # Initial, empty startup state.
        early = _unwire_raw(output.get_nowait()[1])
        assert early.raw_scan_id == raw.raw_scan_id
        assert early.measurement_monotonic_ns == raw.measurement_monotonic_ns
        assert early.summary["lidar_safety_evidence"] == raw.summary["lidar_safety_evidence"]
        assert early.raw_scan == () and early.summary["local_geometry_pending"] is True
        visible_before_compute.append(early)
        return se2_deskew_points(*args, **kwargs)

    monkeypatch.setattr(owner, "_SharedPoseHistory", lambda *args: history)
    monkeypatch.setattr(owner, "SlamToolboxSender", Sender)
    monkeypatch.setattr(owner, "se2_deskew_points", deskew)
    monkeypatch.setattr(owner, "open_native_lidar_port", lambda *args, **kwargs: Port())
    monkeypatch.setattr(owner.time, "monotonic_ns", lambda: END+60_000_000)
    owner._lidar_owner_process_main(config, None, None, None, None, output,
        threading.Event(), stop, None, None, False, .05, 12., 96,
        resolved_config().edges.lidar_process, slam_session_id=11)

    assert len(visible_before_compute) == 1
    complete = _unwire_raw(output.get_nowait()[1])
    assert complete.raw_scan_id == raw.raw_scan_id
    assert complete.summary["local_geometry_pending"] is False
    assert _errors(complete.raw_scan)[-1] < .00004
    assert raw.raw_scan == _wall_scan()


def test_delayed_odometry_finishes_pending_scan_across_newer_acquisitions(monkeypatch):
    import v3.adapters.process_lidar_port as owner
    config, _, raw = _raw(_wall_scan())
    # Stay inside the existing source-age bound while two newer scans arrive.
    scans = [replace(raw, raw_scan_id=raw.raw_scan_id+i,
        raw_scan_timestamp=(END+i*50_000_000)/1e9,
        measurement_monotonic_ns=MID+i*50_000_000,
        scan_start_monotonic_ns=START+i*50_000_000,
        scan_end_monotonic_ns=END+i*50_000_000) for i in range(3)]
    stop, history = threading.Event(), _shared_history()
    exported = []

    class Port:
        calls = 0
        def get_raw_scan_snapshot(self, *, after_revision=None):
            self.calls += 1
            if self.calls == 3:
                for pose in _history():
                    history.publish(pose)
                stop.set()
            return scans[min(self.calls-1, 2)]
        def get_matcher_result(self): return None
        def get_relative_result(self): return None
        def get_runtime_status(self):
            return dict(running=True, health="OK", driver_connected=True, matcher_process_alive=True)
        def stop(self): pass

    class Sender:
        sent_packets, dropped_packets = 0, 0
        def __init__(self, *args, **kwargs): pass
        def publish_scan(self, snapshot, **kwargs):
            exported.append(snapshot)
            return True
        def receive(self): return ()
        def close(self): pass

    # The newer scans need newer pose support. Only the original becomes ready.
    def deskew(points, **kwargs):
        if kwargs['measurement_ns'] != MID:
            return points, "ODOMETRY_BRACKET_UNAVAILABLE"
        return se2_deskew_points(points, **kwargs)

    port = Port()
    monkeypatch.setattr(owner, "_SharedPoseHistory", lambda *args: history)
    monkeypatch.setattr(owner, "SlamToolboxSender", Sender)
    monkeypatch.setattr(owner, "se2_deskew_points", deskew)
    monkeypatch.setattr(owner, "open_native_lidar_port", lambda *args, **kwargs: port)
    monkeypatch.setattr(owner.time, "monotonic_ns", lambda: END+port.calls*50_000_000)
    output = queue.Queue(16)
    owner._lidar_owner_process_main(config, None, None, None, None, output,
        threading.Event(), stop, None, None, False, .05, 12., 96,
        resolved_config().edges.lidar_process, slam_session_id=11)
    assert [scan.raw_scan_id for scan in exported] == [raw.raw_scan_id]
    assert exported[0].measurement_monotonic_ns == MID
    states = []
    while not output.empty():
        row = output.get_nowait()
        if row[0] == "state" and row[1] is not None:
            states.append(_unwire_raw(row[1]))
    assert [s.raw_scan_id for s in states] == sorted(s.raw_scan_id for s in states)
    assert states[-1].raw_scan_id == scans[-1].raw_scan_id
    assert states[-1].summary['lidar_safety_evidence'] == scans[-1].summary['lidar_safety_evidence']


def test_relative_matcher_uses_measurement_time_and_keeps_translation_independent():
    points = _wall_scan("straight")
    config, scan, _ = _raw(points)
    class Driver:
        def start(self): return True
        def stop(self): pass
        def get_latest_scan(self): return scan
        def get_runtime_status(self): return {"connected": True}
    port = NativeLidarPort(config, lambda t: _pose(t, "straight"), driver=Driver(),
        monotonic_ns=lambda: END+10_000_000)
    port._running = True
    port._input_queue, port._result_queue = queue.Queue(1), queue.Queue(1)
    port._process = type("Process", (), {"is_alive": lambda self: True})()
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot().raw_scan == points
    assert port._input_queue.empty()
    port.poll_once_for_test()
    packet = port._input_queue.get_nowait()
    assert [p["dist"] for p in packet["scan"]] == pytest.approx([p.distance_m*1000 for p in points])
    assert port.get_raw_scan_snapshot().raw_scan == points
    port.poll_once_for_test()
    assert port._input_queue.empty()
    assert _errors(points)[50] > .002


def test_raw_safety_refresh_does_not_wait_for_relative_work_or_republish_older_scan():
    config, scan, _ = _raw(_wall_scan())
    class Driver:
        latest = scan
        def start(self): return True
        def stop(self): pass
        def get_latest_scan(self): return self.latest
        def get_runtime_status(self): return {"connected": True}
    driver = Driver()
    def unavailable_pose(timestamp):
        raise AssertionError("raw safety must not call relative localization")
    port = NativeLidarPort(config, unavailable_pose, driver=driver,
        monotonic_ns=lambda: END+10_000_000)
    port._running = True
    port.poll_raw_once()
    original = port.get_raw_scan_snapshot()
    assert original.raw_scan_id == scan.revision
    assert original.measurement_monotonic_ns == scan.measurement_monotonic_ns
    assert original.summary["lidar_safety_evidence"] == _sector_summary(scan, config)["lidar_safety_evidence"]
    driver.latest = replace(scan, revision=scan.revision+1)
    port._raw_projection_lock.acquire()
    reader = threading.Thread(target=port.poll_raw_once, daemon=True)
    try:
        reader.start()
        reader.join(timeout=1)
        assert not reader.is_alive(), "busy projection must preserve the aged snapshot without waiting"
        assert port.get_raw_scan_snapshot().raw_scan_id == scan.revision
    finally:
        port._raw_projection_lock.release()
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot().raw_scan_id == scan.revision+1
    driver.latest = scan
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot().raw_scan_id == scan.revision+1


def test_stop_during_raw_projection_cannot_publish_after_shutdown(monkeypatch):
    import v3.adapters.native_lidar_port as native
    config, scan, _ = _raw(_wall_scan())
    class Driver:
        def start(self): return True
        def stop(self): pass
        def get_latest_scan(self): return scan
        def get_runtime_status(self): return {"connected": True}
    port = NativeLidarPort(config, lambda timestamp: None, driver=Driver())
    port._running = True
    def stop_during_reduction(*args):
        port.stop()
        return _sector_summary(*args)
    monkeypatch.setattr(native, "_sector_summary", stop_during_reduction)
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot() is None
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot() is None


def test_scan_read_from_previous_lifecycle_cannot_enter_restarted_raw_cache():
    config, scan, _ = _raw(_wall_scan())
    class Driver:
        def start(self): return True
        def stop(self): pass
        def get_latest_scan(self):
            # The cached read completes after a STOP/start boundary. It still
            # returns the old immutable scan, while the port is running again.
            port.stop()
            with port._lock:
                port._raw_generation += 1
                port._running = True
            return scan
        def get_runtime_status(self): return {"connected": True}
    port = NativeLidarPort(config, lambda timestamp: None, driver=Driver())
    port._running = True
    port.poll_raw_once()
    assert port.get_raw_scan_snapshot() is None
