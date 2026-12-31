"""A lossy/interleaved capture stays an inspectable trace, never a PASS."""
import json

import pytest

from tools.mcap import cli
from tools.mcap.activity import build, export, render
from v3.mcap_writer import StdlibMcapWriter


def capture(path):
    with path.open("wb") as stream:
        writer = StdlibMcapWriter(stream)
        writer.start()
        event_channel = writer.register_channel("/r2b4/event")
        tick_channel = writer.register_channel("/r2b4/tick")

        def brain(run, kind, sequence, activity, **extra):
            value = dict(skill_run_id=run, goal_id="goal-"+run, skill="home_life", kind=kind,
                measurement_time_ns=sequence*100_000_000,
                life=dict(phase="ACTIVE", execution_id="objective-"+run, activity=activity), **extra)
            payload = dict(source_topic="v3.public_runtime_event", payload=dict(kind="brain", value=value,
                producer_id="host", event_sequence=sequence, evidence_dropped=0,
                clock_epoch="boot", publication_time_ns=sequence*100_000_000))
            writer.add_message(event_channel, log_time_ns=sequence*100_000_000,
                data=json.dumps(payload).encode(), sequence=sequence)

        a = dict(activity_id="a-1", skill="approach_object", target="<chair>", selected_ns=200_000_000, behavior_id="nav-a")
        b = dict(activity_id="b-1", skill="room_cruise", selected_ns=300_000_000)
        brain("a", "LIFE_STARTED", 1, {})
        brain("a", "LIFE_ACTIVITY_SELECTED", 2, a)
        brain("b", "LIFE_ACTIVITY_SELECTED", 3, b)  # Deliberately missing run start/end.
        behavior = dict(source_topic="v3.public_runtime_event", payload=dict(kind="behavior",
            value=dict(behavior_id="nav-a", mission_id="mission-a", lifecycle="COMPLETED", reason="OBJECT_VIEW_REACHED",
                result=dict(arrival_verified=True, distance_m=1.3, heading_error_rad=.1)),
            producer_id="host", event_sequence=5, evidence_dropped=1, clock_epoch="boot", publication_time_ns=500_000_000))
        writer.add_message(event_channel, log_time_ns=500_000_000, data=json.dumps(behavior).encode(), sequence=5)
        for index, frame, mission in ((1, "local", "mission-a"), (2, "changed", "unknown")):
            tick = dict(tick_id=index, monotonic_ns=500_000_000+index*100_000_000,
                expected=dict(layers=dict(L1=dict(device_health=[dict(device_id="WHEEL_ENCODERS", state="DEGRADED", reason="PICO_FEEDBACK_UNAVAILABLE")]), L3=dict(local_pose=dict(frame_id=frame, x_m=index, y_m=0),
                    localization_quality=dict(generation=index)), L5=dict(mission_id=mission),
                    L6=dict(status="IDLE", reason="NAV2_PENDING"), L12=dict(safety_decision="STOP", reason="ACTUATION_REVOKED"))))
            if index == 2:  # FULL capture retains the original inputs instead of sampled L1 fields.
                tick["inputs"] = dict(raw_devices=tick["expected"]["layers"].pop("L1"))
            writer.add_message(tick_channel, log_time_ns=tick["monotonic_ns"], data=json.dumps(tick).encode(), sequence=index)
        brain("a", "LIFE_ACTIVITY_COMPLETED", 6, dict(a, outcome=dict(reason="OBJECT_VIEW_REACHED")))
        brain("a", "GOAL_FAILED", 7, a, reason="RETURN_FAILED")
        writer.finish()


def test_review_preserves_identity_loss_partial_boundaries_and_original_source(tmp_path):
    path = tmp_path / "source.mcap"
    capture(path)
    original = path.read_bytes()
    report = build(path)
    runs = {run["run_id"]: run for run in report["runs"]}
    assert runs["a"]["terminal"] == "GOAL_FAILED"
    assert runs["b"]["start_ns"] is None and runs["b"]["end_ns"] is None
    assert report["coverage"]["gaps"] and report["coverage"]["reported_dropped_cumulative_by_producer"] == {"host": 1}
    assert report["coverage"]["warnings"]
    assert report["native_samples"][0]["activity_ids"] == ["a-1"]
    assert report["native_samples"][1]["activity_ids"] == []
    assert report["coverage"]["native_device_health"] == [dict(device_id="WHEEL_ENCODERS", state="DEGRADED", reason="PICO_FEEDBACK_UNAVAILABLE", samples=2)]
    assert all(e["source"]["message_id"] for e in report["events"])
    filtered = build(path, "a")
    assert [a["run_id"] for a in filtered["activities"]] == ["a"]
    assert filtered["coverage"]["unassigned_events"] > 0
    page = render(report)
    assert "&lt;chair&gt;" in page and "<chair>" not in page
    assert '<line x1=' not in page  # Frame/generation change cannot invent a trajectory.
    assert path.read_bytes() == original


def test_export_cli_and_missing_run_are_read_only_and_do_not_clobber(tmp_path, capsys):
    path = tmp_path / "source.mcap"
    capture(path)
    destination = tmp_path / "review"
    assert cli.main(["activity", str(path), "--run-id", "a", "--output", str(destination)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["activities"] == 1
    page = (destination / "activity.html").read_bytes()
    with pytest.raises(FileExistsError):
        export(path, destination, "a")
    assert (destination / "activity.html").read_bytes() == page
    with pytest.raises(ValueError, match="run_id not found"):
        export(path, tmp_path / "absent", "not-recorded")
    assert not (tmp_path / "absent").exists()
