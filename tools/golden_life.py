"""Independent, offline life journal assessment. No robot runtime is imported.

This verifies the selected activity -> native/behavior outcome -> next decision
boundary only. Every full GOLDEN criterion stays NOT PROVEN in this first slice.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


def evaluate(records):
    selected, completed, closed, terminal, started, seen, sequences = {}, {}, set(), set(), set(), {}, {}
    cancelled, windows = set(), set()
    measurements, behaviors, stop_inputs, failures, missing, chains, runs = [], [], [], [], [], [], set()
    perceptions, memory_inputs, verified_activities, memory_uses = [], [], [], []
    blocked, recovering = [], set()
    for row in records:
        producer, sequence = row.get("producer_id"), row.get("event_sequence")
        key = producer, sequence
        if not producer or type(sequence) is not int:
            missing.append("Journal identity is missing")
            continue
        if key in seen:
            if seen[key] != row:
                failures.append("Conflicting journal identity")
            continue
        seen[key] = row
        previous = sequences.get(producer, sequence - 1)
        if sequence <= previous:
            failures.append("Journal order regressed")
        elif sequence != previous + 1:
            missing.append("Journal sequence gap")
        sequences[producer] = sequence
        if row.get("evidence_dropped", 0):
            missing.append("Host reported evidence loss")
        value = row.get("value", {})
        if row.get("kind") == "life_measurement":
            measurements.append(row)
        if row.get("kind") == "behavior":
            behaviors.append(row)
        if row.get("kind") == "life_perception":
            perceptions.append(row)
        if row.get("kind") == "life_memory_input":
            memory_inputs.append(row)
        if row.get("kind") == "life_input" and value.get("action") == "brain.life.blocked":
            stop_inputs.append(row)
        if row.get("kind") != "brain" or value.get("skill") != "hyperactive_life":
            continue
        identity = (row.get("clock_epoch"), value.get("producer_id"),
                    value.get("goal_id"), value.get("skill_run_id"))
        runs.add(value.get("skill_run_id"))
        kind = value.get("kind")
        if kind == "LIFE_STARTED":
            started.add(identity)
        if kind == "LIFE_WINDOW_ENDED":
            windows.add(identity)
        if identity in started and kind == "GOAL_FAILED":
            failures.append("Life root failed: " + str(value.get("reason", "UNKNOWN")))
        if identity in started and kind in {"GOAL_CANCELLED", "GOAL_INTERRUPTED"}:
            cancelled.add(identity)
        if kind in {"GOAL_CANCELLED", "GOAL_FAILED", "GOAL_COMPLETED", "GOAL_INTERRUPTED"}:
            terminal.add(identity)
        if kind == "LIFE_ACTIVITY_SELECTED":
            if identity not in started:
                missing.append("Life session start is missing from the journal window")
            if identity in terminal:
                failures.append("Activity selected after goal revocation")
            if identity in selected and identity not in closed:
                failures.append("New activity replaced an uncompleted activity")
            if identity in completed:
                chains.append({"run_id": identity[-1], "goal_id": identity[-2],
                    "completed_event": completed.pop(identity), "next_event": sequence})
            if identity in recovering:
                if value.get("life", {}).get("activity", {}).get("skill") != "measure_sensors":
                    failures.append("Blocked activity was not followed by new sensor observation")
                recovering.discard(identity)
            selected[identity] = row
            closed.discard(identity)
        if kind not in {"LIFE_ACTIVITY_COMPLETED", "LIFE_ACTIVITY_BLOCKED"}:
            continue
        is_blocked = kind == "LIFE_ACTIVITY_BLOCKED"
        start = selected.get(identity)
        activity = value.get("life", {}).get("activity", {})
        if start is None:
            missing.append("Completion has no selected activity")
            continue
        if identity in closed:
            failures.append("Activity outcome was accepted more than once")
            continue
        closed.add(identity)
        choice = start["value"]["life"]["activity"]
        begin, end = choice["selected_ns"], value["measurement_time_ns"]
        if (identity in terminal or activity.get("activity_id") != choice["activity_id"]
                or end < begin + int(choice["wait_s"] * 1e9)):
            failures.append("Completion identity or time contradicts selection")
            continue
        outcome = activity.get("outcome", {})
        witnesses = []
        if choice["skill"] == "measure_sensors" and not is_blocked:
            for record in measurements:
                source = record["value"]
                sample = source.get("snapshot", {})
                if (record.get("clock_epoch") != identity[0] or source.get("run_id") != identity[-1]
                        or sample.get("schema") != "R2B4_MEASUREMENTS_V1"
                        or sample.get("state") != "AVAILABLE"
                        or any(sample.get(k) != outcome.get(k) for k in ("generation", "config_id"))):
                    continue
                matching = []
                for device in outcome.get("devices", ()):
                    stamp = device.get("measurement_time_ns", -1)
                    if not begin <= stamp <= end or end - stamp >= 500_000_000:
                        continue
                    if any(raw.get("valid") is True and raw.get("state") == "FRESH"
                           and all(raw.get(k) == device.get(k) for k in (
                               "device_id", "kind", "sequence", "measurement_time_ns", "generation"))
                           for raw in sample.get("devices", ())):
                        matching.append(device)
                if matching and matching == outcome.get("devices"):
                    witnesses.append(record)
        elif choice["skill"] == "observe_objects" and not is_blocked:
            for record in perceptions:
                source = record["value"]
                raw = source.get("snapshot") or {}
                stamp = raw.get("observed_monotonic_ns", -1)
                if (record.get("clock_epoch") != identity[0] or source.get("run_id") != identity[-1]
                        or not begin <= stamp <= end or end-stamp >= 500_000_000
                        or raw.get("running") is not True or raw.get("error")
                        or any(raw.get(k) != outcome.get(k) for k in (
                            "vision_generation", "tracker_generation", "odometry_epoch", "observed_monotonic_ns"))):
                    continue
                objects = outcome.get("objects", ())
                if any(not begin <= obj.get("range_scan_ns", -1) <= end
                       or not begin <= obj.get("image_measurement_ns", -1) <= end
                       or not any(all(obj.get(k) == candidate.get(k) for k in obj)
                                  and candidate.get("range_status") == "FRESH"
                                  and end < candidate.get("range_valid_until_ns", 0)
                                  for candidate in raw.get("objects", ())) for obj in objects):
                    continue
                if not objects:
                    image = (raw.get("processed_image") or {}).get("measurement_ns", -1)
                    if not begin <= image <= end or end-image >= 500_000_000:
                        continue
                target = (choice.get("target_evidence") or {}).get("track_id")
                if outcome.get("target_observed") != any(obj.get("object_id") == target for obj in objects):
                    failures.append("Inspection target claim contradicts original perception")
                    continue
                witnesses.append(record)
        elif choice["skill"] in {"room_cruise", "follow_person", "go_to_place", "approach_object", "search_person"}:
            for record in behaviors:
                source = record["value"]
                if (record.get("clock_epoch") == identity[0]
                        and source.get("kind") == ("BEHAVIOR_FAILED" if is_blocked else "BEHAVIOR_COMPLETED")
                        and source.get("behavior_id") == activity.get("behavior_id")
                        and source.get("goal_id") == identity[-2]
                        and source.get("decision_id") == start["value"]["decision_id"]):
                    timed = choice["skill"] in {"room_cruise", "follow_person"}
                    allowed_blocked = {"room_cruise": {"REQUESTED_EXECUTION_UNPROVEN"},
                        "search_person": {"SEARCH_VIEWS_EXHAUSTED"},
                        "go_to_place": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT"},
                        "approach_object": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT"}}
                    reason = None if is_blocked else (
                        "REQUESTED_DURATION_REACHED" if timed else "PERSON_FOUND" if choice["skill"] == "search_person" else None)
                    blocked_cruise = is_blocked and choice["skill"] == "room_cruise"
                    timed_completion = timed and not is_blocked
                    if (source.get("lifecycle") != ("FAILED" if is_blocked else "COMPLETED")
                            or reason is not None and source.get("reason") != reason
                            or is_blocked and source.get("reason") not in allowed_blocked.get(choice["skill"], ())
                            or not begin <= source.get("measurement_time_ns", -1) <= end
                            or timed_completion and (type(source.get("execution_started_ns")) is not int
                                or not begin <= source["execution_started_ns"] <= source["measurement_time_ns"]
                                or source["measurement_time_ns"] - source["execution_started_ns"]
                                   < int(choice["parameters"]["duration_s"] * 1e9))
                            or blocked_cruise and (source.get("completion_on_duration") is not True
                                or source.get("requested_duration_ns") != int(choice["parameters"]["duration_s"] * 1e9)
                                or type(source.get("deadline_ns")) is not int
                                or source["measurement_time_ns"] < source["deadline_ns"]
                                or source.get("execution_started_ns") is not None
                                    and source["measurement_time_ns"] - source["execution_started_ns"]
                                        < source["requested_duration_ns"])
                            or choice["skill"] in {"go_to_place", "approach_object"}
                                and (source.get("parameters" if is_blocked else "result", {}).get("entity_id") != choice.get("target"))
                            or any(source.get(k) != outcome.get(k) for k in (
                                "behavior_id", "mission_id", "execution_started_ns", "measurement_time_ns", "reason"))):
                        failures.append("Life outcome contradicts the behavior owner")
                    else:
                        witnesses.append(record)
        if is_blocked:
            stopped = outcome.get("stop_evidence", {})
            stop_witnesses = []
            for record in stop_inputs:
                raw = record["value"]
                status = raw.get("status") or {}
                mission = status.get("mission") or {}
                stamp = status.get("monotonic_ns", -1)
                generation = ((status.get("estimate") or {}).get("localization_quality") or {}).get("generation")
                if (record.get("clock_epoch") == identity[0] and raw.get("run_id") == identity[-1]
                        and raw.get("activity_id") == choice["activity_id"]
                        and outcome.get("measurement_time_ns", end + 1) <= stamp <= end
                        and end-stamp < 500_000_000 and status.get("state") == "RUNNING"
                        and status.get("fault_layer") is None
                        and status.get("safety_decision") == "STOP" and status.get("safety_reason") == "NOT_ACTIVE"
                        and status.get("enabled") is False
                        and status.get("left_output") == 0 and status.get("right_output") == 0
                        and mission.get("mode") == "STOP" and mission.get("lifecycle") in {"IDLE", "CANCELLED"}
                        and type(generation) is int and generation > 0
                        and generation == (choice.get("readiness") or {}).get("generation")
                        and stopped == {"monotonic_ns": stamp, "safety_decision": "STOP",
                                        "safety_reason": "NOT_ACTIVE", "generation": generation}):
                    stop_witnesses.append(record)
            if witnesses and stop_witnesses:
                blocked.append({"run_id": identity[-1], "activity_id": choice["activity_id"],
                    "behavior_id": activity.get("behavior_id"), "blocked_event": sequence})
                recovering.add(identity)
            else:
                missing.append("Independent failed-behavior or STOP source missing for blocked activity " + choice["activity_id"])
            continue
        if not witnesses:
            missing.append("Independent source missing for activity " + choice["activity_id"])
        else:
            completed[identity] = sequence
            verified_activities.append({"type": choice["type"], "activity_id": choice["activity_id"],
                "target": choice.get("target"), "begin_ns": begin, "end_ns": end,
                "target_observed": outcome.get("target_observed"), "source_events": [w["event_sequence"] for w in witnesses]})
        if choice["skill"] in {"go_to_place", "approach_object", "observe_objects"}:
            matching = []
            for record in reversed(memory_inputs):
                raw = record["value"]
                if raw.get("run_id") == identity[-1] and record.get("clock_epoch") == identity[0] and record["event_sequence"] < start["event_sequence"]:
                    matching = [fact for entity in raw.get("spatial", {}).get("entities", ())
                        if entity.get("entity_id") == choice.get("target") for fact in entity.get("facts", ())
                        if fact.get("world_revision") == (choice.get("target_evidence") or {}).get("world_revision")
                        and fact.get("state") == "KNOWN" and fact.get("freshness") == "FRESH" and not fact.get("conflicts")]
                    break
            if not matching:
                missing.append("Qualified original memory input missing for target " + str(choice.get("target")))
            else:
                memory_uses.append({"activity_id": choice["activity_id"], "target": choice["target"],
                                    "source_event": record["event_sequence"]})
    if cancelled - windows:
        missing.append("Life root was revoked without a completed measurement window")
    verdict = "FAIL" if failures else "NOT PROVEN" if missing or not chains else "PASS"
    return {"schema": "R2B4_GOLDEN_S1_ASSESSMENT_V1", "golden_verdict": "NOT PROVEN",
            "criteria": {f"K{i:02d}": {"verdict": "NOT PROVEN"} for i in range(1, 16)},
            "s1_scope": {"verdict": verdict, "scope": "host decision/outcome/reselection boundary only",
                "verified_chains": chains, "verified_blocked_outcomes": blocked,
                "run_ids": sorted(run for run in runs if run),
                "reasons": list(dict.fromkeys(failures + missing))},
            "s3_scope": {"verdict": "FAIL" if failures else "NOT PROVEN",
                "verified_activities": verified_activities, "verified_memory_uses": memory_uses,
                "types": sorted({a["type"] for a in verified_activities}),
                "reason": "Activity boundaries only; physical outcome, perception ground truth and controlled restart require separate evidence."}}


def replay_policy(records):
    """Replay only the declared closed local choice boundary, using predecision input."""
    from r2b4_orchestration.life_policy import choose_activity, policy_identity
    inputs, matched = {}, 0
    current_source = policy_identity()
    for row in records:
        value = row.get("value", {})
        if row.get("kind") != "brain":
            continue
        key = value.get("producer_id"), value.get("goal_id"), value.get("skill_run_id")
        if value.get("kind") == "LIFE_ACTIVITY_INPUT":
            inputs[key] = value["life"]
        if value.get("kind") != "LIFE_ACTIVITY_SELECTED":
            continue
        before = inputs.pop(key, None)
        if before is None or any(before.get(k) != v for k, v in current_source.items()):
            return {"verdict": "NOT PROVEN", "reason": "Predecision input or matching policy source is missing"}
        expected = choose_activity(before, before["decision_time_ns"])
        actual = value["life"]["activity"]
        if any(actual.get(k) != v for k, v in expected.items()):
            return {"verdict": "MISMATCH", "decision_id": value["decision_id"],
                    "fields": [k for k, v in expected.items() if actual.get(k) != v]}
        matched += 1
    return {"verdict": "MATCH" if matched else "NOT PROVEN", "matched_decisions": matched,
            "scope": "local activity choice only; excludes readiness, worker, navigation, MCU and physics"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("journal", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    digest = hashlib.sha256()
    policy_records = []
    def records():
        with args.journal.open("rb") as source:
            for line in source:
                digest.update(line)
                row = json.loads(line)
                if row.get("kind") == "brain" and row.get("value", {}).get("kind") in {
                        "LIFE_ACTIVITY_INPUT", "LIFE_ACTIVITY_SELECTED"}:
                    policy_records.append(row)
                yield row
    result = evaluate(records())
    result["policy_replay"] = replay_policy(policy_records)
    result["source"] = {"journal": str(args.journal.resolve()), "sha256": digest.hexdigest()}
    output = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x") as target:
            target.write(output)
    print(output, end="")
    return 0 if result["s1_scope"]["verdict"] == "PASS" and result["policy_replay"]["verdict"] == "MATCH" else 1


if __name__ == "__main__":
    raise SystemExit(main())
