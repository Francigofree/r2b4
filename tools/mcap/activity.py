"""Offline activity review from the original MCAP, using the existing scanner.

No runtime import, recording process or control feedback. The JSON is a derived
review, never a replacement for the source. Missing boundaries stay missing.
"""
from __future__ import annotations

from collections import Counter
import html
import json
import math
from pathlib import Path

from .scanner import Scanner

LIMIT = 20_000
TERMINAL = {"GOAL_COMPLETED", "GOAL_FAILED", "GOAL_CANCELLED", "GOAL_INTERRUPTED"}
QUIET = {"LIFE_ENVIRONMENT_OBSERVED", "LIFE_BEHAVIOR_BOUND"}


def _pick(value, *keys):
    return {key: value[key] for key in keys if key in value}


def _stamp(value, fallback):
    for key in ("measurement_time_ns", "monotonic_ns", "observation_time_ns", "publication_time_ns"):
        if type(value.get(key)) is int:
            return value[key]
    return fallback


class ActivityReview:
    def __init__(self):
        self.runs, self.activities, self.events = {}, {}, []
        self.behaviors, self.ticks = {}, []
        self.counts, self.bytes = Counter(), Counter()
        self.previous, self.dropped = {}, {}
        self.gaps, self.omitted, self.decode_errors = [], Counter(), 0
        self.last_behavior = {}
        self.last_native = None

    def _append(self, collection, value, kind):
        if len(collection) < LIMIT:
            collection.append(value)
        else:
            self.omitted[kind] += 1

    def consume(self, source, raw):
        topic = source.get("topic")
        self.counts[topic] += 1
        if topic not in {"/r2b4/tick", "/r2b4/event"}:
            return
        try:
            value = json.loads(raw)
        except (ValueError, UnicodeError):
            self.decode_errors += 1
            return
        if not isinstance(value, dict):
            return
        ref = _pick(source, "message_id", "topic", "log_time_ns", "payload_sha256")
        if topic == "/r2b4/tick":
            layers = (value.get("expected") or {}).get("layers") or {}
            pose, mission, nav = (layers.get(key) or {} for key in ("L3", "L5", "L6"))
            motor = layers.get("L12") or {}
            command = layers.get("L11") or {}
            sample = {"source": ref, "time_ns": _stamp(value, source["log_time_ns"]),
                "tick_id": value.get("tick_id"), "mission_id": mission.get("mission_id"),
                "navigation": _pick(nav, "status", "reason"),
                "safety": _pick(motor, "safety_decision", "reason", "enabled", "left_output", "right_output"),
                "fault_layer": value.get("fault_layer"),
                "device_health": (layers.get("L1") or {}).get("device_health")
                    or ((value.get("inputs") or {}).get("raw_devices") or {}).get("device_health") or [],
                "device_health_pointer": ("/expected/layers/L1/device_health"
                    if (layers.get("L1") or {}).get("device_health") else "/inputs/raw_devices/device_health"),
                "requested_motion": _pick(command, "v_mps", "omega_rad_s", "requested_v_mps", "requested_omega_rad_s"),
                "localization_generation": (pose.get("localization_quality") or {}).get("generation"),
                "poses": {key: _pick(pose.get(key) or {}, "frame_id", "x_m", "y_m", "yaw_rad")
                          for key in ("local_pose", "global_pose")},
                "target_pose": mission.get("target_pose")}
            self._append(self.ticks, sample, "native_samples")
            signature = (sample["mission_id"], tuple(sample["navigation"].items()), tuple(sample["safety"].items()))
            # Output amplitudes may change every sample. The timeline follows
            # semantic navigation/safety changes, not PWM fluctuations.
            signature = (signature[:2], sample["safety"].get("safety_decision"), sample["safety"].get("reason"))
            signature += (json.dumps(sample["device_health"], sort_keys=True), sample["fault_layer"])
            if signature != self.last_native:
                self._append(self.events, {"source": {**ref, "json_pointer": "/expected/layers"},
                    "time_ns": sample["time_ns"], "kind": "native", "event_type": "NATIVE_STATE_CHANGED",
                    **_pick(sample, "tick_id", "mission_id", "navigation", "safety", "poses", "requested_motion", "device_health", "device_health_pointer", "fault_layer")}, "events")
                self.last_native = signature
            return
        source_topic = value.get("source_topic")
        payload = value.get("payload") or {}
        if not isinstance(payload, dict):
            return
        ref["source_topic"] = source_topic
        ref["json_pointer"] = "/payload"
        if source_topic == "v3.capture_transport" and payload.get("event_type") == "public_runtime_evidence_loss":
            self._append(self.gaps, {"source": ref, **payload}, "gaps")
        if source_topic == "v3.hri_event":
            self._append(self.events, {"source": ref, "time_ns": _stamp(payload, source["log_time_ns"]),
                "kind": "voice", **_pick(payload, "event_type", "job_id", "request_id", "status", "text", "reason", "clock_epoch")}, "events")
        if source_topic != "v3.public_runtime_event":
            return
        producer, sequence = payload.get("producer_id"), payload.get("event_sequence")
        if producer and type(sequence) is int:
            previous = self.previous.get(producer)
            if previous is not None and sequence != previous + 1:
                self._append(self.gaps, {"producer_id": producer, "after_sequence": previous,
                    "next_sequence": sequence, "source": ref}, "gaps")
            self.previous[producer] = sequence
            self.dropped[producer] = max(payload.get("evidence_dropped", 0), self.dropped.get(producer, 0))
        kind = payload.get("kind")
        self.counts["host:" + str(kind)] += 1
        self.bytes["host:" + str(kind)] += len(raw)
        data = payload.get("value") or {}
        if not isinstance(data, dict):
            return
        ref.update(event_sequence=sequence, producer_id=producer)
        event = {"source": ref, "time_ns": _stamp(data, payload.get("publication_time_ns", source["log_time_ns"])),
            "clock_epoch": payload.get("clock_epoch"), "kind": kind,
            **_pick(data, "run_id", "skill_run_id", "goal_id", "behavior_id", "mission_id", "action", "reason", "event_type")}
        if kind == "brain":
            run_id, life = data.get("skill_run_id"), data.get("life") or {}
            if not run_id:
                return
            if run_id not in self.runs and len(self.runs) >= LIMIT:
                self.omitted["runs"] += 1
                return
            run = self.runs.setdefault(run_id, {"run_id": run_id, "skill": data.get("skill"),
                "start_ns": None, "end_ns": None, "terminal": None})
            run.update(goal_id=data.get("goal_id"), phase=life.get("phase"),
                visits_completed=life.get("home_visits_completed", 0),
                visits_announced=life.get("home_visits_announced", 0))
            run["declared_context"] = {**_pick(life, "program", "started_ns", "autonomous_started_ns", "activity_s", "execution_id"),
                                       "origin": data.get("origin")}
            if data.get("kind") == "LIFE_STARTED":
                run["start_ns"] = event["time_ns"]
            if data.get("kind") in TERMINAL:
                run.update(end_ns=event["time_ns"], terminal=data["kind"], reason=data.get("reason"))
            for key in ("home_report", "return_outcome"):
                if key in life:
                    run[key] = life[key]
            activity = life.get("activity") or {}
            identity = (run_id, life.get("execution_id"), activity.get("activity_id"))
            if activity.get("activity_id"):
                if identity not in self.activities and len(self.activities) >= LIMIT:
                    self.omitted["activities"] += 1
                    return
                row = self.activities.setdefault(identity, {"run_id": run_id,
                    "execution_id": life.get("execution_id"), "activity_id": activity["activity_id"],
                    "selection_observed": False, "end_ns": None})
                row.update(_pick(activity, "type", "skill", "parameters", "target", "target_evidence", "selected_ns",
                    "purpose", "speech", "behavior_id", "outcome", "node_id", "plan_id"))
                row["clock_epoch"] = event["clock_epoch"]
                if data.get("kind") == "LIFE_ACTIVITY_SELECTED":
                    row.update(selection_observed=True, selection_source=ref)
                if data.get("kind") in {"LIFE_ACTIVITY_COMPLETED", "LIFE_ACTIVITY_BLOCKED", "LIFE_ACTIVITY_INTERRUPTED", "HOME_INSPECTION_UNCONFIRMED"}:
                    row.update(end_ns=event["time_ns"], outcome_event=data["kind"], end_source=ref)
                event.update(activity_id=activity["activity_id"], execution_id=life.get("execution_id"))
            event.update(event_type=data.get("kind"), run_id=run_id,
                **_pick(life, "phase"), **_pick(activity, "skill", "target", "outcome"))
            if data.get("kind") in QUIET:
                return
        elif kind == "behavior":
            bid = data.get("behavior_id")
            if not bid:
                return
            key = data.get("lifecycle"), data.get("reason"), data.get("mission_id")
            self.behaviors[bid] = _pick(data, "behavior_id", "mission_id", "name", "lifecycle", "reason", "result")
            if self.last_behavior.get(bid) == key:
                return
            self.last_behavior[bid] = key
            event.update(_pick(data, "name", "lifecycle", "result"))
        elif kind == "skill_audio":
            event.update(_pick(data, "parameters", "result"))
        elif kind == "skill":
            event.update(_pick(data, "state", "name", "error", "result"))
            returned = data.get("result")
            run = self.runs.get(data.get("run_id"))
            if run is not None and isinstance(returned, dict) and isinstance(returned.get("report"), dict):
                run["home_report"] = returned["report"]
        elif kind == "evidence_loss":
            self._append(self.gaps, {"source": ref, **data}, "gaps")
            return
        else:
            return
        self._append(self.events, event, "events")

    def finish(self, integrity, source, run_id):
        if run_id is not None and run_id not in self.runs:
            raise ValueError("run_id not found in recorded Brain events: " + run_id)
        activities = list(self.activities.values())
        bindings = {}
        for row in activities:
            behavior = self.behaviors.get(row.get("behavior_id")) or {}
            row["behavior"] = behavior
            if behavior.get("mission_id"):
                bindings.setdefault(behavior["mission_id"], []).append(row["activity_id"])
        for sample in self.ticks:
            sample["activity_ids"] = bindings.get(sample["mission_id"], [])
        for event in self.events:
            if event.get("kind") == "native" and len(bindings.get(event.get("mission_id"), [])) == 1:
                activity = next(a for a in activities if a["activity_id"] == bindings[event["mission_id"]][0])
                event.update(run_id=activity["run_id"], activity_id=activity["activity_id"])
            if event.get("behavior_id"):
                matches = [a for a in activities if a.get("behavior_id") == event["behavior_id"]]
                if len(matches) == 1:
                    event.update(run_id=matches[0]["run_id"], activity_id=matches[0]["activity_id"])
        # A speech request's result can bind later job events. A request alone
        # never proves PLAYED. Unbound voice events remain visible separately.
        jobs = {e["result"]["job_id"]: e.get("run_id") for e in self.events
                if isinstance(e.get("result"), dict) and e["result"].get("job_id") and e.get("run_id")}
        for event in self.events:
            job = event.get("job_id") or event.get("request_id")
            if job in jobs:
                event["run_id"] = jobs[job]
        unassigned = sum(1 for e in self.events if not e.get("run_id"))
        runs = [r for r in self.runs.values() if run_id is None or r["run_id"] == run_id]
        events = [e for e in self.events if run_id is None or e.get("run_id") in {None, run_id}]
        activities = [a for a in activities if run_id is None or a["run_id"] == run_id]
        warnings = []
        health_counts = Counter((item.get("device_id"), item.get("state"), item.get("reason"))
            for sample in self.ticks for item in sample.get("device_health", ()) if item.get("state") != "OK")
        if integrity.get("source_integrity") != "COMPLETE":
            warnings.append("Az MCAP sérült vagy befejezetlen; csak a visszanyert üzenetek látszanak.")
        if self.gaps or any(self.dropped.values()):
            warnings.append("Jelzett eseményvesztés/sequence-hiány van; a mozzanatsor nem teljes.")
        if self.omitted or self.decode_errors:
            warnings.append("A nézet korlát vagy dekódolási hiba miatt adatot hagyott ki.")
        if any(r["start_ns"] is None or r["end_ns"] is None for r in runs):
            warnings.append("Legalább egy futás kezdete vagy vége nincs meg; a hiány nem siker.")
        if any(not a["selection_observed"] or a["end_ns"] is None for a in activities):
            warnings.append("Van hiányos activity-intervallum; a befejezést nem következtetjük ki.")
        if len({e.get("clock_epoch") for e in events if e.get("clock_epoch")}) > 1:
            warnings.append("Több host clock_epoch szerepel; az epochok ideje nem hasonlítható össze.")
        return {"schema": "R2B4_ACTIVITY_REVIEW_V1", "scope": "RECORDED_BEHAVIOR_REVIEW",
            "source": {"path": str(source), "sha256": integrity.get("source_snapshot_sha256"),
                "snapshot_size": integrity.get("source_stat_before", [0, 0, None])[2],
                "integrity": integrity.get("source_integrity")},
            "coverage": {"warnings": warnings, "counts": dict(self.counts), "host_bytes": dict(self.bytes),
                "reported_dropped_cumulative_by_producer": self.dropped, "gaps": self.gaps,
                "unassigned_events": unassigned, "omitted": dict(self.omitted), "decode_errors": self.decode_errors,
                "native_device_health": [dict(device_id=key[0], state=key[1], reason=key[2], samples=count)
                                         for key, count in health_counts.most_common()],
                "native_scope": "capture-wide sampled ticks; activity binding only by explicit mission_id",
                "time_basis": "original monotonic timestamps and clock_epoch; no UTC/ROS conversion",
                "limits": "Sampled estimates are not independent physical truth; absence of a loss marker does not prove completeness."},
            "runs": runs, "activities": activities,
            "events": sorted(events, key=lambda e: (e["time_ns"], e["source"]["message_id"])),
            "native_samples": self.ticks}


def build(source, run_id=None):
    path = Path(source).expanduser().absolute()
    if path.is_symlink() or not path.is_file():
        raise ValueError("activity input must be a regular, non-symlink MCAP")
    review = ActivityReview()
    integrity = Scanner(path, on_message=review.consume).scan()
    return review.finish(integrity, path, run_id)


def _trajectory(report):
    panels = []
    for pose_key in ("local_pose", "global_pose"):
        points = []
        for sample in report["native_samples"]:
            pose = sample["poses"].get(pose_key) or {}
            if all(type(pose.get(k)) in (int, float) and math.isfinite(pose[k]) for k in ("x_m", "y_m")):
                points.append((sample, pose))
        if not points:
            continue
        xs, ys = [p["x_m"] for _, p in points], [p["y_m"] for _, p in points]
        lo_x, lo_y, hi_x, hi_y = min(xs)-.3, min(ys)-.3, max(xs)+.3, max(ys)+.3
        scale = min(680/(hi_x-lo_x), 330/(hi_y-lo_y))
        def xy(p):
            return 25+(p["x_m"]-lo_x)*scale, 365-(p["y_m"]-lo_y)*scale
        lines, previous = [], None
        for sample, pose in points:
            x, y = xy(pose)
            if previous is not None:
                old_sample, old_pose = previous
                if (pose.get("frame_id") == old_pose.get("frame_id")
                        and sample["localization_generation"] == old_sample["localization_generation"]
                        and 0 < sample["time_ns"]-old_sample["time_ns"] <= 500_000_000):
                    a, b = xy(old_pose)
                    color = "#167d8d" if sample["activity_ids"] else "#8e98a4"
                    lines.append(f'<line x1="{a:.1f}" y1="{b:.1f}" x2="{x:.1f}" y2="{y:.1f}" stroke="{color}"/>')
            goal = sample.get("target_pose") or {}
            if goal.get("frame_id") == pose.get("frame_id") and all(type(goal.get(k)) in (int, float) for k in ("x_m", "y_m")):
                a, b = xy(goal)
                if previous is None or sample["mission_id"] != previous[0]["mission_id"]:
                    lines.append(f'<path d="M {a-4:.1f} {b-4:.1f} l 8 8 m -8 0 l 8 -8" stroke="#c55b25"><title>{html.escape(str(sample["mission_id"]))}</title></path>')
            previous = sample, pose
        panels.append(f'<figure><figcaption>{pose_key}: mintavett becsült pálya (m); narancs × = kért Nav2-cél, türkiz = explicit activity-kötés</figcaption><svg viewBox="0 0 740 390" role="img">{"".join(lines)}</svg></figure>')
    return "".join(panels)


def render(report):
    escape = lambda value: html.escape(str(value))
    dump = lambda value: html.escape(json.dumps(value, ensure_ascii=False, indent=2))
    bases = {}
    for event in report["events"]:
        epoch = event.get("clock_epoch")
        bases[epoch] = min(bases.get(epoch, event["time_ns"]), event["time_ns"])
    rows = []
    for event in report["events"]:
        text = f'{event.get("event_type") or event["kind"]} {event.get("skill") or event.get("name") or event.get("action") or ""}'
        state = event.get("lifecycle") or event.get("phase") or event.get("state") or ""
        result = event.get("result") or event.get("outcome") or {}
        result = result if isinstance(result, dict) else {}
        brief = result.get("status") or result.get("reason") or event.get("reason") or ""
        if event["kind"] == "native":
            state = (event.get("navigation") or {}).get("status", "")
            brief = str(event.get("safety"))
        epoch = event.get("clock_epoch")
        rows.append(f'<tr><td>{(event["time_ns"]-bases[epoch])/1e9:.2f}<br><small>{escape(str(epoch)[:8] if epoch else "natív / forrásidő")}</small></td><td>{escape(text)}</td><td>{escape(state)} {escape(brief)}</td><td><details><summary>{escape(event.get("activity_id") or event.get("run_id") or "nem társított")}</summary><pre>{dump(event)}</pre></details></td></tr>')
    activities = "".join(f'<details><summary>{escape(a.get("skill"))} · {escape(a.get("target"))} · {escape(a.get("outcome_event") or "nincs rögzített lezárás")}</summary><pre>{dump(a)}</pre></details>' for a in report["activities"])
    warnings = "".join(f'<li>{escape(w)}</li>' for w in report["coverage"]["warnings"])
    native = Counter((s["safety"].get("safety_decision"), s["safety"].get("reason")) for s in report["native_samples"])
    safety = "".join(f'<li>{escape(k)}: {v} minta</li>' for k, v in native.items())
    return f'''<!doctype html><html lang="hu"><meta charset="utf-8"><title>R2B4 tevékenységvizsgálat</title>
<style>body{{font:16px system-ui;margin:2em auto;max-width:1180px;padding:0 1em;color:#18323c;background:#f7f9fa}}h1,h2{{color:#125969}}table{{border-collapse:collapse;width:100%;font-size:14px}}td,th{{text-align:left;padding:.6em;border-bottom:1px solid #ccd5da;vertical-align:top}}pre{{white-space:pre-wrap;overflow-wrap:anywhere;font-size:12px}}details{{padding:.5em;background:white;margin:.3em 0}}input{{padding:.6em;width:90%}}svg{{background:white;width:100%;max-height:420px}}.warning{{background:#fff0ce;padding:1em}}small{{overflow-wrap:anywhere}}</style>
<h1>R2B4 · Tevékenységvizsgálat</h1><p>Rögzített döntések, mozzanatok és eredmények. Fejlesztői nézet, fizikai minősítést nem ad.</p>
<small>{escape(report["source"]["path"])}<br>SHA-256: {escape(report["source"]["sha256"])}</small>
<div class="warning"><b>Forráshatárok</b><ul>{warnings or '<li>A vizsgált határokon nincs jelzett hiány; ez nem veszteségmentességi bizonyíték.</li>'}</ul><p>Idő: eredeti monotonic; azonos clock_epoch értékek hasonlíthatók. Kép, hangkérés és odometria önmagában nem humán igazolás.</p></div>
<h2>Futások</h2><pre>{dump(report["runs"])}</pre>
<h2>Megközelítések és más tevékenységek</h2><p>A részletekben: szándék, cél, eredeti target-kötés, behavior-eredmény, mért távolság/irány és visszakereshető MCAP-üzenet.</p>{activities}
<h2>Mozgás</h2><p>Capture-szintű natív minták; hiány, frame- vagy generációváltás megszakítja a vonalat. Ez becsült odometriai pálya, nem független pozíciómérés. Tervezett útvonal nem kerül kikövetkeztetésre.</p>{_trajectory(report)}<ul>{safety}</ul>
<h2>Eseményidővonal</h2><p>Az idő az első megjelenített eseményhez képest másodpercben látszik; az eredeti idők a részletekben maradnak. A beszédkérés külön esemény a PLAYED visszaigazolástól. Nem társított események is láthatók.</p>
<input id="filter" aria-label="Idővonal szűrése" placeholder="Szűrés: tárgy, skill, BLOCKED, PLAYED, azonosító…"><table><thead><tr><th>s</th><th>Mozzanat</th><th>Állapot / ok</th><th>Forrás és részletek</th></tr></thead><tbody id="events">{"".join(rows)}</tbody></table>
<h2>Adatlefedettség</h2><pre>{dump(report["coverage"])}</pre>
<script>document.getElementById('filter').addEventListener('input',e=>{{const q=e.target.value.toLocaleLowerCase();for(const r of document.querySelectorAll('#events tr'))r.hidden=!r.textContent.toLocaleLowerCase().includes(q);}});</script></html>'''


def export(source, output, run_id=None):
    report = build(source, run_id)
    destination = Path(output)
    destination.mkdir(parents=True, exist_ok=False)
    (destination / "activity.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    (destination / "activity.html").write_text(render(report))
    return {"html": str((destination / "activity.html").resolve()),
        "json": str((destination / "activity.json").resolve()), "runs": len(report["runs"]),
        "activities": len(report["activities"]), "warnings": report["coverage"]["warnings"]}
