"""Factual local report of a completed HOME work window, also after restart.

World owns the run ledger and its archive. Historical coordinates grant no
motion permission. Optional speech delivery is separate from the report.
"""
from collections import Counter

from r2b4_orchestration.object_names import object_name


async def run(robot, run_id: str, announce: bool = True, timeout_s: float = 15):
    from r2b4_orchestration.basic_skill_support import seconds
    seconds(timeout_s, maximum=60)
    if not isinstance(run_id, str) or not 0 < len(run_id) <= 128:
        raise ValueError("run_id must be bounded nonempty text")
    if type(announce) is not bool:
        raise ValueError("announce must be bool")
    history_error = False
    summary = None
    for entity in ("skill:run:"+run_id, "home:run:"+run_id):
        result = await robot.skill.invoke("query_world", entity_id=entity, domain="task_experience", limit=64)
        values = {row["attribute"]: row["value"] for row in result.get("facts", ())
                  if row.get("entity_id") == entity and row.get("domain") == "task_experience" and row.get("value") is not None}
        source = "WORLD_FACTS"
        summary = values.get("summary")
        if summary is None or summary.get("attempt_count", 0) and "visits" not in values:
            result = await robot.skill.invoke("query_world", entity_id=entity, domain="task_experience",
                                             kind="memories", limit=64)
            status = result.get("memory_status") or {}
            if result.get("truncated") or status.get("error") or not status.get("available"):
                history_error = True
                continue
            # Each archived ledger is a full snapshot. Choose the latest version;
            # concatenation would count the same visit repeatedly.
            values = {}
            for row in sorted(result.get("memories", ()), key=lambda row: row["memory_sequence"]):
                event = row["event"]
                observation = event["observation"]
                if event.get("accepted") and observation.get("entity_id") == entity:
                    values[observation["attribute"]] = observation["value"]
            summary = values.get("summary")
            source = "MEMORY_ARCHIVE"
        if summary is not None:
            break
    if summary is None and history_error:
        raise RuntimeError("HOME_REPORT_HISTORY_UNAVAILABLE")
    if (not summary or summary.get("run_id") != run_id
            or summary.get("phase") not in {"WINDOW_ENDED", "ABORTED"}):
        raise RuntimeError("HOME_REPORT_RUN_NOT_FINISHED")
    attempts = values.get("visits", {}).get("attempts", [])
    visits = [row for row in attempts if row["status"] == "COMPLETED"]
    incomplete = [row for row in attempts if row["status"] != "COMPLETED"]
    announced = sum((row.get("announcement") or {}).get("status") == "PLAYED" for row in visits)
    if (len(attempts) != summary["attempt_count"] or len(visits) != summary["visits_completed"]
            or announced != summary["visits_announced"]
            or any(row.get("run_id") != run_id for row in attempts)):
        raise RuntimeError("HOME_REPORT_LEDGER_INCOMPLETE")
    names = Counter(object_name(row["label"]) for row in visits)
    text = ("Felkerestem és megjegyeztem: " + ", ".join(f"{count} {name}" for name, count in names.items()) + "."
            if visits else "Ebben a futásban nem fejeztem be tárgylátogatást.")
    if incomplete:
        text += f" {len(incomplete)} tárgylátogatási kísérlet kimaradt vagy akadályba ütközött."
    audio = {"status": "DISABLED"}
    if announce:
        try:
            audio = await robot.skill.invoke("speak", text=text, timeout_s=timeout_s)
        except (OSError, RuntimeError, TimeoutError) as exc:
            audio = {"status": "UNCONFIRMED", "error": str(exc)[:256]}
    return {"run_id": run_id, "visits": visits, "incomplete": incomplete, "text": text,
            "phase": summary["phase"], "source": source, "announcement": audio,
            "visits_announced": announced, "history_gap": bool(result.get("history_gap"))}
