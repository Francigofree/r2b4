"""TMP4: a failed place may be revisited only with new canonical evidence."""
from copy import deepcopy

import pytest

from robot_skills.home_life import choose_home_object
from robot_skills.visit_object import Task
from r2b4_orchestration.object_memory import home_object_scope, visit_candidates


def scene(now):
    source = dict(tracker_generation="tracker", vision_generation="camera", odometry_epoch={"session": 1})
    obj = dict(entity_id="object:chair-new", track_id="chair-new", label="chair", kind="live",
               stationary=True, x_m=2., y_m=0., distance_m=2., **source)
    landmark = dict(obj, entity_id="object_landmark:chair", track_epoch="boot", clock_epoch="boot",
                    validity_scope={"map_id": "map", "runtime_pid": 123},
                    image_measurement_ns=now-20_000_000, range_scan_ns=now-30_000_000)
    attempt = dict(target="object:chair-old", landmark_id=landmark["entity_id"], label="chair",
                   status="UNCONFIRMED", reason="OBJECT_NOT_REOBSERVED", time_ns=1_000_000_000,
                   x_m=2., y_m=0., scope=home_object_scope(obj))
    memory = dict(objects=[obj], object_landmarks=[landmark], home_attempts=[attempt],
                  object_context={"clock_epoch": "boot"})
    env = dict(state="OBSERVING", observed_monotonic_ns=now, fresh_object_ids=[obj["track_id"]])
    return memory, env


@pytest.mark.parametrize("problem", ["cooldown", "image", "range", "future", "old_scan", "memory_only",
                                      "other_track", "other_epoch", "completed", "second_attempt", "legacy", "legacy_identity"])
def test_failed_visit_is_not_renewed_by_time_queries_or_unrelated_observations(problem):
    now = 40_000_000_000
    memory, env = scene(now)
    landmark, obj = memory["object_landmarks"][0], memory["objects"][0]
    if problem == "cooldown":
        memory["home_attempts"][0]["time_ns"] = now-1_000_000_000
    elif problem in {"image", "range"}:
        landmark["image_measurement_ns" if problem == "image" else "range_scan_ns"] = 1_000_000_000
    elif problem == "future":
        landmark["range_scan_ns"] = now+1
    elif problem == "old_scan":
        landmark["range_scan_ns"] = now-500_000_000
    elif problem == "memory_only":
        memory["objects"] = [dict(landmark, kind="last_known")]
        env["fresh_object_ids"] = []
    elif problem == "other_track":
        obj["track_id"] = "different-chair"
        env["fresh_object_ids"] = [obj["track_id"]]
    elif problem == "other_epoch":
        landmark["track_epoch"] = "previous-boot"
    elif problem == "completed":
        memory["home_attempts"][0]["status"] = "COMPLETED"
    elif problem == "second_attempt":
        memory["home_attempts"].append(dict(memory["home_attempts"][0], time_ns=2_000_000_000))
    elif problem == "legacy":
        memory["home_attempts"][0].pop("time_ns")
    elif problem == "legacy_identity":
        memory["home_attempts"][0].pop("landmark_id")
    assert not visit_candidates(memory, env, now)
    assert choose_home_object(dict(memory_context=memory, environment=env), now) is None


def test_new_canonical_track_reopens_one_attempt_for_home_and_direct_visit_without_rewriting_history():
    now = 40_000_000_000
    memory, env = scene(now)
    before = deepcopy(memory)
    context = dict(memory_context=memory, environment=env)
    home = choose_home_object(context, now)
    direct = Task.request({"entity_id": "object_landmark:chair"}, context, now)
    assert home == direct and home["target_evidence"]["landmark_id"] == "object_landmark:chair"
    assert home["target_evidence"]["track_id"] == "chair-new"
    assert memory == before  # Selection never updates last-seen or the World ledger.
    memory["home_attempts"].append(dict(memory["home_attempts"][0], time_ns=now))
    later = now+40_000_000_000
    env["observed_monotonic_ns"] = later
    memory["object_landmarks"][0].update(image_measurement_ns=later, range_scan_ns=later)
    assert not visit_candidates(memory, env, later)
