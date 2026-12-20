"""Replay sampled, closed camera/LiDAR fusion inputs from the original MCAP.

This checks ROI geometry and exclusive return assignment. Visual identity,
range history, native Following and unsampled frames are outside this scope.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from types import SimpleNamespace

from r2b4_perception.person_fusion import (
    PersonFusionConfig, PersonImageDetection, localize_person_candidates,
)
from v3.mcap_reader import McapReader


def equivalent(expected, actual):
    # CPython 3.12 introduced compensated float summation; the ROS edge uses
    # 3.12 while the native host uses 3.11. Geometry may differ by a few ULPs.
    # Point ownership, candidate counts, keys and sequence remain exact.
    if isinstance(expected, dict) and isinstance(actual, dict):
        return expected.keys() == actual.keys() and all(equivalent(expected[k], actual[k]) for k in expected)
    if isinstance(expected, list) and isinstance(actual, list):
        return len(expected) == len(actual) and all(equivalent(a, b) for a, b in zip(expected, actual))
    if isinstance(expected, float) and isinstance(actual, float):
        return math.isclose(expected, actual, abs_tol=1e-12, rel_tol=1e-12)
    return expected == actual


def replay_sample(sample):
    if sample.get("schema") != "R2B4_CAMERA_LIDAR_FUSION_SAMPLE_V1":
        raise ValueError("unsupported camera/LiDAR sample")
    values = sample["inputs"]
    detections = []
    for raw in values["detections"]:
        raw = dict(raw)
        if raw.get("box_planes_base") is not None:
            raw["box_planes_base"] = tuple(tuple(n) for n in raw["box_planes_base"])
        detections.append(PersonImageDetection(**raw))
    groups = localize_person_candidates(tuple(detections),
        tuple(tuple(p) for p in values["points"]), SimpleNamespace(**values["scan_pose"]),
        SimpleNamespace(**values["detection_pose"]), PersonFusionConfig(**values["config"]))
    return json.loads(json.dumps([asdict(g) for g in groups], allow_nan=False))


def replay(source):
    reader = McapReader(source)
    structure = reader.inspect()
    if not structure.valid:
        raise ValueError("invalid source MCAP: "+str(structure.errors))
    seen, matched, mismatch = set(), 0, None
    for message, event in reader.iter_json_messages(topics=("/r2b4/event",)):
        if event.get("source_topic") != "v3.following_observation":
            continue
        perception = event.get("payload", {}).get("following", {}).get("perception") or {}
        sample = perception.get("fusion_sample")
        if sample is None:
            continue
        identity = (perception.get("tracker_generation"), sample["image_sequence"], sample["measurement_ns"])
        if identity in seen:
            continue
        seen.add(identity)
        actual = replay_sample(sample)
        if equivalent(sample["expected"], actual):
            matched += 1
        elif mismatch is None:
            mismatch = dict(message_sequence=message.sequence, image_sequence=sample["image_sequence"],
                measurement_ns=sample["measurement_ns"], expected=sample["expected"], actual=actual)
    return dict(schema="R2B4_CAMERA_LIDAR_FUSION_REPLAY_V1",
        status="DIVERGENCE" if mismatch else "MATCH" if seen else "INCONCLUSIVE",
        scope="sampled_stateless_camera_lidar_geometry_and_return_ownership",
        source=str(Path(source).resolve()), source_sha256=reader.sha256(),
        samples=len(seen), matched=matched, first_mismatch=mismatch,
        comparison=dict(float_abs_tolerance=1e-12, float_rel_tolerance=1e-12, ownership="exact"),
        continuous_tracking_replay=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    result = replay(args.source)
    if args.output is not None:
        with args.output.open("x") as output:
            json.dump(result, output, indent=2, allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k != "first_mismatch"}, sort_keys=True))
    return 0 if result["status"] == "MATCH" else 1


if __name__ == "__main__":
    raise SystemExit(main())
