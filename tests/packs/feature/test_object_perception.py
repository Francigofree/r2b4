"""Identity survives image/range gaps; physical evidence never gains freshness."""
import math

from test_person_fusion_candidates import config, detection, integrate, surface
from test_person_tracker import pose, wire
from r2b4_perception.following_perception import FollowingPerception
from r2b4_perception.object_localization import ObjectLocalizer, TrackingPoseHistory
from r2b4_perception.object_tracking import ObjectObservation, ObjectTracker
from r2b4_navigation.navigation_bridge import FollowingEvidenceFence


def test_fresh_image_identity_survives_range_failure_longer_than_old_spatial_memory(config):
    tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    for sequence in range(2, 36):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        integrate(tracker, stamp, sequence, ((.7,0.),))
        objects = tracker.object_snapshot(stamp)
        assert [o["object_id"] for o in objects] == [first.track_id]
        assert objects[0]["image_measurement_ns"] == stamp
        assert objects[0]["range_measurement_ns"] == first.measurement_monotonic_ns
        assert objects[0]["range_valid_until_ns"] == first.prediction_valid_until_ns
    assert not tracker.tracks(stamp)
    fresh, = integrate(tracker, stamp+100_000_000, 36, surface(2.03))
    assert fresh.track_id == first.track_id
    assert fresh.measurement_monotonic_ns == stamp+100_000_000


def test_generic_classes_share_one_tracker_but_only_person_can_bind_motion(config):
    owner = FollowingPerception(config)
    owner.bind_motion()
    owner.tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    stamp = 1_000_000_000
    owner.add_pose(pose(stamp))
    owner.add_scan(stamp, surface())
    state = wire(stamp)
    state["detection"]["detections"][0].update(label="coco-56", class_id=56)
    owner._wire.append(state)
    assert owner.poll(stamp+10_000_000) is None
    scene = owner.snapshot()
    assert not scene["tracks"]
    assert scene["objects"][0]["label"] == "coco-56"
    assert scene["objects"][0]["range_measurement_ns"] == stamp
    assert scene["bound_track_id"] is None


def test_brief_visual_occlusion_keeps_identity_and_original_range_expiry(config):
    tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    for sequence in range(2,12):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        integrate(tracker, stamp, sequence, (), ())
    identity, = tracker.object_snapshot(stamp)
    assert identity["object_id"] == first.track_id
    assert identity["image_measurement_ns"] == 1_000_000_000
    assert not tracker.tracks(stamp)
    fresh, = integrate(tracker, stamp+100_000_000, 12, surface())
    assert fresh.track_id == first.track_id and fresh.measurement_monotonic_ns > stamp
    # Expired identities cannot become the old bound subject after a long gap.
    late, = integrate(tracker, stamp+4_000_000_000, 13, surface())
    assert late.track_id != first.track_id


def test_object_assignment_uses_original_time_class_and_global_matching():
    t = ObjectTracker(generation="scene",retention_ns=2_500_000_000)
    a = ObjectObservation("person",.9,(0.,0.,.3,1.))
    b = ObjectObservation("coco-56",.8,(.4,0.,.7,1.))
    original = t.update((a,b),measurement_ns=1_000_000_000)
    updated = t.update((b,a),measurement_ns=1_317_000_000)
    assert {x.observation.label:x.object_id for x in original} == {
        x.observation.label:x.object_id for x in updated}
    assert all(x.measurement_ns == 1_317_000_000 for x in updated)
    assert all(x.measurement_ns == 1_317_000_000 for x in t.tracks(1_900_000_000))


def test_model_labels_with_spaces_are_preserved_without_invalid_track_ids(config):
    from dataclasses import replace
    from r2b4_orchestration.value_contracts import require_token
    tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    integrate(tracker, 1_000_000_000, 1, surface(), (replace(detection(), label="dining table"),))
    obj, = tracker.object_snapshot(1_000_000_000)
    require_token(obj["object_id"], "object identity")
    assert obj["label"] == "dining table"
    assert obj["range_measurement_ns"] == 1_000_000_000


def test_range_hold_cannot_reauthorize_a_queued_older_proposal():
    fence = FollowingEvidenceFence()
    assert fence.permits(1_000_000_000)
    # A too-close/low-quality measurement can revoke before its age expires.
    fence.hold(1_000_000_000)
    assert not fence.permits(1_000_000_000)
    assert fence.permits(1_050_000_000)
    # Arrival of the new valid measurement never makes the old one eligible.
    assert not fence.permits(1_000_000_000)


def test_object_class_filter_precedes_public_packet_bound():
    from r2b4_perception.person_protocol import compact_person_snapshot
    class Scene:
        def snapshot(self):
            return {"objects": [dict(label="person",object_id=f"person-{i}") for i in range(8)]
                + [dict(label="coco-56",object_id="chair")]}
    state = compact_person_snapshot(Scene(),1,objects=True,label="coco-56")
    assert [t["object_id"] for t in state["objects"]] == ["chair"]
    assert not state["truncated"]


def test_turning_through_pi_preserves_world_direction_identity(config):
    tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    from r2b4_perception.object_localization import ObjectImageObservation, TrackingPose, TrackingScan
    ids = []
    for sequence,yaw in enumerate((3.10,-3.10,-3.05),1):
        stamp = 1_000_000_000+sequence*100_000_000
        bearing = math.atan2(math.sin(math.pi-yaw),math.cos(math.pi-yaw))
        p = TrackingPose(stamp,0.,0.,yaw,2)
        tracker.add_scan(TrackingScan(p,((2*math.cos(bearing),2*math.sin(bearing)),)))
        image = ObjectImageObservation("camera",sequence,sequence,stamp,stamp,(detection(bearing),))
        assert tracker.process(image,p,now_ns=stamp)
        ids.append(tracker.object_snapshot(stamp)[0]["object_id"])
    assert len(set(ids)) == 1


def test_weak_detections_only_continue_recent_matching_identity():
    from dataclasses import replace
    t = ObjectTracker(generation="scene", retention_ns=2_500_000_000)
    strong = ObjectObservation("person", .8, (0., 0., .3, 1.))
    weak = replace(strong, confidence=.3)
    # A weak detection, including one above the motion retention threshold,
    # cannot create a subject for motion to acquire.
    assert t.update((weak,), measurement_ns=1_000_000_000) == ()
    original, = t.update((strong,), measurement_ns=1_100_000_000)
    for i in range(1, 41):
        stamp = 1_100_000_000+i*100_000_000
        recovered, = t.update((weak,), measurement_ns=stamp)
        assert recovered.object_id == original.object_id
        assert recovered.measurement_ns == stamp and recovered.observation.confidence == .3
    assert t.stats["low_confidence_matches"] == 40
    # A distant/class-mismatched weak detection cannot refresh the bound ID.
    assert t.update((replace(weak, box=(.5, 0., .8, 1.)),
        replace(weak, label="coco-56")), measurement_ns=stamp+100_000_000) == ()
    # Weak proposals cannot resurrect an identity after a long observation gap.
    assert t.update((weak,), measurement_ns=stamp+500_000_000) == ()
    assert t.tracks(stamp+500_000_000)[0].measurement_ns == stamp
    assert not t.tracks(stamp+2_600_000_000)


def test_high_confidence_association_precedes_closer_weak_proposal():
    t = ObjectTracker(generation="scene", retention_ns=2_500_000_000)
    original = ObjectObservation("person", .9, (0., 0., .3, 1.))
    strong = ObjectObservation("person", .8, (.05, 0., .35, 1.))
    weak = ObjectObservation("person", .3, (0., 0., .3, 1.))
    first, = t.update((original,), measurement_ns=1_000_000_000)
    updated, = t.update((weak, strong), measurement_ns=1_100_000_000)
    assert updated.object_id == first.object_id and updated.observation_index == 1
    assert updated.observation == strong


def test_candidate_pool_reaches_following_without_changing_presence_or_evidence_age(config):
    from copy import deepcopy
    owner = FollowingPerception(config)
    owner.bind_motion()
    owner.tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    start = 1_000_000_000
    for i in range(41):
        stamp = start+i*100_000_000
        state = wire(stamp, sequence=i+1)
        state["detection"]["tracking_candidates"] = deepcopy(state["detection"]["detections"])
        state["detection"]["tracking_projections"] = deepcopy(state["detection"]["projections"])
        if i:
            state["detection"]["detections"] = []
            state["detection"]["projections"] = []
            state["detection"]["tracking_candidates"][0]["confidence"] = .3
        owner.add_pose(pose(stamp))
        owner.add_scan(stamp, surface())
        owner._wire.append(state)
        target = owner.poll(stamp+20_000_000)
        assert target is not None
        if not i:
            bound = target.track_id
        assert target.track_id == bound
        assert target.measurement_ns == stamp
        assert target.valid_until_ns == stamp+config["person_track_prediction_max_age_ns"]
    # Reading fresh sensors cannot renew the last image or keep motion alive.
    owner.add_pose(pose(stamp+400_000_000))
    owner.add_scan(stamp+400_000_000, surface())
    assert owner.poll(stamp+400_000_000) is None
    assert owner.bound_identity_valid(stamp+400_000_000)
    assert owner.snapshot()["counters"]["low_confidence_matches"] == 40


def test_weak_box_cannot_resolve_ambiguous_strong_subjects():
    t = ObjectTracker(generation="scene", retention_ns=2_500_000_000)
    t.update((ObjectObservation("person", .9, (0., 0., .3, 1.)),),
        measurement_ns=1_000_000_000)
    assert t.update((ObjectObservation("person", .9, (.05, 0., .35, 1.)),
        ObjectObservation("person", .8, (.06, 0., .36, 1.)),
        ObjectObservation("person", .3, (0., 0., .3, 1.))),
        measurement_ns=1_100_000_000) == ()
    assert t.tracks(1_100_000_000)[0].measurement_ns == 1_000_000_000


def test_five_hz_observation_gap_is_prediction_without_measurement_renewal():
    from tools.nav2_planner import _person_config, _resolved_config
    from rig import ROOT
    from r2b4_perception.contracts import TrackEstimateStatus
    resolved = _resolved_config(ROOT)
    assert resolved.runtime.sensor_inputs.camera_device.fps == 5
    config = _person_config(resolved)
    owner = FollowingPerception(config)
    owner.bind_motion()
    owner.tracker = ObjectLocalizer(generation="objects", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    stamp = 1_000_000_000
    owner.add_pose(pose(stamp))
    owner.add_scan(stamp, surface())
    owner._wire.append(wire(stamp))
    original = owner.poll(stamp+100_000_000)
    assert original is not None
    measurements = owner.tracker.stats["spatial_measurements"]
    for age in (200_000_000, 400_000_000, 800_000_000, 1_500_000_000):
        owner.add_pose(pose(stamp+age))
        assert owner.poll(stamp+age) == original
        assert owner.tracker.stats["spatial_measurements"] == measurements
        assert owner.tracker.object_snapshot(stamp+age)[0]["image_measurement_ns"] == stamp
    target, = owner.tracker.tracks(stamp+1_500_000_000)
    assert target.estimate_status is TrackEstimateStatus.PREDICTED
    assert target.measurement_monotonic_ns == stamp
    obj, = owner.tracker.object_snapshot(stamp+1_500_000_000)
    assert obj["range_status"] == "PREDICTED"
    assert obj["range_valid_until_ns"] < stamp+1_500_000_000
    assert owner.target_observation["estimate_status"] == "PREDICTED"
    # Starting another motion cannot acquire a target from prediction alone.
    owner.bind_motion()
    assert owner.poll(stamp+1_600_000_000) is None
    assert owner.bound_track_id is None
    assert owner.poll(original.valid_until_ns) is None
    assert owner.poll(original.valid_until_ns+1) is None
