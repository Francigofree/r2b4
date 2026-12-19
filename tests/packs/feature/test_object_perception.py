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
