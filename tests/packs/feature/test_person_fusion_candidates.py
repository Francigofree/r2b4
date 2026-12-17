"""Range alternatives cannot counterfeit a fresh following identity."""
from dataclasses import replace
import math

import pytest
from rig import ROOT
from tools.nav2_planner import _person_config, _resolved_config
from r2b4_perception.person_fusion import (
    PersonFusionConfig, PersonImageDetection, localize_people, localize_person_candidates,
)
from r2b4_perception.person_tracker import (
    PersonImageObservation, PersonTracker, TrackingPose, TrackingScan,
)


@pytest.fixture
def config():
    return _person_config(_resolved_config(ROOT))


def detection(center=0., width=.2, confidence=.95):
    return PersonImageDetection(confidence, .3, .7, .1, .9,
        center+width/2, center-width/2)


def surface(x=2., y=0.):
    return ((x, y-.03), (x, y), (x, y+.03))


def integrate(tracker, stamp, sequence, points, detections=None, *, scan_stamp=None):
    pose = TrackingPose(stamp, 0., 0., 0., 2)
    tracker.add_scan(TrackingScan(replace(pose,
        monotonic_ns=stamp if scan_stamp is None else scan_stamp), points))
    image = PersonImageObservation("camera1", sequence, sequence, stamp, stamp,
        (detection(),) if detections is None else detections)
    assert tracker.process(image, pose, now_ns=stamp)
    return tracker.tracks(stamp)


def test_nearer_foreground_outlier_keeps_true_range_identity_and_original_expiry(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    original_expiry = first.prediction_valid_until_ns
    for sequence in range(2, 7):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        target, = integrate(tracker, stamp, sequence, surface()+((.9, .07),))
        assert target.track_id == first.track_id
        assert target.x_m == pytest.approx(2.) and target.y_m == pytest.approx(0.)
        assert target.measurement_monotonic_ns == stamp
        assert target.prediction_valid_until_ns == stamp+config["person_track_prediction_max_age_ns"]
        assert target.confidence == first.confidence
    assert tracker.stats["spatial_measurements"] == 6
    assert tracker.store.checkpoint().next_person_track_sequence == 2
    assert tracker.measurement_expiries[1_000_000_000] == original_expiry


def test_real_person_movement_remains_admitted_by_existing_spatial_speed_gates(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    for sequence in range(2, 9):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        x = 2.+.02*(sequence-1)
        target, = integrate(tracker, stamp, sequence, surface(x)+((.9, .07),))
        assert target.track_id == first.track_id
        assert target.measurement_monotonic_ns == stamp
        assert abs(target.x_m-x) < .04
        assert 0 < target.vx_mps <= config["person_track_max_speed_mps"]
    assert tracker.stats["spatial_measurements"] == 8


@pytest.mark.parametrize("speed_mps", [0., .2])
def test_stable_and_moving_person_in_front_of_nearby_backwall_keep_updating(config, speed_mps):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    for sequence in range(2, 7):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        x = 2.+speed_mps*(sequence-1)*.1
        target, = integrate(tracker, stamp, sequence, surface(x)+surface(2.5))
        assert target.track_id == first.track_id
        assert target.measurement_monotonic_ns == stamp
        assert abs(target.x_m-x) < .04


@pytest.mark.parametrize("points", [((.9, .07),), surface(1.5)+surface(2.5),
    ((1.6, -.05), (1.6, 0.), (1.6, .05), (2.5, -.2), (2.5, 0.), (2.5, .2))])
def test_missing_true_surface_or_ambiguous_ranges_do_not_renew_old_target(config, points):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    before = tracker.store.checkpoint()
    target, = integrate(tracker, 1_100_000_000, 2, points)
    assert target == first and tracker.store.checkpoint() == before
    assert tracker.stats["images"] == 2 and tracker.stats["spatial_measurements"] == 1
    assert tracker.stats["last_spatial_image_ns"] == first.measurement_monotonic_ns
    assert tracker.stats["last_fused_scan_ns"] == first.measurement_monotonic_ns
    assert set(tracker.measurement_expiries) == {first.measurement_monotonic_ns}
    assert not tracker.tracks(first.prediction_valid_until_ns)[0].usable_at(first.prediction_valid_until_ns)


def test_crossing_rois_with_two_priors_hold_both_without_renewing_identity(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    people = (detection(-.25, .1), detection(.25, .1, confidence=.8))
    points = tuple((2.*math.cos(a), 2.*math.sin(a))
        for a in (-.27, -.25, -.23, .23, .25, .27))
    first = integrate(tracker, 1_000_000_000, 1, points, people)
    assert len(first) == 2
    before = tracker.store.checkpoint()
    # One physical cluster is compatible with both previous image regions.
    # Reversed detector confidence/order must not choose a person's identity.
    for sequence in range(2, 6):
        stamp = 1_000_000_000+(sequence-1)*100_000_000
        targets = integrate(tracker, stamp, sequence, surface(),
            (detection(0., .7, confidence=.8), detection(0., .7)))
        assert tracker.store.checkpoint() == before
        assert {t.track_id for t in targets} == {t.track_id for t in first}
        assert {t.measurement_monotonic_ns for t in targets} == {1_000_000_000}
    assert tracker.stats["spatial_measurements"] == 2
    assert set(tracker.measurement_expiries) == {1_000_000_000}
    assert all(not target.usable_at(1_400_000_000) for target in targets)


def test_two_unique_visual_priors_cannot_both_claim_one_lidar_return(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    people = (detection(-.08, .04), detection(.08, .04))
    first = integrate(tracker, 1_000_000_000, 1, ((2., -.16), (2., .16)), people)
    assert len(first) == 2
    before = tracker.store.checkpoint()
    targets = integrate(tracker, 1_100_000_000, 2, ((2., 0.),), people)
    assert tracker.store.checkpoint() == before
    assert {t.measurement_monotonic_ns for t in targets} == {1_000_000_000}
    assert tracker.stats["spatial_measurements"] == 2


def test_cold_acquisition_uses_one_nearest_surface_and_never_allocates_alternatives(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface(1.5)+surface(2.)+surface(3.))
    assert first.x_m == pytest.approx(1.5)
    assert tracker.stats["spatial_measurements"] == 1
    assert tracker.store.checkpoint().next_person_track_sequence == 2


def test_dormant_prior_reacquires_only_fresh_original_image_and_used_scan_expiry(config):
    config = {**config, "maximum_scan_age_ns": 200_000_000}
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    first, = integrate(tracker, 1_000_000_000, 1, surface())
    assert not tracker.tracks(1_600_000_000)
    target, = integrate(tracker, 1_700_000_000, 2, surface(2.03)+((.9, .07),),
        scan_stamp=1_600_000_000)
    assert target.track_id == first.track_id and target.x_m == pytest.approx(2.03)
    assert target.measurement_monotonic_ns == 1_700_000_000
    assert target.prediction_valid_until_ns == 1_800_000_000
    assert tracker.measurement_expiries[1_000_000_000] == first.prediction_valid_until_ns
    assert tracker.stats["last_fused_scan_ns"] == 1_600_000_000
    assert tracker.stats["last_spatial_image_ns"] == 1_700_000_000


def test_legacy_wrapper_and_temporal_consumer_share_candidates_without_point_reuse(config):
    fusion = PersonFusionConfig(**{k: config[k] for k in (
        "person_lidar_angular_margin_rad", "person_lidar_cluster_depth_m", "person_lidar_min_points")})
    pose = TrackingPose(1_000_000_000, 0., 0., 0., 2)
    people = (detection(), detection())
    groups = localize_person_candidates(people, surface(), pose, pose, fusion)
    assert len(groups) == 2
    assert groups[0].candidates[0].point_indices == groups[1].candidates[0].point_indices
    assert len(localize_people(people, surface(), pose, pose, fusion)) == 1
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    assert not integrate(tracker, 1_000_000_000, 1, surface(), people)
    assert tracker.stats["spatial_measurements"] == 0
    assert not tracker.measurement_expiries


def test_radial_depth_bound_cannot_chain_adjacent_returns_into_background(config):
    fusion = PersonFusionConfig(**{k: config[k] for k in (
        "person_lidar_angular_margin_rad", "person_lidar_cluster_depth_m", "person_lidar_min_points")})
    pose = TrackingPose(1_000_000_000, 0., 0., 0., 2)
    groups = localize_person_candidates((detection(),), ((1., 0.), (1.2, 0.), (1.4, 0.), (1.6, 0.)),
        pose, pose, fusion)
    assert [candidate.point_indices for candidate in groups[0].candidates] == [(0, 1), (2, 3)]
