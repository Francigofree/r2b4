"""Held-out moving-wall truth, independent of production pose interpolation."""
from dataclasses import replace
import json
import math
import random
from types import SimpleNamespace

import pytest

from rig import resolved_config
from tools.navigation_simulator.rolling_lidar import RollingLidar
from tools.navigation_simulator.scenario import World, builtin, validate
from v3.adapters.native_lidar_port import TimedPoseReference
from v3.lidar_geometry import lidar_point_xy


@pytest.mark.parametrize('seed', (19, 43, 97))
@pytest.mark.parametrize('motion', ('straight', 'arc', 'rotation', 'stationary'))
def test_heldout_slanted_wall_rolling_acquisition_and_production_deskew(tmp_path, seed, motion):
    rng = random.Random(seed)
    v, w, base_yaw = rng.uniform(.25, .45), rng.uniform(.8, 1.4), rng.uniform(.3, .7)
    if motion in ('rotation', 'stationary'):
        v = 0.
    if motion in ('straight', 'stationary'):
        w = 0.
    start, mid, end = 2_000_000_000, 2_050_000_000, 2_100_000_000
    def pose(ns):
        t = (ns-mid)/1e9
        # Analytic differential-drive truth; the model interpolates only samples.
        dx = v*t if not w else v/w*math.sin(w*t)
        dy = 0. if not w else v/w*(1-math.cos(w*t))
        c, s = math.cos(base_yaw), math.sin(base_yaw)
        return c*dx-s*dy, s*dx+c*dy, base_yaw+w*t
    model = RollingLidar(end-start, start)
    model.truth.clear()
    for ns in range(start-20_000_000, end+20_000_001, 1_000_000):
        model.remember_truth(ns, *pose(ns))
    model.odometry.extend(TimedPoseReference(ns, *pose(ns), 5, True, True)
        for ns in range(start-20_000_000, end+20_000_001, 20_000_000))
    cfg = resolved_config().lidar
    scene = builtin('room')
    scene['room'] = dict(x_min_m=-20., y_min_m=-20., x_max_m=2., y_max_m=20.)
    scan = model.acquire(World(scene, cfg.safety_body_bounds_m), cfg,
        revision=1, end_ns=end, start_ns=start, ray_count=360)
    raw = SimpleNamespace(raw_scan=scan.points, scan_start_monotonic_ns=start,
        scan_end_monotonic_ns=end, measurement_monotonic_ns=mid, summary={'timestamp_uncertainty_ns': 0})
    corrected = model.correct(raw, cfg)
    assert corrected is not None and model.reason == 'APPLIED'
    # Freeze the physical-return mask before correction. All selected rays hit
    # the same x=2 wall away from the rectangle corners in both representations.
    mask = tuple(i for i, point in enumerate(scan.points)
        if math.cos(base_yaw-math.radians(point.angle_deg)) >= .7 and point.quality)
    def errors(points):
        values = []
        for i in mask:
            point = points[i]
            x, y = lidar_point_xy(math.radians(point.angle_deg), point.distance_m,
                cfg.matcher.lidar_x_offset_m, cfg.matcher.lidar_y_offset_m)
            values.append(abs(math.cos(base_yaw)*x-math.sin(base_yaw)*y-2.))
        values.sort()
        return dict(median_m=values[len(values)//2], p95_m=values[math.ceil(.95*len(values))-1], maximum_m=values[-1])
    before, after = errors(scan.points), errors(corrected)
    if motion == 'stationary':
        assert after['maximum_m'] < 1e-12
        assert after['p95_m'] <= before['p95_m']*1.1+1e-12
    else:
        assert before['median_m'] > .001
        assert after['median_m'] <= .8*before['median_m']
        assert after['p95_m'] <= 1.1*before['p95_m']
    assert after['maximum_m'] < .00004
    (tmp_path/'wall_metrics.json').write_text(json.dumps(dict(seed=seed, motion=motion, before=before, after=after)))
    # Neither a receipt stamp nor unqualified/reset odometry can substitute for
    # the complete original scan's qualified physical interval.
    raw.summary['timestamp_uncertainty_ns'] = None
    assert model.correct(raw, cfg) is None and model.reason == 'SCAN_TIME_UNBOUNDED'
    raw.summary['timestamp_uncertainty_ns'] = 0
    model.odometry[3] = replace(model.odometry[3], generation=6)
    assert model.correct(raw, cfg) is None and model.reason == 'ODOMETRY_GENERATION_MISMATCH'


def test_rolling_scan_duration_is_explicit_bounded_and_does_not_change_default():
    assert builtin('room')['lidar_scan_duration_s'] == 0.
    assert validate({**builtin('room'), 'lidar_scan_duration_s': .1})['lidar_scan_duration_s'] == .1
    with pytest.raises(ValueError):
        validate({**builtin('room'), 'lidar_scan_duration_s': .1001})
