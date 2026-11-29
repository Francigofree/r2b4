import asyncio
from pathlib import Path
from robot_skills import terkepesz_r2b4 as m

class FakeRobot:
    root = Path('/not-real')
    def __init__(self, *, mode='full', hz=50):
        self.mode, self.hz = mode, hz
        self.active = False
        self.calls = []
        self.seq = 0
    async def read(self, name):
        if name == 'operator.status':
            return {'runtime_running': True, 'runtime_pid': 10,
                    'capture_mode': self.mode, 'capture_hz': self.hz}
        if name == 'capture.status':
            return {'path': '/tmp/sample.mcap'}
        if name == 'v3.status':
            self.seq += 1
            return {'state': 'RUNNING', 'enabled': self.active,
                    'safety_decision': 'ALLOW' if self.active else 'STOP',
                    'safety_reason': None if self.active else 'NOT_ACTIVE',
                    'fault_layer': None,
                    'source_health': [{'device_id': d, 'state': 'OK'} for d in
                                      ('WHEEL_ENCODERS', 'BNO055_IMU', 'RPLIDAR_C1')],
                    'estimate': {'v_mps': 0.0, 'omega_rad_s': 0.0,
                                 'localization_quality': {'heading': 'GOOD',
                                                          'local_translation': 'GOOD'}},
                    'world': {'local_costmap': {'source_sequence': self.seq}}}
        if name == 'behavior.state':
            return {'lifecycle': 'ACTIVE' if self.active else 'CANCELLED',
                    'behavior_id': 'behavior-1'}
        raise AssertionError(name)
    async def call(self, name, **parameters):
        self.calls.append((name, parameters))
        if name == 'behavior.room_cruise':
            self.active = True
            return {'lifecycle': 'STARTING', 'behavior_id': 'behavior-1'}
        if name == 'behavior.cancel':
            self.active = False
            return {'lifecycle': 'CANCELLED'}
        raise AssertionError(name)

def test_wrong_capture_mode_no_movement():
    robot = FakeRobot(mode='alap', hz=10)
    result = asyncio.run(m.run(robot, mode='survey'))
    assert result['status'] == 'FAILED'
    assert result['reason'] == 'REQUIRES_FULL_50_CAPTURE'
    assert not robot.calls

def test_canonical_behavior_cancel_preserves_invocation():
    robot = FakeRobot()
    result = asyncio.run(m._moving_window(robot, 10, 0.05,
                                         max_v_mps=0.18, max_omega_rad_s=0.5))
    assert result['behavior_id'] == 'behavior-1'
    assert [a for a, _ in robot.calls] == ['behavior.room_cruise', 'behavior.cancel']
    assert not robot.active

def test_stationary_evidence_is_not_automatic_keyframe():
    robot = FakeRobot()
    result = asyncio.run(m._stationary_window(robot, 10, 0.1, interval_s=0.02))
    assert result['scan_sequence_advanced']
    assert result['stationary_samples'] >= 2
    assert not result['keyframe_candidate']

def test_survey_numeric_bounds():
    robot = FakeRobot()
    try:
        asyncio.run(m.run(robot, mode='survey', duration_s=float('nan')))
    except ValueError as exc:
        assert 'duration_s' in str(exc)
    else:
        raise AssertionError('must reject nan')
