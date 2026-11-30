"""L11 servo target validation. Encoder estimation, FF and PI belong to MCU."""
from dataclasses import dataclass

from v3.contracts import ActuatorRequest, AdmittedFrame, WheelServoTarget, WheelVelocitySetpoint
from v3.wheel_motion import WheelMotionLimits


@dataclass(frozen=True, slots=True)
class WheelServoConfig:
    wheel_limits: WheelMotionLimits
    maximum_lease_ns: int

    def __post_init__(self):
        if not isinstance(self.wheel_limits, WheelMotionLimits):
            raise TypeError('servo wheel limits must be typed')
        if type(self.maximum_lease_ns) is not int or not 1_000_000 <= self.maximum_lease_ns <= 1_000_000_000:
            raise ValueError('servo lease must be explicit, bounded nanoseconds')


@dataclass(frozen=True, slots=True)
class WheelServoStateCheckpoint:
    """No host integrator, estimator or independently renewable deadline."""


class WheelServoController:
    def __init__(self, config: WheelServoConfig):
        if not isinstance(config, WheelServoConfig):
            raise TypeError('config must be WheelServoConfig')
        self._config = config

    feedback_evidence = None

    def checkpoint(self) -> WheelServoStateCheckpoint:
        return WheelServoStateCheckpoint()

    def restore(self, checkpoint: WheelServoStateCheckpoint):
        if not isinstance(checkpoint, WheelServoStateCheckpoint):
            raise TypeError('servo checkpoint must be WheelServoStateCheckpoint')

    def __call__(self, wheels: WheelVelocitySetpoint, frame: AdmittedFrame) -> ActuatorRequest:
        if wheels.context != frame.context:
            raise ValueError('L11 inputs must use the same tick context')
        if wheels.motion_revoked:
            return ActuatorRequest(wheels.context, 0., 0., motion_revoked=True)
        validity = wheels.motion_validity
        if validity is None:
            raise ValueError('servo requires original motion validity')
        now = wheels.context.monotonic_ns
        if not validity.usable_at(wheels.context) or now >= validity.valid_until_ns:
            return ActuatorRequest(wheels.context, 0., 0., motion_revoked=True)
        limits = self._config.wheel_limits
        if max(abs(wheels.left_mps), abs(wheels.right_mps)) > limits.maximum_mps:
            raise ValueError('servo target exceeds physical wheel limit')
        expiry = min(validity.valid_until_ns, now+self._config.maximum_lease_ns)
        transition = wheels.velocity_transition_until_ns
        subfloor = any(0 < abs(speed) < limits.minimum_mps for speed in (wheels.left_mps, wheels.right_mps))
        if subfloor and transition is None:
            return ActuatorRequest(wheels.context, 0., 0., motion_revoked=True)
        if transition is not None:
            expiry = min(expiry, transition)
        if expiry <= now:
            return ActuatorRequest(wheels.context, 0., 0., motion_revoked=True)
        target = WheelServoTarget(wheels.left_mps, wheels.right_mps, now, expiry, validity, transition)
        return ActuatorRequest(wheels.context, None, None, wheel_servo=target)
