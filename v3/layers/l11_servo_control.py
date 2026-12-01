"""L11 servo target validation. Encoder estimation, FF and PI belong to MCU."""
from dataclasses import dataclass

from v3.contracts import ActuatorRequest, AdmittedFrame, WheelServoTarget, WheelVelocitySetpoint
from v3.contracts.mcu import McuActuatorPermit
from v3.wheel_motion import WheelMotionLimits


@dataclass(frozen=True, slots=True)
class WheelServoConfig:
    wheel_limits: WheelMotionLimits
    maximum_lease_ns: int
    require_mcu_feedback: bool = False
    maximum_feedback_age_ns: int = 100_000_000
    minimum_lease_ns: int = 0

    def __post_init__(self):
        if not isinstance(self.wheel_limits, WheelMotionLimits):
            raise TypeError('servo wheel limits must be typed')
        if type(self.maximum_lease_ns) is not int or not 1_000_000 <= self.maximum_lease_ns <= 1_000_000_000:
            raise ValueError('servo lease must be explicit, bounded nanoseconds')
        if type(self.require_mcu_feedback) is not bool:
            raise TypeError('require_mcu_feedback must be bool')
        if type(self.maximum_feedback_age_ns) is not int or not 1_000_000 <= self.maximum_feedback_age_ns <= 250_000_000:
            raise ValueError('servo feedback age must be explicitly bounded')
        if type(self.minimum_lease_ns) is not int or not 0 <= self.minimum_lease_ns < self.maximum_lease_ns:
            raise ValueError('servo minimum lease must fit inside the maximum lease')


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
        # A known source expiry before the next host decision needs canonical
        # STOP now, rather than a predictable MCU lease fault between ticks.
        # This narrows the original authority; it never manufactures a lease.
        if expiry <= now+self._config.minimum_lease_ns:
            return ActuatorRequest(wheels.context, 0., 0., motion_revoked=True)
        arm_zero = False
        permit = None
        if self._config.require_mcu_feedback:
            measurements = [x.mcu_wheel for x in frame.accepted if x.mcu_wheel is not None]
            if len(measurements) != 1:
                return ActuatorRequest(wheels.context,0.,0.,motion_revoked=True)
            feedback = measurements[0]
            if not 0 <= now-feedback.earliest_capture_ns <= self._config.maximum_feedback_age_ns:
                return ActuatorRequest(wheels.context,0.,0.,motion_revoked=True)
            # Only an ordinary host-requested STOP is recoverable through a
            # fresh canonical zero permit. Device/timing/lease faults stay shut.
            arm_zero = feedback.state == 0 or (feedback.state == 3 and feedback.fault == 1)
            if not arm_zero and (feedback.state not in (1,2) or not feedback.config_confirmed):
                return ActuatorRequest(wheels.context,0.,0.,motion_revoked=True)
            permit=McuActuatorPermit(feedback.boot_id,feedback.session_id,feedback.arm_epoch,
                feedback.config_revision,feedback.config_crc32)
        target = WheelServoTarget(0. if arm_zero else wheels.left_mps,
            0. if arm_zero else wheels.right_mps,now,expiry,validity,transition,arm_zero,permit)
        return ActuatorRequest(wheels.context, None, None, wheel_servo=target)
