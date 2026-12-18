"""One explicit Pico encoder/motor provider; no discovery or device I/O."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import PurePosixPath

from r2b4_hardware.motor_pwm import MotorChannelPhysicalConfig
from r2b4_hardware.pico_drive_config import PicoTiming


@dataclass(frozen=True, slots=True)
class PicoDriveConfig:
    port: str
    board_id_hex: str
    encoder_pins: tuple[int, int, int, int]
    left: MotorChannelPhysicalConfig
    right: MotorChannelPhysicalConfig
    pwm_frequency_hz: int
    timing: PicoTiming
    config_revision: int
    maximum_feedback_age_ns: int
    ready_timeout_s: float
    stop_timeout_s: float
    poll_interval_s: float

    def __post_init__(self):
        path = PurePosixPath(self.port)
        if (path.parent != PurePosixPath('/dev/serial/by-id') or not path.name
                or any(c in self.port for c in ('*', '?', '['))):
            raise ValueError('Pico port requires one explicit stable /dev/serial/by-id identity')
        if (type(self.board_id_hex) is not str or len(self.board_id_hex) != 16
                or any(c not in '0123456789abcdef' for c in self.board_id_hex)):
            raise ValueError('Pico board identity must be 8 bytes of lowercase hex')
        if not isinstance(self.timing, PicoTiming):
            raise TypeError('Pico timing must be typed')
        if not all(isinstance(x, MotorChannelPhysicalConfig) for x in (self.left,self.right)):
            raise TypeError('Pico motor channels must be typed')
        # The firmware pinout is fixed and reviewed together with PIO/PWM slices.
        if self.encoder_pins != (0,1,2,3) or self.pins != (4,5,6,7):
            raise ValueError('Pico firmware requires encoders GP0–3 and motors GP4–7')
        if any(x.pwm_decay_mode.value != 'brake' for x in (self.left,self.right)):
            raise ValueError('Pico requires DRV8871 brake PWM decay')
        for name,lo,hi in (('pwm_frequency_hz',1000,50000),('config_revision',1,0xffffffff),
                           ('maximum_feedback_age_ns',1_000_000,250_000_000)):
            value=getattr(self,name)
            if type(value) is not int or not lo <= value <= hi:
                raise ValueError(f'invalid Pico {name}')
        for name in ('ready_timeout_s','stop_timeout_s','poll_interval_s'):
            value=getattr(self,name)
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError(f'invalid Pico {name}')
        if not self.poll_interval_s <= .005 or not self.stop_timeout_s <= 2 or not self.ready_timeout_s <= 10:
            raise ValueError('Pico owner time budgets must be bounded')
        if self.poll_interval_s*1e9 >= min(self.maximum_feedback_age_ns,self.timing.maximum_lease_us*1000):
            raise ValueError('Pico poll period exceeds freshness/lease')

    @property
    def pins(self):
        return (self.left.in1,self.left.in2,self.right.in1,self.right.in2)

    @property
    def pwm_backend(self):
        return 'pico2w'


def encoder_identity(inputs) -> bytes:
    """Same acquisition identity as the generated firmware header."""
    channels=(inputs.encoder_counter.left,inputs.encoder_counter.right)
    settings={
        'count_mode':'X4_BOTH_EDGES',
        'metres_per_count':[inputs.encoder_backend.left_step_distance_m,inputs.encoder_backend.right_step_distance_m],
        'polarity':[(1 if ch.forward_b_level else -1)*(-1 if ch.invert else 1) for ch in channels],
        'pull_up':[ch.pull_up for ch in channels],
        'motor_output_authority':False,
    }
    return hashlib.sha256(json.dumps(settings,sort_keys=True,separators=(',',':')).encode()).digest()
