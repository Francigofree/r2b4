"""Closed MCU wheel evidence; host delivery never becomes measurement time."""
from dataclasses import dataclass

from .base import ContractValidationError, require_nonnegative


@dataclass(frozen=True, slots=True)
class McuActuatorPermit:
    """The closed measurement's exact actuator generation, never receipt-renewed."""
    boot_id: int
    session_id: int
    arm_epoch: int
    config_revision: int
    config_crc32: int

    def __post_init__(self):
        for name in ('boot_id','session_id','arm_epoch','config_revision','config_crc32'):
            value=getattr(self,name)
            require_nonnegative(value,name)
            maximum=(1<<32)-1 if name in ('config_revision','config_crc32') else (1<<64)-1
            if value > maximum or (name!='config_crc32' and not value):
                raise ContractValidationError('invalid MCU actuator generation')


@dataclass(frozen=True, slots=True)
class McuWheelMeasurement:
    board_id: str
    encoder_config_sha256: str
    boot_id: int
    session_id: int
    arm_epoch: int
    config_revision: int
    config_crc32: int
    acquisition_sequence: int
    capture_us: int
    receipt_ns: int
    earliest_capture_ns: int
    latest_capture_ns: int
    mapping_revision: int
    left_count: int
    right_count: int
    left_step_pm: int
    right_step_pm: int
    left_edge_us: int
    right_edge_us: int
    left_speed_um_s: int
    right_speed_um_s: int
    left_window_start_us: int
    left_window_end_us: int
    right_window_start_us: int
    right_window_end_us: int
    left_uncertainty_um_s: int
    right_uncertainty_um_s: int
    left_velocity_valid: bool
    right_velocity_valid: bool
    applied_sequence: int
    left_output_ppm: int
    right_output_ppm: int
    output_applied_us: int
    state: int
    fault: int
    config_confirmed: bool
    post_commit_baseline: bool
    # (earliest start, latest start, earliest end, latest end), in host ns.
    # None is explicit unqualified timing, including historical captures.
    left_window_host_ns: tuple[int, int, int, int] | None = None
    right_window_host_ns: tuple[int, int, int, int] | None = None

    def __post_init__(self):
        for value, size, name in ((self.board_id, 16, 'board_id'),
                                  (self.encoder_config_sha256, 64, 'encoder_config_sha256')):
            if (not isinstance(value, str) or len(value) != size
                    or any(c not in '0123456789abcdef' for c in value)):
                raise ContractValidationError(f'{name} must be canonical hexadecimal')
        signed = {'left_count', 'right_count', 'left_speed_um_s', 'right_speed_um_s',
                  'left_output_ppm', 'right_output_ppm'}
        boolean = {'left_velocity_valid', 'right_velocity_valid', 'config_confirmed',
                   'post_commit_baseline'}
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if name in {'board_id', 'encoder_config_sha256',
                        'left_window_host_ns', 'right_window_host_ns'}:
                continue
            if name in boolean:
                if type(value) is not bool:
                    raise ContractValidationError(f'{name} must be bool')
            elif name in signed:
                if type(value) is not int:
                    raise ContractValidationError(f'{name} must be integer')
            else:
                require_nonnegative(value, name)
                if value > (1 << 64)-1:
                    raise ContractValidationError(f'{name} exceeds uint64')
        for side in ('left', 'right'):
            if not -(1 << 63) <= getattr(self, f'{side}_count') < (1 << 63):
                raise ContractValidationError('MCU count exceeds int64')
            if not -(1 << 31) <= getattr(self, f'{side}_speed_um_s') < (1 << 31):
                raise ContractValidationError('MCU speed exceeds int32')
            if getattr(self, f'{side}_uncertainty_um_s') > (1 << 32)-1:
                raise ContractValidationError('MCU speed uncertainty exceeds uint32')
        if max(self.config_revision, self.config_crc32) > (1 << 32)-1:
            raise ContractValidationError('MCU CONFIG identity exceeds uint32')
        if not all((self.boot_id, self.session_id, self.arm_epoch, self.acquisition_sequence,
                    self.mapping_revision, self.left_step_pm, self.right_step_pm)):
            raise ContractValidationError('MCU source identity and geometry must be positive')
        if not self.earliest_capture_ns <= self.latest_capture_ns <= self.receipt_ns:
            raise ContractValidationError('MCU capture interval violates receive causality')
        if self.state not in (0, 1, 2, 3) or self.fault not in range(8):
            raise ContractValidationError('MCU control state/fault outside protocol')
        if (self.state == 3) != bool(self.fault):
            raise ContractValidationError('MCU state/fault mismatch')
        if self.post_commit_baseline and not self.config_confirmed:
            raise ContractValidationError('post-commit baseline requires confirmed CONFIG')
        if max(abs(self.left_output_ppm), abs(self.right_output_ppm)) > 1_000_000:
            raise ContractValidationError('MCU output outside normalized range')
        for side in ('left', 'right'):
            edge = getattr(self, f'{side}_edge_us')
            start, end = (getattr(self, f'{side}_window_{part}_us') for part in ('start', 'end'))
            if edge > self.capture_us or not 0 <= start <= end <= edge:
                raise ContractValidationError('MCU encoder measurement window outside capture')
            if getattr(self, f'{side}_velocity_valid') and not 0 < start < end:
                raise ContractValidationError('MCU qualified velocity requires a real measurement window')
            bounds = getattr(self, f'{side}_window_host_ns')
            if bounds is not None:
                if (type(bounds) is not tuple or len(bounds) != 4
                        or any(type(t) is not int for t in bounds)):
                    raise ContractValidationError('MCU host window requires four integer bounds')
                es, ls, ee, le = bounds
                if (not getattr(self, f'{side}_velocity_valid')
                        or not 0 <= es <= ls <= le <= self.latest_capture_ns
                        or not es <= ee <= le):
                    raise ContractValidationError('MCU host window violates measurement causality')
