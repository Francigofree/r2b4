"""Single Pico USB process: paired cached input and bounded L12 final handoff.

A fresh canonical final motion permit
can progress the owner's zero-only CLEAR/CONFIRM/ARM sequence; CONFIG never
enables PWM. A retired or expired permit cannot resume motion.
"""
from __future__ import annotations

import multiprocessing as mp
import fcntl
import os
import stat
import struct
import termios
import time

from r2b4_motion.contracts import FinalActuation
from r2b4_hardware.pico_config import PicoDriveConfig, encoder_identity
from .pico_drive import FdTransport, Kind, MappingUnavailable, ProtocolFault
from .pico_drive_config import DriveConfigBlob
from .pico_drive_control import PicoControlOwner, PicoControlSession, acquisition_fault_description
from .pico_encoder import PicoEncoderConfig, PicoEncoderSource
from .process_encoder_backend import _EncoderMailbox


class _PicoFinalMailbox:
    """Single-producer final handoff; a paused reader cannot block publishing.

    The reader locks at most one scalar slot, so the sole writer always has
    another. Publication token and embedded revision must agree before a
    complete value is returned. STOP generation and original permits remain
    outside/inside this transport exactly as before; no retry extends a lease.
    """
    def __init__(self, context):
        self._slots = (_EncoderMailbox(context), _EncoderMailbox(context))
        self._published = context.RawValue("Q", 0)
        self._write_revision = 0

    def publish(self, payload):
        revision = self._write_revision+1
        preferred = revision % 2
        for index in (preferred, 1-preferred):
            if self._slots[index].publish((revision, payload)):
                self._write_revision = revision
                self._published.value = revision*2+index
                return True
        return False

    def latest(self, after_revision):
        token = self._published.value
        revision, index = divmod(token, 2)
        if revision <= after_revision:
            return after_revision, None
        _, message = self._slots[index].latest(0)
        if message is None or self._published.value != token or message[0] != revision:
            return after_revision, None
        return revision, message[1]


class PicoMotorSession(PicoControlSession):
    """Exact motor image handshake, distinct from the motor-disabled model."""
    EXPECTED_CAPABILITIES = 7

    def _feedback(self, frame, receipt_ns):
        if len(frame.payload) not in (156, 160):
            self._fail('motor firmware requires complete measurement/output evidence')
        super()._feedback(frame,receipt_ns)
        f=self.feedback
        if f is not None and (f.left_output_ppm or f.right_output_ppm) and not f.flags & 16:
            self._fail('physical output without motor-enabled feedback')
        if f is not None and f.state != 2 and (f.left_output_ppm or f.right_output_ppm):
            self._fail('physical output outside ACTIVE state')


class PicoFinalPump:
    """Owner-side progression from already approved final decisions only."""
    def __init__(self, owner: PicoControlOwner, config: DriveConfigBlob):
        self.owner,self.config=owner,config
        self._command=None
        self._stop_generation=0
        self._stop_pending=False
        self._configured_once=False
        self._last_issue=-1
        self._clear_from=None
        self._recovery_epoch=0
        self._recover_after_ns=0

    def _request_stop(self):
        session=self.owner.session
        if session.state==3 and session.pending is None:
            # Already restrictive, with no pending CLEAR/ARM/GOAL to cancel.
            # Repeated host STOP ticks must not supersede TIME_SYNC forever
            # and consequently starve the independent measurement clock.
            return
        self.owner.request_stop()

    def submit(self, command: FinalActuation, stop_generation: int):
        if not isinstance(command,FinalActuation):
            raise TypeError('Pico handoff requires FinalActuation')
        if stop_generation != self._stop_generation:
            self.restrict(stop_generation)
        if not command.enabled:
            self._command=None
            self._stop_pending=True
        elif command.wheel_servo is None:
            raise ProtocolFault('Pico final handoff excludes normalized duty')
        elif command.context.monotonic_ns > self._last_issue:
            self._command=command
            self._last_issue=command.context.monotonic_ns

    def restrict(self, generation):
        if generation < self._stop_generation:
            raise ProtocolFault('STOP generation regression')
        if generation != self._stop_generation:
            self._stop_generation=generation
            self._command=None
            self._stop_pending=True
            self._clear_from=None

    def poll(self, now_ns):
        s=self.owner.session
        if self._stop_pending and s.hello is not None:
            self._request_stop()
            self._stop_pending=False
        observation=self.owner.poll()
        now_ns=self.owner.clock()
        if s.state == 3 and s.device_fault in (3,4,5) and s.epoch != self._recovery_epoch:
            self._recovery_epoch = s.epoch
            self._recover_after_ns = now_ns + 500_000_000
            self._command = None
        if (s.state in (1,2) and now_ns >= s._lease_expires_ns
                and not (s.pending and s.pending.frame.kind==Kind.STOP)):
            self._command=None
            self._request_stop()
            return observation
        if not s.hello or s.pending or s.pending_sync or s.pending_hello:
            return observation
        if (not self._configured_once and observation is not None and s.state==3
                and s.device_fault in (1,2,3,4,5) and (observation.feedback.config_revision,
                observation.feedback.config_crc32,observation.feedback.config_length)
                == (self.config.revision,self.config.crc32,len(self.config.data))):
            # A cleanly stopped MCU retains its applied configuration. This
            # permits read-only startup, never an implicit CLEAR or ARM.
            self._configured_once=True
        # CONFIG is initialization in DISARMED, never a motion permission.
        if not self._configured_once and s.state==0:
            if not s.config_confirmed:
                s.config_request(self.config,now_ns)
                return observation
            self._configured_once=True
        command=self._command
        if command is None:
            return observation
        target=command.wheel_servo
        if now_ns >= target.valid_until_ns:
            self._command=None
            self._request_stop()
            return observation
        # The returned sensor stream survives STOP/CLEAR ACK gaps. Only the
        # separate permission-qualified view may progress a motor transaction.
        control_observation=s.latest(now_ns)
        if control_observation is None:
            return observation
        permit=target.mcu_permit
        if self.owner.session.EXPECTED_CAPABILITIES & 1:
            if permit is None:
                raise ProtocolFault('motor final requires the closed MCU generation')
            if ((permit.boot_id,permit.session_id,permit.config_revision,permit.config_crc32)
                    != (s.hello.boot_id,s.session_id,self.config.revision,self.config.crc32)):
                raise ProtocolFault('final MCU identity/configuration changed')
            expected_epoch=permit.arm_epoch
            if s.state==0 and self._clear_from==permit.arm_epoch:
                expected_epoch+=1
            if expected_epoch < s.epoch:
                # The MCU epoch never wraps. Older same-identity work is a
                # revoked goal, not a sensor/session failure, at any drive
                # state. Only our correlated CLEAR can progress a zero stage.
                self._command=None
                return observation
            if expected_epoch > s.epoch:
                raise ProtocolFault('final MCU permission generation changed')
        if s.state in (0,3):
            if s.state==3:
                if s.device_fault not in (1,2,3,4,5):
                    self._command = None
                    return observation
                if now_ns < self._recover_after_ns:
                    return observation
                if (control_observation.feedback.left_output_ppm
                        or control_observation.feedback.right_output_ppm):
                    raise ProtocolFault('MCU recovery requires paired zero output')
                s.clear_request(now_ns)
                self._clear_from=s.epoch
            elif s.state==0:
                if not s.config_confirmed:
                    s.confirm_request(self.config,now_ns)
                elif control_observation.post_commit_baseline:
                    try:
                        s.arm_request(issued_ns=target.issued_monotonic_ns,
                            expires_ns=target.valid_until_ns,now_ns=now_ns)
                    except MappingUnavailable:
                        self._request_stop()
                    self._command=None  # One ARM identity, never retried.
        elif s.state in (1,2) and not target.arm_zero:
            try:
                s.final_request(command,now_ns=now_ns)
            except MappingUnavailable:
                self._request_stop()
            self._command=None
        return observation


def open_pico_transport(config: PicoDriveConfig):
    """Child-only explicit stable identity; no wildcard discovery."""
    fd=os.open(config.port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        if not stat.S_ISCHR(os.fstat(fd).st_mode):
            raise OSError('Pico endpoint is not a character device')
        fcntl.ioctl(fd,termios.TIOCEXCL)
        attrs=termios.tcgetattr(fd)
        attrs[0]=attrs[1]=attrs[3]=0
        attrs[2]=termios.CLOCAL|termios.CREAD|termios.CS8|termios.HUPCL
        attrs[4]=attrs[5]=termios.B115200  # USB CDC framing; not the servo clock.
        # With VMIN=0 Linux may return b'' for an idle connected TTY, which
        # FdTransport correctly reserves for EOF. O_NONBLOCK + VMIN=1 yields
        # EAGAIN for idle without waiting for a byte; real hangup stays fatal.
        attrs[6][termios.VMIN]=1
        attrs[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,attrs)
        return FdTransport(fd)
    except BaseException:
        os.close(fd)
        raise


def _pico_process_main(config,identity,blob,encoder_settings,results,commands,
                       stop_generation,close_flag,transport_factory):
    from r2b4_orchestration.process_affinity import set_current_task_role
    set_current_task_role("pico-drive")
    owner=None
    error_message=None
    try:
        transport=transport_factory(config)
        session=PicoMotorSession(bytes.fromhex(config.board_id_hex),identity)
        owner=PicoControlOwner(transport,session)
        pump=PicoFinalPump(owner,blob)
        revision=0
        encoder_config=None
        published_observation=object()
        while not close_flag.value:
            now=time.monotonic_ns()
            pump.restrict(stop_generation.value)
            revision,message=commands.latest(revision)
            if message is not None:
                generation,command=message
                if generation==stop_generation.value:
                    pump.submit(command,generation)
            observation=pump.poll(now)
            if encoder_config is None and session.config_confirmed and observation is not None and observation.post_commit_baseline:
                encoder_config=PicoEncoderConfig.from_session('WHEEL_ENCODERS',session,
                    maximum_age_ns=config.maximum_feedback_age_ns,**encoder_settings)
            elif (encoder_config is None and observation is not None and session.state==3
                    and session.device_fault in (1,2,3,4,5) and observation.feedback.measurement_metadata):
                f,h=observation.feedback,session.hello
                if (f.config_revision,f.config_crc32,f.config_length)!=(blob.revision,blob.crc32,len(blob.data)):
                    raise ProtocolFault('stopped MCU CONFIG differs; explicit disarmed CONFIG required')
                encoder_config=PicoEncoderConfig('WHEEL_ENCODERS',h.board_id,h.config_sha256,
                    h.boot_id,h.session_id,blob.revision,blob.crc32,len(blob.data),
                    h.left_step_pm,h.right_step_pm,struct.unpack_from('<d',blob.data,88)[0],
                    maximum_age_ns=config.maximum_feedback_age_ns,**encoder_settings)
            if encoder_config is not None and observation is not published_observation:
                # Poll USB promptly, but publish each immutable measurement or
                # loss only once. A busy nonblocking mailbox is retried.
                if results.publish(('feedback',encoder_config,observation)):
                    published_observation=observation
            time.sleep(config.poll_interval_s)
    except BaseException as error:
        error_message=f'{type(error).__name__}:{error}'
        try:
            results.publish(('error',error_message))
        except BaseException:
            raise error  # Preserve the primary failure if the error channel fails.
    finally:
        if owner is not None:
            acknowledged=owner.stop_and_close(timeout_s=config.stop_timeout_s,
                poll_interval_s=config.poll_interval_s)
            if error_message is not None:
                try:
                    results.publish(('error',f'{error_message}; shutdown STOP acknowledged={acknowledged}'))
                except BaseException:
                    pass  # The first publication already carried the original cause.


class PicoDriveProcess:
    """Sole process lifetime plus cached encoder source and MotorWriter port."""
    def __init__(self,config,inputs,blob,*,transport_factory=open_pico_transport):
        if not isinstance(config,PicoDriveConfig) or not isinstance(blob,DriveConfigBlob):
            raise TypeError('typed Pico provider and CONFIG required')
        context=mp.get_context('spawn')
        self._results,self._commands=_EncoderMailbox(context),_PicoFinalMailbox(context)
        self._stop_generation=context.RawValue('Q',0)
        self._close_flag=context.RawValue('B',0)
        self._revision=0
        self._latest=None
        self._error=None
        self._closed=False
        self._last_context=None
        self._config=config
        self._source=None
        settings={'minimum_reliable_speed_mps':inputs.encoder_source.minimum_reliable_speed_mps,
                  'velocity_unreliable_below_mps':inputs.encoder_source.velocity_unreliable_below_mps}
        self._process=context.Process(target=_pico_process_main,
            args=(config,encoder_identity(inputs),blob,settings,self._results,self._commands,
                  self._stop_generation,self._close_flag,transport_factory),name='pico-drive-owner',daemon=True)
        self._process.start()
        deadline=time.monotonic()+config.ready_timeout_s
        try:
            while time.monotonic()<deadline:
                self.latest_observation(time.monotonic_ns())
                if self._error:
                    raise ProtocolFault(self._error)
                if self._latest is not None:
                    self._source=PicoEncoderSource(self._encoder_config,self.latest_observation)
                    return
                if not self._process.is_alive():
                    raise ProtocolFault('Pico owner died during startup')
                time.sleep(config.poll_interval_s)
            raise TimeoutError('Pico owner initialization timed out')
        except BaseException:
            self.close()
            raise

    @property
    def encoder_source(self): return self._source
    @property
    def closed(self): return self._closed
    @property
    def failed(self): return self._error is not None or (not self._closed and not self._process.is_alive())
    @property
    def failure_reason(self): return self._error
    def owns_source(self,source): return source is self._source
    def set_timing_observer(self,observer): pass

    def latest_observation(self,now_ns):
        revision,message=self._results.latest(self._revision)
        if message is not None:
            self._revision=revision
            if message[0]=='error':
                self._error=message[1]
                self._latest=None
            elif message[0]=='feedback':
                _,self._encoder_config,self._latest=message
            else:
                self._error='invalid Pico process result'
                self._latest=None
        if self.closed or self.failed:
            return None
        result=self._latest
        if result is None or not 0 <= now_ns-result.earliest_capture_ns <= self._config.maximum_feedback_age_ns:
            return None
        return result

    def write(self,command: FinalActuation):
        if not isinstance(command,FinalActuation):
            raise TypeError('Pico output requires FinalActuation')
        if not command.enabled:
            # Restriction is independent of liveness and final-context errors.
            self._stop_generation.value+=1
        if self.closed or self.failed:
            detail=f': {self._error}' if self._error else ''
            raise OSError(f'Pico output process unavailable{detail}')
        if self._last_context is not None and (command.context.tick_id <= self._last_context.tick_id
                or command.context.monotonic_ns <= self._last_context.monotonic_ns):
            raise ValueError('Pico final context must advance')
        self._last_context=command.context
        if not command.enabled:
            return
        if command.wheel_servo is None:
            raise ValueError('Pico output cannot accept normalized duty')
        if command.wheel_servo.mcu_permit is None:
            raise ValueError('Pico output requires the original MCU permission generation')
        if not self._commands.publish((self._stop_generation.value,command)):
            self._stop_generation.value+=1
            raise OSError('Pico final handoff busy')

    def revoke_motion(self):
        """Retire a detached consumer's permits while continuing acquisition.

        The independent measurement owner calls this on motion-consumer loss.
        A new consumer starts a fresh context sequence, but no old mailbox
        entry can cross the incremented STOP generation. MCU count identity,
        measurement history and the absolute final lease are untouched.
        """
        self._stop_generation.value += 1
        self._last_context = None

    def close(self):
        if not self._closed:
            self._closed=True
            self.revoke_motion()
            self._close_flag.value=1
            # The child's bounded STOP cleanup needs its full deadline before
            # the parent's termination fallback, including process scheduling.
            self._process.join(self._config.stop_timeout_s+.1)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(self._config.stop_timeout_s)
            if self._process.is_alive():
                raise RuntimeError('Pico USB owner did not stop')
