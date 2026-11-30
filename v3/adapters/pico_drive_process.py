"""Single Pico USB process: paired cached input and bounded L12 final handoff.

No reconnect, automatic ARM or fault retry. Only a canonical final zero permit
can request the CLEAR/CONFIRM/ARM sequence; technical CONFIG never enables PWM.
"""
from __future__ import annotations

import multiprocessing as mp
import os
import stat
import termios
import time

from v3.contracts import FinalActuation
from v3.pico_config import PicoDriveConfig, encoder_identity
from .pico_drive import FdTransport, MappingUnavailable, ProtocolFault
from .pico_drive_config import DriveConfigBlob
from .pico_drive_control import PicoControlOwner, PicoControlSession
from .pico_encoder import PicoEncoderConfig, PicoEncoderSource
from .process_encoder_backend import _EncoderMailbox


class PicoMotorSession(PicoControlSession):
    """Exact motor image handshake, distinct from the motor-disabled model."""
    EXPECTED_CAPABILITIES = 7

    def _feedback(self, frame, receipt_ns):
        if len(frame.payload) != 156:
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

    def poll(self, now_ns):
        s=self.owner.session
        if self._stop_pending and s.hello is not None:
            self.owner.request_stop()
            self._stop_pending=False
        observation=self.owner.poll()
        now_ns=self.owner.clock()
        if not s.hello or s.pending or s.pending_sync or s.pending_hello:
            return observation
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
            self.owner.request_stop()
            return observation
        if observation is None:
            return observation
        if target.arm_zero:
            if s.state==3:
                if s.device_fault != 1:
                    raise ProtocolFault('latched MCU fault requires explicit recovery outside this session')
                s.clear_request(now_ns)
            elif s.state==0:
                if not s.config_confirmed:
                    s.confirm_request(self.config,now_ns)
                elif observation.post_commit_baseline:
                    s.arm_request(issued_ns=target.issued_monotonic_ns,
                        expires_ns=target.valid_until_ns,now_ns=now_ns)
                    self._command=None  # One ARM identity, never retried.
        elif s.state in (1,2):
            s.final_request(command,now_ns=now_ns)
            self._command=None
        return observation


def open_pico_transport(config: PicoDriveConfig):
    """Child-only explicit stable identity; no wildcard discovery."""
    fd=os.open(config.port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        if not stat.S_ISCHR(os.fstat(fd).st_mode):
            raise OSError('Pico endpoint is not a character device')
        attrs=termios.tcgetattr(fd)
        attrs[0]=attrs[1]=attrs[3]=0
        attrs[2]=termios.CLOCAL|termios.CREAD|termios.CS8
        attrs[4]=attrs[5]=termios.B115200  # USB CDC framing; not the servo clock.
        attrs[6][termios.VMIN]=attrs[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,attrs)
        return FdTransport(fd)
    except BaseException:
        os.close(fd)
        raise


def _pico_process_main(config,identity,blob,encoder_settings,results,commands,
                       stop_generation,close_flag,transport_factory):
    owner=None
    try:
        transport=transport_factory(config)
        session=PicoMotorSession(bytes.fromhex(config.board_id_hex),identity)
        owner=PicoControlOwner(transport,session)
        pump=PicoFinalPump(owner,blob)
        revision=0
        encoder_config=None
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
            if encoder_config is not None:
                results.publish(('feedback',encoder_config,observation))
            time.sleep(config.poll_interval_s)
        # Bounded shutdown STOP. Failure/death still leaves the original MCU
        # lease as the independent final bound; no physical ACK is invented.
        owner.request_stop()
        deadline=time.monotonic()+config.stop_timeout_s
        while time.monotonic()<deadline:
            owner.poll()
            if session.state==3 and session.pending is None:
                break
            time.sleep(config.poll_interval_s)
    except BaseException as error:
        results.publish(('error',f'{type(error).__name__}:{error}'))
    finally:
        if owner is not None:
            owner.close()


class PicoDriveProcess:
    """Sole process lifetime plus cached encoder source and MotorWriter port."""
    def __init__(self,config,inputs,blob,*,transport_factory=open_pico_transport):
        if not isinstance(config,PicoDriveConfig) or not isinstance(blob,DriveConfigBlob):
            raise TypeError('typed Pico provider and CONFIG required')
        context=mp.get_context('spawn')
        self._results,self._commands=_EncoderMailbox(context),_EncoderMailbox(context)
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
        if self.closed or self.failed:
            raise OSError('Pico output process unavailable')
        if not isinstance(command,FinalActuation):
            raise TypeError('Pico output requires FinalActuation')
        if self._last_context is not None and (command.context.tick_id <= self._last_context.tick_id
                or command.context.monotonic_ns <= self._last_context.monotonic_ns):
            raise ValueError('Pico final context must advance')
        self._last_context=command.context
        if not command.enabled:
            self._stop_generation.value+=1  # Independent restrictive channel.
            return
        if command.wheel_servo is None:
            raise ValueError('Pico output cannot accept normalized duty')
        if not self._commands.publish((self._stop_generation.value,command)):
            self._stop_generation.value+=1
            raise OSError('Pico final handoff busy')

    def close(self):
        if not self._closed:
            self._closed=True
            self._close_flag.value=1
            self._process.join(self._config.stop_timeout_s)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(self._config.stop_timeout_s)
            if self._process.is_alive():
                raise RuntimeError('Pico USB owner did not stop')
