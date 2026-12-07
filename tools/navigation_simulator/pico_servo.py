"""Optional native firmware sink for the existing independent virtual plant."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import shutil
import struct
import subprocess

from v3.adapters.pico_drive_config import PicoTiming, drive_config
from v3.adapters.pico_drive_control import PicoControlOwner
from v3.adapters.pico_drive_process import PicoFinalPump, PicoMotorSession
from v3.adapters.pico_encoder import PicoEncoderConfig, PicoEncoderSource
from v3.pico_config import encoder_identity


class PicoServoSink:
    """The real C core and host protocol, with a memory-only bounded link.

    Construct/compile before control/ROS startup. Only L12.write submits goals;
    the virtual device edge advances firmware acquisition/servo at 1 kHz.
    """
    def __init__(self, root, directory, resolved):
        root, directory = Path(root), Path(directory)
        compiler = shutil.which('cc')
        if compiler is None:
            raise RuntimeError('Pico simulation requires a native C compiler')
        firmware = root/'firmware/pico_drive'
        library = directory/'pico_model.so'
        subprocess.run([compiler,'-std=c11','-O2','-Wall','-Wextra','-Werror',
            '-Wconversion','-Wshadow','-shared','-fPIC','-I',str(firmware/'include'),
            '-I',str(firmware/'vendor/cobs'),
            *(str(firmware/name) for name in ('src/drive_core.c','src/drive_protocol.c',
                'src/drive_control_protocol.c','src/drive_control_link.c','src/drive_motor.c','vendor/cobs/cobs.c')),
            str(root/'tools/navigation_simulator/pico_model.c'),'-lm','-o',str(library)],
            check=True,capture_output=True,text=True,timeout=30)
        self.lib = ctypes.CDLL(str(library))
        ptr, size, u64, u32 = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64, ctypes.c_uint32
        signatures = {
            'create': ([ptr,size,ptr,ptr],ptr), 'destroy': ([ptr],None),
            'step': ([ptr,u32,u32,u64,u64,u64,ctypes.c_bool],None),
            'write': ([ptr,ptr,size,u64],ctypes.c_bool), 'read': ([ptr,ptr,size],size),
            'publish': ([ptr,u64,u64],None), 'applied': ([ptr,ctypes.c_uint],ctypes.c_double),
        }
        for name,(args,result) in signatures.items():
            function=getattr(self.lib,'r2_sim_'+name)
            function.argtypes,function.restype=args,result
        self.timing=PicoTiming()
        self.config=drive_config(resolved,revision=1,timing=self.timing)
        self.board,self.identity=b'R2B4SIM1',encoder_identity(resolved.runtime.sensor_inputs.inputs)
        self.handle=self.lib.r2_sim_create(self.config.data,len(self.config.data),self.board,self.identity)
        if not self.handle:
            raise RuntimeError('native Pico model rejected resolved configuration')
        self.now_ns=0
        self.last=None
        self.write_count=0
        self._stop_generation=0
        self._sequence=0
        self._raw=[0,0]
        self._edges=[0,0]
        self._source=None
        self._closed=False
        self._last_output=(0.,0.)
        self._step=struct.unpack_from('<dd',self.config.data,24)
        self._polarity=struct.unpack_from('<ii',self.config.data,96)
        session=PicoMotorSession(self.board,self.identity,session_id=456)
        self.owner=PicoControlOwner(self,session,monotonic_ns=lambda:self.now_ns)
        self.pump=PicoFinalPump(self.owner,self.config)

    @property
    def applied_output(self):
        if self._closed:
            return self._last_output
        return tuple(self.lib.r2_sim_applied(self.handle,i) for i in range(2))

    def prime(self, now_ns):
        """Disarmed virtual acquisition/config only, before the first V3 tick."""
        try:
            for ns in range(now_ns-60_000_000,now_ns+1,1_000_000):
                self.advance(ns,(0.,0.))
            cfg=PicoEncoderConfig.from_session('ENCODER',self.owner.session)
            self._source=PicoEncoderSource(cfg,self.owner.session.latest_measurement)
            if self.owner.session.latest(now_ns) is None:
                raise RuntimeError('native Pico model did not establish disarmed feedback')
        except BaseException:
            self.close()
            raise

    def advance(self, now_ns, distances):
        if self._closed:
            raise RuntimeError('Pico model is closed')
        self.now_ns=now_ns
        for i,distance in enumerate(distances):
            raw=(math.trunc(distance/self._step[i])*self._polarity[i]) & 0xffffffff
            if raw!=self._raw[i]:
                self._edges[i]=now_ns//1000
                self._raw[i]=raw
        self.lib.r2_sim_step(self.handle,*self._raw,*self._edges,now_ns//1000,True)
        self._sequence+=1
        self.lib.r2_sim_publish(self.handle,self._sequence,now_ns//1000)
        self._poll()

    def _poll(self):
        # Same bounded 64-byte pump as production, enough virtual service slots
        # to complete a feedback/ACK without creating a Python transport queue.
        for _ in range(8):
            self.pump.poll(self.now_ns)

    def sample(self, context):
        if self._source is None:
            raise RuntimeError('Pico model has not been primed')
        return self._source.read(context)

    def write(self, command):
        # NonblockingTransport.write receives bytes; canonical MotorWriter.write
        # receives FinalActuation. Both terminate in this memory-only endpoint.
        if self._closed:
            raise RuntimeError('Pico model is closed')
        if type(command) is bytes:
            if len(command)>64:
                raise RuntimeError('invalid native Pico link write')
            if not self.lib.r2_sim_write(self.handle,command,len(command),self.now_ns//1000):
                raise RuntimeError('native Pico link rejected write')
            return len(command)
        from v3.contracts import FinalActuation
        if not isinstance(command,FinalActuation):
            raise TypeError('Pico simulator requires canonical FinalActuation')
        self.last=command
        self.write_count+=1
        if not command.enabled:
            self._stop_generation+=1
        self.pump.submit(command,self._stop_generation)
        self._poll()

    def read(self, size):
        if self._closed:
            raise RuntimeError('Pico model is closed')
        buffer=ctypes.create_string_buffer(min(size,64))
        count=self.lib.r2_sim_read(self.handle,buffer,len(buffer))
        return buffer.raw[:count]

    def close(self):
        if not self._closed:
            self._closed=True
            if self._source is not None:
                self._source.close()
            self.owner.close()
            self.lib.r2_sim_destroy(self.handle)
            self.handle=None
            self._last_output=(0.,0.)
