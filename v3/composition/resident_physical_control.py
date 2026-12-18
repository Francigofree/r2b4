"""Resident V3 control ownership over the sole physical motor capability."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from v3.adapters.gpio_motor import GpioMotorFrameSinkConfig, PwmGpioBackend
from v3.adapters.live_encoder import NativeEncoderSource
from v3.adapters.live_imu import NativeImuSource
from v3.adapters.live_lidar import NativeLidarSource
from v3.adapters.live_inputs import LiveDeviceSource
from v3.contracts import LifecycleState, TickContext
from v3.engine import TickResult
from v3.execution import CaptureRecord
from v3.ports import CommandGateway, DeviceReader
from v3.pico_config import PicoDriveConfig

from .motor_output import NativeMotorOutputComposition
from .resident_live_control import (
    ResidentLiveControlComposition,
    ResidentLiveControlConfig,
)
from .native_control import NativeControlStateCheckpoint


@dataclass(frozen=True, slots=True)
class ResidentPhysicalControlConfig:
    """Immutable resident live-control and physical-output pair."""

    live_control: ResidentLiveControlConfig
    motor_output: GpioMotorFrameSinkConfig | PicoDriveConfig

    def __post_init__(self) -> None:
        if not isinstance(self.live_control, ResidentLiveControlConfig):
            raise TypeError("live_control must be ResidentLiveControlConfig")
        if not isinstance(self.motor_output, (GpioMotorFrameSinkConfig, PicoDriveConfig)):
            raise TypeError("motor_output must be GPIO or paired Pico configuration")
        if isinstance(self.motor_output,GpioMotorFrameSinkConfig) and self.live_control.control.servo_control is not None:
            raise ValueError("GPIO physical composition cannot use Pico servo control")
        if isinstance(self.motor_output,PicoDriveConfig) and (
                self.live_control.control.servo_control is None
                or not self.live_control.control.servo_control.require_mcu_feedback):
            raise ValueError('Pico physical composition requires MCU feedback and servo control')


class ResidentPhysicalControlComposition:
    """Own one resident L0-L12 composition and exactly one GPIO handle."""

    __slots__ = ("_live_control", "_motor_output", "_shutdown")

    def __init__(
        self,
        encoder_source: NativeEncoderSource,
        imu_source: NativeImuSource,
        lidar_source: NativeLidarSource,
        command_gateway: CommandGateway,
        gpio_backend: PwmGpioBackend,
        config: ResidentPhysicalControlConfig,
        *,
        auxiliary_sources: tuple[LiveDeviceSource, ...] = (),
        device_reader: DeviceReader | None = None,
        trajectory_rollout_backend: object | None = None,
        navigation_backend: object | None = None,
    ) -> None:
        if not isinstance(config, ResidentPhysicalControlConfig):
            raise TypeError("config must be ResidentPhysicalControlConfig")
        if isinstance(config.motor_output,PicoDriveConfig):
            from v3.adapters.pico_drive_process import PicoDriveProcess
            from r2b4_hardware.peripheral_client import NativePeripheralClient
            if (not isinstance(gpio_backend, (PicoDriveProcess, NativePeripheralClient))
                    or not gpio_backend.owns_source(encoder_source)):
                raise ValueError('Pico input and output must share one process owner')
            motor_output = gpio_backend
        else:
            motor_output = NativeMotorOutputComposition(gpio_backend,config.motor_output)
        try:
            live_control = ResidentLiveControlComposition(
                encoder_source,
                imu_source,
                lidar_source,
                command_gateway,
                motor_output,
                config.live_control,
                auxiliary_sources=auxiliary_sources,
                device_reader=device_reader,
                trajectory_rollout_backend=trajectory_rollout_backend,
                navigation_backend=navigation_backend,
            )
        except Exception:
            motor_output.close()
            raise
        self._motor_output = motor_output
        self._live_control = live_control
        self._shutdown = False

    @property
    def lifecycle(self) -> LifecycleState:
        if self._shutdown and self._live_control.lifecycle is not LifecycleState.FAULT:
            return LifecycleState.SHUTDOWN
        return self._live_control.lifecycle

    @property
    def closed(self) -> bool:
        return self._motor_output.closed

    @property
    def ready_for_active(self) -> bool:
        return self._live_control.ready_for_active

    def checkpoint(self) -> NativeControlStateCheckpoint:
        return self._live_control.checkpoint()

    def dispatch_pending_planner_request(self, monotonic_ns: int) -> bool:
        """Dispatch a post-tick L6 request without changing layer authority."""
        return self._live_control.dispatch_pending_planner_request(monotonic_ns)

    def set_timing_observer(
        self, observer: Callable[[str, int], None] | None
    ) -> None:
        """Forward passive resident timing to the live-control composition."""

        self._motor_output.set_timing_observer(observer)
        self._live_control.set_timing_observer(observer)

    def tick(self, context: TickContext) -> TickResult:
        if self._shutdown:
            raise RuntimeError("the resident physical control composition is shut down")
        return self._live_control.tick(context)

    def tick_execution(
        self,
        context: TickContext,
    ) -> tuple[TickResult, CaptureRecord]:
        if self._shutdown:
            raise RuntimeError("the resident physical control composition is shut down")
        return self._live_control.tick_execution(context)

    def shutdown(self, context: TickContext) -> TickResult:
        if self._shutdown:
            raise RuntimeError("the resident physical control composition is shut down")
        result = self._live_control.shutdown(context)
        self._shutdown = True
        return result

    def shutdown_execution(
        self,
        context: TickContext,
    ) -> tuple[TickResult, CaptureRecord]:
        if self._shutdown:
            raise RuntimeError("the resident physical control composition is shut down")
        result, record = self._live_control.shutdown_execution(context)
        self._shutdown = True
        return result, record

    def close(self) -> None:
        """Hard-low and release the sole physical capability exactly once."""

        if self._motor_output.closed:
            self._shutdown = True
            return
        try:
            self._motor_output.close()
        finally:
            try:
                self._live_control.close()
            finally:
                self._shutdown = True


__all__ = [
    "ResidentPhysicalControlComposition",
    "ResidentPhysicalControlConfig",
]
