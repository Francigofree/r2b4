"""Native paired GPIO owner for two signed V3 pulse counters."""

from __future__ import annotations

import errno
import threading
from collections import deque
from dataclasses import dataclass
from typing import Callable, Protocol

from r2b4_motion.contracts import TickContext

from .counter_encoder import SignedPulseCounterPairSnapshot, SignedPulseCounterSnapshot, SignedPulseEdge


def _nonnegative_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


def _bool(value: object, name: str) -> bool:
    if type(value) is not bool:
        raise ValueError(f"{name} must be bool")
    return value


@dataclass(frozen=True, slots=True)
class GpioCounterChannelConfig:
    """Immutable pins and quadrature interpretation for one wheel counter."""

    pin_a: int
    pin_b: int
    forward_b_level: int = 1
    invert: bool = False
    pull_up: bool = False

    def __post_init__(self) -> None:
        _nonnegative_int(self.pin_a, "pin_a")
        _nonnegative_int(self.pin_b, "pin_b")
        if self.pin_a == self.pin_b:
            raise ValueError("pin_a and pin_b must be distinct")
        if (
            not isinstance(self.forward_b_level, int)
            or isinstance(self.forward_b_level, bool)
            or self.forward_b_level not in (0, 1)
        ):
            raise ValueError("forward_b_level must be 0 or 1")
        _bool(self.invert, "invert")
        _bool(self.pull_up, "pull_up")



@dataclass(frozen=True, slots=True)
class GpioCounterPairConfig:
    """Immutable ownership for two channels on exactly one GPIO chip."""

    left: GpioCounterChannelConfig
    right: GpioCounterChannelConfig
    gpio_chip: int = 0
    edge_history_capacity: int = 512
    # Raw A/B decision tracing is an explicit offline probe, not live telemetry.
    diagnostic_event_capacity: int = 0

    def __post_init__(self) -> None:
        if not isinstance(self.left, GpioCounterChannelConfig):
            raise TypeError("left must be GpioCounterChannelConfig")
        if not isinstance(self.right, GpioCounterChannelConfig):
            raise TypeError("right must be GpioCounterChannelConfig")
        _nonnegative_int(self.gpio_chip, "gpio_chip")
        capacity = _nonnegative_int(
            self.edge_history_capacity,
            "edge_history_capacity",
        )
        if not 2 <= capacity <= 4096:
            raise ValueError("edge_history_capacity must be within [2, 4096]")
        diagnostic_capacity = _nonnegative_int(
            self.diagnostic_event_capacity,
            "diagnostic_event_capacity",
        )
        if diagnostic_capacity != 0 and not 16 <= diagnostic_capacity <= 16384:
            raise ValueError("diagnostic_event_capacity must be 0 or within [16, 16384]")
        if len(set(self.pins)) != 4:
            raise ValueError("left and right counter GPIO pins must be unique")

    @property
    def pins(self) -> tuple[int, int, int, int]:
        return (
            self.left.pin_a,
            self.left.pin_b,
            self.right.pin_a,
            self.right.pin_b,
        )


class GpioAlertCallback(Protocol):
    """One cancellable callback registration returned by the GPIO backend."""

    def cancel(self) -> object: ...


class GpioCounterBackend(Protocol):
    """Injected lgpio-style operations; the concrete module stays outside V3."""

    BOTH_EDGES: int
    SET_PULL_UP: int

    def gpiochip_open(self, chip: int) -> int: ...

    def gpio_claim_alert(
        self,
        handle: int,
        pin: int,
        edge: int,
        flags: int,
    ) -> object: ...

    def gpio_read(self, handle: int, pin: int) -> int: ...

    def callback(
        self,
        handle: int,
        pin: int,
        edge: int,
        function: Callable[[int, int, int, int], None],
    ) -> GpioAlertCallback: ...

    def gpio_free(self, handle: int, pin: int) -> object: ...

    def gpiochip_close(self, handle: int) -> object: ...


@dataclass(frozen=True, slots=True)
class QuadratureAlertEvent:
    """One bounded raw A/B callback decision for offline diagnosis."""

    channel: str
    callback_timestamp_ns: int
    physical_timestamp_ns: int | None
    level: int
    accepted: bool
    reason: str
    candidate_direction: int | None
    pulse_count_after: int

    def __post_init__(self) -> None:
        if self.channel not in ("A", "B"):
            raise ValueError("channel must be A or B")
        _nonnegative_int(self.callback_timestamp_ns, "callback_timestamp_ns")
        if self.physical_timestamp_ns is not None:
            _nonnegative_int(self.physical_timestamp_ns, "physical_timestamp_ns")
        if self.level not in (0, 1):
            raise ValueError("level must be 0 or 1")
        _bool(self.accepted, "accepted")
        if not isinstance(self.reason, str) or not self.reason:
            raise ValueError("reason must be a non-empty string")
        if self.candidate_direction not in (None, -1, 1):
            raise ValueError("candidate_direction must be -1, 1 or None")
        if not isinstance(self.pulse_count_after, int) or isinstance(self.pulse_count_after, bool):
            raise ValueError("pulse_count_after must be an integer")


@dataclass(slots=True)
class _CounterState:
    pulse_count: int = 0
    read_errors: int = 0
    invalid_alerts: int = 0
    level_a: int = 0
    last_event_timestamp_ns: int | None = None
    level_b: int = 0
    edge_history: deque[SignedPulseEdge] | None = None
    last_a_timestamp_ns: int | None = None
    last_b_timestamp_ns: int | None = None
    last_b_level: int | None = None
    confirmed_direction: int = 0
    pending_direction: int = 0
    quadrature_rejections: int = 0
    # Snapshot-compatible passive counters. No delayed reversal confirmation
    # or asymmetric phase filtering runs in the X4 decoder.
    b_duplicate_rejections: int = 0
    a_phase_rejections: int = 0
    direction_rejections: int = 0
    direction_change_candidates: int = 0
    direction_changes_confirmed: int = 0
    diagnostic_events: deque[QuadratureAlertEvent] | None = None
    last_callback_received_ns: int | None = None
    last_callback_latency_ns: int | None = None
    max_callback_latency_ns: int | None = None
    delivery_mismatch_since_ns: int | None = None


class _CounterView:
    """Capability-limited immutable snapshot view for one owned channel."""

    __slots__ = ("_owner", "_side")

    def __init__(self, owner: "NativeGpioSignedCounterPair", side: str) -> None:
        self._owner = owner
        self._side = side

    @property
    def running(self) -> bool:
        return self._owner.running

    def snapshot(self) -> SignedPulseCounterSnapshot:
        return self._owner._snapshot(self._side)


class NativeGpioSignedCounterPair:
    """Own both A/B edges, with one X4 Gray decoder per wheel.

    Every adjacent Gray transition is one signed count, including reversals
    and bounce (a forward/back transition cancels exactly). Callback times are
    physical lgpio times; there is no asymmetric debounce or inferred A edge.
    Lost/duplicate/out-of-order notifications are explicit integrity failures.
    The Pico PIO replaces this transitional Linux owner at the drive boundary.
    """

    __slots__ = (
        "_backend",
        "_callbacks",
        "_claimed_pins",
        "_closed",
        "_config",
        "_failed",
        "_handle",
        "_left_counter",
        "_lock",
        "_clock",
        "_right_counter",
        "_running",
        "_states",
    )

    def __init__(
        self,
        backend: GpioCounterBackend,
        config: GpioCounterPairConfig,
        *,
        monotonic_ns: Callable[[], int] | None = None,
    ) -> None:
        if not isinstance(config, GpioCounterPairConfig):
            raise TypeError("config must be GpioCounterPairConfig")
        self._validate_backend(backend)
        if monotonic_ns is not None and not callable(monotonic_ns):
            raise TypeError("monotonic_ns must be callable or None")

        self._backend = backend
        self._config = config
        self._lock = threading.Lock()
        self._clock = monotonic_ns
        self._states = {
            side: _CounterState(
                edge_history=deque(maxlen=config.edge_history_capacity),
                diagnostic_events=(deque(maxlen=config.diagnostic_event_capacity)
                    if config.diagnostic_event_capacity else None),
            )
            for side in ("left", "right")
        }
        self._callbacks: list[GpioAlertCallback] = []
        self._claimed_pins: list[int] = []
        self._running = False
        self._closed = False
        self._failed = False
        self._left_counter = _CounterView(self, "left")
        self._right_counter = _CounterView(self, "right")
        self._handle = self._open_handle()
        try:
            self._initialize()
            with self._lock:
                if self._failed:
                    raise OSError(errno.EIO, "ENCODER_X4_INITIALIZATION_INVALID")
                self._running = True
        except Exception:
            self._failed = True
            self._closed = True
            self._release_resources(suppress_errors=True)
            raise

    @staticmethod
    def _validate_backend(backend: GpioCounterBackend) -> None:
        for method_name in (
            "gpiochip_open",
            "gpio_claim_alert",
            "gpio_read",
            "callback",
            "gpio_free",
            "gpiochip_close",
        ):
            if not callable(getattr(backend, method_name, None)):
                raise TypeError(
                    f"backend must provide a callable {method_name} method"
                )
        for constant_name in ("BOTH_EDGES", "SET_PULL_UP"):
            value = getattr(backend, constant_name, None)
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise TypeError(
                    f"backend {constant_name} must be a non-negative integer"
                )

    @staticmethod
    def _checked_call(result: object, operation: str) -> None:
        if isinstance(result, int) and not isinstance(result, bool) and result < 0:
            raise OSError(f"{operation} failed with status {result}")

    def _open_handle(self) -> int:
        handle = self._backend.gpiochip_open(self._config.gpio_chip)
        if not isinstance(handle, int) or isinstance(handle, bool) or handle < 0:
            raise OSError("opening the configured GPIO chip failed")
        return handle

    def _initialize(self) -> None:
        channels = (("left", self._config.left), ("right", self._config.right))
        for _, channel in channels:
            flags = self._backend.SET_PULL_UP if channel.pull_up else 0
            for pin in (channel.pin_a, channel.pin_b):
                self._checked_call(self._backend.gpio_claim_alert(
                    self._handle, pin, self._backend.BOTH_EDGES, flags),
                    f"claim GPIO alert {pin}")
                self._claimed_pins.append(pin)
        for side, channel in channels:
            # Initialization is performed with motor output disabled. Do not
            # invent displacement from the initial phase of the encoder.
            state = self._states[side]
            state.level_a = self._read_level(channel.pin_a)
            state.level_b = self._read_level(channel.pin_b)
            state.last_b_level = state.level_b
            for name, pin in (("B", channel.pin_b), ("A", channel.pin_a)):
                self._callbacks.append(self._register_callback(
                    pin, self._backend.BOTH_EDGES,
                    self._edge_handler(side, channel, name, pin)))

    def _read_level(self, pin: int) -> int:
        level = self._backend.gpio_read(self._handle, pin)
        if not isinstance(level, int) or isinstance(level, bool) or level not in (0, 1):
            raise OSError(f"reading GPIO {pin} did not return a digital level")
        return level

    def _register_callback(
        self,
        pin: int,
        edge: int,
        function: Callable[[int, int, int, int], None],
    ) -> GpioAlertCallback:
        callback = self._backend.callback(self._handle, pin, edge, function)
        if not callable(getattr(callback, "cancel", None)):
            raise TypeError("GPIO callback registration must provide cancel")
        return callback

    def _valid_alert(self, chip: object, gpio: object, expected_pin: int) -> bool:
        # lgpio callback payloads identify the gpiochip device number, not the
        # opaque handle returned by gpiochip_open().
        return (
            isinstance(chip, int)
            and not isinstance(chip, bool)
            and chip == self._config.gpio_chip
            and isinstance(gpio, int)
            and not isinstance(gpio, bool)
            and gpio == expected_pin
        )

    @staticmethod
    def _valid_tick(tick: object) -> bool:
        return (
            isinstance(tick, int)
            and not isinstance(tick, bool)
            and tick >= 0
        )

    @staticmethod
    def _record_event(
        state: _CounterState,
        *,
        channel: str,
        callback_timestamp_ns: int,
        physical_timestamp_ns: int | None,
        level: int,
        accepted: bool,
        reason: str,
        candidate_direction: int | None = None,
    ) -> None:
        events = state.diagnostic_events
        if events is None:
            return
        events.append(
            QuadratureAlertEvent(
                channel=channel,
                callback_timestamp_ns=callback_timestamp_ns,
                physical_timestamp_ns=physical_timestamp_ns,
                level=level,
                accepted=accepted,
                reason=reason,
                candidate_direction=candidate_direction,
                pulse_count_after=state.pulse_count,
            )
        )

    def _edge_handler(
        self, side: str, config: GpioCounterChannelConfig,
        channel: str, pin: int,
    ) -> Callable[[int, int, int, int], None]:
        # AB bits: A=bit 1, B=bit 0. Positive: 00,01,11,10,00.
        deltas = (0, 1, -1, 0, -1, 0, 0, 1,
                  1, 0, 0, -1, 0, -1, 1, 0)
        polarity = (-1 if config.invert else 1) * (1 if config.forward_b_level else -1)

        def handle(chip: int, gpio: int, level: int, tick: int) -> None:
            received_ns = self._callback_receipt_ns()
            with self._lock:
                if self._closed or self._failed:
                    return
                state = self._states[side]
                self._record_callback_delivery(state, tick, received_ns)
                if (not self._valid_alert(chip, gpio, pin)
                        or type(level) is not int or level not in (0, 1)
                        or not self._valid_tick(tick)):
                    state.invalid_alerts += 1
                    self._failed, self._running = True, False
                    return
                if state.last_event_timestamp_ns is not None and tick <= state.last_event_timestamp_ns:
                    state.invalid_alerts += 1
                    self._failed, self._running = True, False
                    reason = "X4_NONMONOTONIC"
                    accepted, direction = False, None
                else:
                    previous = (state.level_a << 1) | state.level_b
                    if channel == "A":
                        state.level_a = level
                        state.last_a_timestamp_ns = tick
                    else:
                        state.level_b = level
                        state.last_b_level = level
                        state.last_b_timestamp_ns = tick
                    current = (state.level_a << 1) | state.level_b
                    state.last_event_timestamp_ns = tick
                    delta = deltas[(previous << 2) | current]
                    accepted = delta != 0
                    direction = delta * polarity if accepted else None
                    if not accepted:
                        # A duplicate callback can indicate a missing opposite
                        # edge. Never silently certify its count as complete.
                        state.invalid_alerts += 1
                        self._failed, self._running = True, False
                        state.quadrature_rejections += 1
                        if channel == "B":
                            state.b_duplicate_rejections += 1
                        else:
                            state.a_phase_rejections += 1
                        reason = "X4_INVALID_TRANSITION"
                    else:
                        if state.confirmed_direction and direction != state.confirmed_direction:
                            state.direction_change_candidates += 1
                            state.direction_changes_confirmed += 1
                        state.confirmed_direction = direction
                        state.pulse_count += direction
                        assert state.edge_history is not None
                        state.edge_history.append(SignedPulseEdge(tick, state.pulse_count))
                        reason = "X4_ACCEPTED"
                self._record_event(state, channel=channel,
                    callback_timestamp_ns=tick, physical_timestamp_ns=tick,
                    level=level, accepted=accepted, reason=reason,
                    candidate_direction=direction)
        return handle

    def _callback_receipt_ns(self) -> int | None:
        # Passive delivery evidence uses the injected production clock. It must
        # neither rewrite the physical lgpio timestamp nor break a callback.
        if self._clock is None:
            return None
        try:
            return self._clock()
        except Exception:
            return None

    @staticmethod
    def _record_callback_delivery(state: _CounterState, tick: int, received_ns: int | None) -> None:
        if (type(tick) is not int or type(received_ns) is not int
                or tick < 0 or received_ns < tick):
            return
        latency_ns = received_ns - tick
        state.last_callback_received_ns = received_ns
        state.last_callback_latency_ns = latency_ns
        state.max_callback_latency_ns = max(state.max_callback_latency_ns or 0, latency_ns)

    @property
    def left_counter(self) -> _CounterView:
        return self._left_counter

    @property
    def right_counter(self) -> _CounterView:
        return self._right_counter

    @property
    def running(self) -> bool:
        with self._lock:
            return self._running

    @property
    def closed(self) -> bool:
        with self._lock:
            return self._closed

    @property
    def failed(self) -> bool:
        with self._lock:
            return self._failed

    def _snapshot(self, side: str) -> SignedPulseCounterSnapshot:
        with self._lock:
            return self._snapshot_locked(side)

    def snapshot_pair(self, context: TickContext) -> SignedPulseCounterPairSnapshot:
        """Close both counts, health and time under the callback owner's lock.

        The production process injects its monotonic clock. Offline callers
        retain explicit TickContext time; no host-clock heuristic is used.
        """
        with self._lock:
            left = self._snapshot_locked("left")
            right = self._snapshot_locked("right")
            captured_ns = context.monotonic_ns if self._clock is None else self._clock()
            return SignedPulseCounterPairSnapshot(
                left, right, self._running, self._running, captured_ns,
            )

    def check_notification_delivery(self, now_ns: int) -> None:
        """Detect physical A/B changes missing from a still-alive notifier.

        This is device-owner I/O, never a control read or synthetic pulse.
        Quiet, matching pins are legal standstill. An observed contradiction
        must persist without callback progress across multiple polls.
        """
        for side, channel in (("left", self._config.left), ("right", self._config.right)):
            with self._lock:
                before = self._states[side].last_callback_received_ns
            # Do not hold the callback lock across physical I/O. A callback
            # racing this read invalidates the comparison below.
            levels = (self._read_level(channel.pin_a), self._read_level(channel.pin_b))
            with self._lock:
                state = self._states[side]
                if (before != state.last_callback_received_ns
                        or (before is not None and now_ns - before < 150_000_000)):
                    state.delivery_mismatch_since_ns = None
                    continue
                if levels == (state.level_a, state.level_b) and state.delivery_mismatch_since_ns is None:
                    continue
                if state.delivery_mismatch_since_ns is None:
                    state.delivery_mismatch_since_ns = now_ns
                elif now_ns - state.delivery_mismatch_since_ns >= 40_000_000:
                    raise OSError(errno.EIO,
                        f"ENCODER_NOTIFICATION_DELIVERY_STALLED:{side}:"
                        f"last_callback_ns={before}:mismatch_since_ns={state.delivery_mismatch_since_ns}:"
                        f"current_ab={levels}:delivered_ab={(state.level_a, state.level_b)}")

    def _snapshot_locked(self, side: str) -> SignedPulseCounterSnapshot:
        state = self._states[side]
        assert state.edge_history is not None
        return SignedPulseCounterSnapshot(
            pulse_count=state.pulse_count,
            read_errors=state.read_errors,
            invalid_alerts=state.invalid_alerts,
            edge_history=tuple(state.edge_history),
            quadrature_rejections=state.quadrature_rejections,
            b_duplicate_rejections=state.b_duplicate_rejections,
            a_phase_rejections=state.a_phase_rejections,
            direction_rejections=state.direction_rejections,
            direction_change_candidates=state.direction_change_candidates,
            direction_changes_confirmed=state.direction_changes_confirmed,
            confirmed_direction=state.confirmed_direction,
            pending_direction=state.pending_direction,
            pending_direction_edges=0,
            last_a_timestamp_ns=state.last_a_timestamp_ns,
            last_b_timestamp_ns=state.last_b_timestamp_ns,
            last_b_level=state.last_b_level,
            last_callback_received_ns=state.last_callback_received_ns,
            last_callback_latency_ns=state.last_callback_latency_ns,
            max_callback_latency_ns=state.max_callback_latency_ns,
        )

    def diagnostic_events(self, side: str) -> tuple[QuadratureAlertEvent, ...]:
        """Return the bounded raw A/B decision trace without motor authority."""

        if side not in self._states:
            raise ValueError("side must be left or right")
        with self._lock:
            events = self._states[side].diagnostic_events
            return () if events is None else tuple(events)

    def _release_resources(self, *, suppress_errors: bool) -> None:
        first_error: Exception | None = None
        for callback in reversed(self._callbacks):
            try:
                self._checked_call(callback.cancel(), "cancel GPIO callback")
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        self._callbacks.clear()
        for pin in reversed(self._claimed_pins):
            try:
                self._checked_call(
                    self._backend.gpio_free(self._handle, pin),
                    f"free GPIO {pin}",
                )
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        self._claimed_pins.clear()
        try:
            self._checked_call(
                self._backend.gpiochip_close(self._handle),
                "close GPIO chip",
            )
        except Exception as exc:
            if first_error is None:
                first_error = exc
        if first_error is not None and not suppress_errors:
            raise first_error

    def close(self) -> None:
        """Stop alert mutation and release every GPIO resource exactly once."""

        with self._lock:
            if self._closed:
                return
            self._running = False
            self._closed = True
        try:
            self._release_resources(suppress_errors=False)
        except Exception:
            with self._lock:
                self._failed = True
            raise


__all__ = [
    "GpioAlertCallback",
    "GpioCounterBackend",
    "GpioCounterChannelConfig",
    "GpioCounterPairConfig",
    "NativeGpioSignedCounterPair",
    "QuadratureAlertEvent",
]
