"""Linux CPU-affinity policy and bounded resident timing evidence.

This module is operational infrastructure only.  It owns no V3 command,
mission, safety, sensor or motor authority and it is not replay state.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Mapping


from r2b4_orchestration.process_affinity import (
    CpuSet, AffinityEvidence, normalize_cpus, apply_current_affinity,
    temporary_current_affinity, apply_process_cpuset, _current_allowed_cpus,
)


@dataclass(frozen=True, slots=True)
class RuntimeAffinityConfig:
    """Scheduling masks only; control remains the sole L0–L12 execution lane."""

    enabled: bool = False
    strict: bool = True
    control_cpus: CpuSet = (3,)
    runtime_background_cpus: CpuSet = (1, 2)
    encoder_cpus: CpuSet = (0,)
    imu_cpus: CpuSet = (0,)
    lidar_owner_cpus: CpuSet = (2,)
    lidar_matcher_cpus: CpuSet = (2,)
    vision_cpus: CpuSet = (1,)
    planner_cpus: CpuSet = (1,)
    capture_cpus: CpuSet = (1, 2)
    status_cpus: CpuSet = (1, 2)
    command_cpus: CpuSet = (1, 2)
    l0_encoder_cpus: CpuSet = (0,)
    l0_imu_cpus: CpuSet = (0,)
    l0_lidar_cpus: CpuSet = (2,)
    l0_aux_cpus: CpuSet = (1, 2)
    operator_cpus: CpuSet = (1, 2)
    voice_cpus: CpuSet = (1, 2)
    er2_cpus: CpuSet = (1, 2)
    diagnostics_cpus: CpuSet = (1, 2)

    def __post_init__(self) -> None:
        if type(self.enabled) is not bool or type(self.strict) is not bool:
            raise TypeError("enabled and strict must be bool")
        for name in self.cpu_roles():
            value = getattr(self, name)
            if not isinstance(value, tuple):
                raise ValueError(f"{name} must be a CPU tuple")
            try:
                object.__setattr__(self, name, normalize_cpus(value))
            except ValueError as exc:
                raise ValueError(f"{name}: {exc}") from exc
        if len(self.control_cpus) != 1:
            raise ValueError("control_cpus must contain exactly one CPU")
        for name, cpus in self.cpu_roles().items():
            if name != "control_cpus" and set(cpus).intersection(self.control_cpus):
                raise ValueError(f"{name} must be disjoint from control_cpus")

    def cpu_roles(self) -> dict[str, CpuSet]:
        return {field.name: getattr(self, field.name)
                for field in fields(self) if field.name.endswith("_cpus")}

    def as_dict(self) -> dict[str, object]:
        return {"enabled": self.enabled, "strict": self.strict,
                **{name: list(cpus) for name, cpus in self.cpu_roles().items()}}


def load_runtime_affinity_config(path_value: str | Path) -> RuntimeAffinityConfig:
    """Compatibility entrypoint; policy is resolved with all robot files."""
    from r2b4_orchestration.config import ConfigResolver
    path = Path(path_value)
    return ConfigResolver(path.with_name("hardver.json"), path.with_name("fizika.json"), path.with_name("speed_map.json"), path).resolve().affinity


def apply_process_affinity_layout(config: RuntimeAffinityConfig) -> tuple[AffinityEvidence, ...]:
    """Keep imported helpers off control, then pin the sole control task."""
    if not isinstance(config, RuntimeAffinityConfig):
        raise TypeError("config must be RuntimeAffinityConfig")
    if not config.enabled:
        return ()
    # Verify OS/cgroup availability before any device startup. Inherited masks
    # can be narrower than the configured roles, so getaffinity alone is not a
    # usable availability test. Probe each distinct mask and restore the caller.
    for cpus in set(config.cpu_roles().values()):
        with temporary_current_affinity(cpus, role="startup-check", strict=config.strict):
            pass
    evidence = apply_process_cpuset(config.runtime_background_cpus,
                                    role="background", strict=config.strict)
    return (*evidence, apply_current_affinity(config.control_cpus,
                                             role="control", strict=config.strict))


def apply_host_affinity(project_root: str | Path, role: str) -> tuple[AffinityEvidence, ...]:
    """Entry-point policy for standalone services and operator/diagnostic tools."""
    config = load_runtime_affinity_config(Path(project_root) / "conf" / "vezerles.json")
    cpus = config.cpu_roles()[role + "_cpus"]
    if not config.enabled:
        return ()
    return apply_process_cpuset(cpus, role=role, strict=config.strict)


_HISTOGRAM_STEP_NS = 100_000  # 0.1 ms resolution
_HISTOGRAM_MAX_NS = 100_000_000  # 100 ms + overflow bin

# These are code-region elapsed-time labels, not V3 contracts or replay state.
# PIPELINE_TOTAL intentionally overlaps L1-L12; MOTOR_WRITE is inside L12.
CONTROL_PHASE_ORDER = (
    "L0_READ",
    "COMMAND_SNAPSHOT",
    "PIPELINE_TOTAL",
    *(f"L{index}" for index in range(1, 13)),
    "MOTOR_WRITE",
    "POST_CONTROL",
    "ASYNC_L6_DISPATCH",
    "CAPTURE_CHECKPOINT",
    "CAPTURE_TAP",
    *(name + "_CPU" for name in ("L0_READ", "COMMAND_SNAPSHOT", "PIPELINE_TOTAL",
                                 *(f"L{i}" for i in range(1, 13)), "MOTOR_WRITE", "POST_CONTROL")),
)


class _TimingHistogram:
    __slots__ = ("_buckets", "_count", "_sum", "_max")

    def __init__(self) -> None:
        self._buckets = [0] * (_HISTOGRAM_MAX_NS // _HISTOGRAM_STEP_NS + 2)
        self._count = 0
        self._sum = 0
        self._max = 0

    @property
    def count(self) -> int:
        return self._count

    @property
    def maximum(self) -> int:
        return self._max

    @property
    def mean(self) -> int:
        return int(round(self._sum / self._count)) if self._count else 0

    def add(self, value_ns: int) -> None:
        value = max(0, int(value_ns))
        index = min(value // _HISTOGRAM_STEP_NS, len(self._buckets) - 1)
        self._buckets[index] += 1
        self._count += 1
        self._sum += value
        self._max = max(self._max, value)

    def percentile(self, q: float) -> int:
        if not 0.0 < q <= 1.0 or not math.isfinite(q):
            raise ValueError("percentile q must be in (0, 1]")
        if not self._count:
            return 0
        target = max(1, math.ceil(self._count * q))
        seen = 0
        for index, count in enumerate(self._buckets):
            seen += count
            if seen >= target:
                if index == len(self._buckets) - 1:
                    return max(_HISTOGRAM_MAX_NS, self._max)
                return index * _HISTOGRAM_STEP_NS
        return self._max


@dataclass(frozen=True, slots=True)
class RuntimePhaseTimingEvidence:
    name: str
    count: int
    mean_ns: int
    p50_ns: int
    p95_ns: int
    p99_ns: int
    max_ns: int
    over_5ms_count: int
    over_10ms_count: int
    over_20ms_count: int

    def as_dict(self) -> dict[str, int]:
        return {
            "count": self.count,
            "mean_ns": self.mean_ns,
            "p50_ns": self.p50_ns,
            "p95_ns": self.p95_ns,
            "p99_ns": self.p99_ns,
            "max_ns": self.max_ns,
            "over_5ms_count": self.over_5ms_count,
            "over_10ms_count": self.over_10ms_count,
            "over_20ms_count": self.over_20ms_count,
        }


@dataclass(frozen=True, slots=True)
class RuntimeTimingEvidence:
    target_period_ns: int
    tick_count: int
    period_count: int
    period_mean_ns: int
    period_p50_ns: int
    period_p95_ns: int
    period_p99_ns: int
    period_max_ns: int
    period_over_25ms_count: int
    period_over_40ms_count: int
    lateness_p99_ns: int
    lateness_max_ns: int
    lateness_over_2ms_count: int
    control_p99_ns: int
    control_max_ns: int
    observer_p99_ns: int
    observer_max_ns: int
    work_p99_ns: int
    work_max_ns: int
    work_over_period_count: int
    control_phases: tuple[RuntimePhaseTimingEvidence, ...] = ()

    def as_dict(self) -> dict[str, object]:
        payload: dict[str, object] = {
            name: int(getattr(self, name))
            for name in self.__dataclass_fields__
            if name != "control_phases"
        }
        if self.control_phases:
            payload["control_phase_timing"] = {
                "schema": "R2B4_RUNTIME_PHASE_TIMING_V1",
                "clock": "time.perf_counter_ns",
                "cpu_clock": "time.thread_time_ns",
                "scope": "NORMAL_TICKS_ONLY",
                "causal_claim": False,
                "pipeline_total_overlaps_layers": True,
                "motor_write_overlaps_l12": True,
                "note": (
                    "Code-region elapsed wall time; *_CPU uses time.thread_time_ns. "
                    "Wall minus thread CPU includes blocking, GIL waits and scheduler "
                    "preemption; it does not distinguish these causes."
                ),
                "phases": {item.name: item.as_dict() for item in self.control_phases},
            }
        return payload


class _RuntimePhaseAccumulator:
    __slots__ = ("histogram", "over_5ms", "over_10ms", "over_20ms")

    def __init__(self) -> None:
        self.histogram = _TimingHistogram()
        self.over_5ms = 0
        self.over_10ms = 0
        self.over_20ms = 0

    def add(self, duration_ns: int) -> None:
        duration = max(0, int(duration_ns))
        self.histogram.add(duration)
        self.over_5ms += int(duration > 5_000_000)
        self.over_10ms += int(duration > 10_000_000)
        self.over_20ms += int(duration > 20_000_000)

    def snapshot(self, name: str) -> RuntimePhaseTimingEvidence:
        return RuntimePhaseTimingEvidence(
            name=name,
            count=self.histogram.count,
            mean_ns=self.histogram.mean,
            p50_ns=self.histogram.percentile(0.50),
            p95_ns=self.histogram.percentile(0.95),
            p99_ns=self.histogram.percentile(0.99),
            max_ns=self.histogram.maximum,
            over_5ms_count=self.over_5ms,
            over_10ms_count=self.over_10ms,
            over_20ms_count=self.over_20ms,
        )


@dataclass(frozen=True, slots=True)
class RuntimeTimingWindow:
    """Every normal tick in one capture interval, independent of sample rate.

    Period measures scheduling. Control wall includes input closure and L0-L12;
    pipeline wall is the existing L1-L12 region and overlaps control wall. Neither
    elapsed clock alone attributes delays to physical I/O, GIL or preemption.
    """

    window_start_monotonic_ns: int
    window_end_monotonic_ns: int
    target_period_ns: int
    tick_count: int
    period_count: int
    period_sum_ns: int
    period_max_ns: int
    lateness_max_ns: int
    control_count: int
    control_wall_sum_ns: int
    control_wall_max_ns: int
    pipeline_count: int
    pipeline_wall_sum_ns: int
    pipeline_wall_max_ns: int


class RuntimeTimingAccumulator:
    """Fixed-memory timing evidence for one resident control session."""

    __slots__ = (
        "_target",
        "_last_tick_ns",
        "_ticks",
        "_period",
        "_lateness",
        "_control",
        "_observer",
        "_work",
        "_period_over_25",
        "_period_over_40",
        "_lateness_over_2",
        "_work_over_period",
        "_control_phases",
        "_window",
        "_window_start_ns",
    )

    def __init__(self, target_period_ns: int) -> None:
        if (
            not isinstance(target_period_ns, int)
            or isinstance(target_period_ns, bool)
            or target_period_ns <= 0
        ):
            raise ValueError("target_period_ns must be a positive integer")
        self._target = target_period_ns
        self._last_tick_ns: int | None = None
        self._ticks = 0
        self._period = _TimingHistogram()
        self._lateness = _TimingHistogram()
        self._control = _TimingHistogram()
        self._observer = _TimingHistogram()
        self._work = _TimingHistogram()
        self._period_over_25 = 0
        self._period_over_40 = 0
        self._lateness_over_2 = 0
        self._work_over_period = 0
        self._control_phases = {
            name: _RuntimePhaseAccumulator() for name in CONTROL_PHASE_ORDER
        }
        # Fixed scalar counters only; no extra histograms or per-tick objects.
        self._window = [0] * 11
        self._window_start_ns = None

    def observe_tick_start(self, now_ns: int, deadline_ns: int) -> None:
        now = int(now_ns)
        deadline = int(deadline_ns)
        if self._window_start_ns is None:
            # The first period after capture begins at the preceding tick,
            # which is included in period_sum/count even though it was emitted
            # by the previous window. Keep the time bounds consistent with it.
            self._window_start_ns = now if self._last_tick_ns is None else self._last_tick_ns
        if self._last_tick_ns is not None:
            period = max(0, now - self._last_tick_ns)
            self._period.add(period)
            self._period_over_25 += int(period > 25_000_000)
            self._period_over_40 += int(period > 40_000_000)
            self._window[1] += 1
            self._window[2] += period
            self._window[3] = max(self._window[3], period)
        lateness = max(0, now - deadline)
        self._lateness.add(lateness)
        self._lateness_over_2 += int(lateness > 2_000_000)
        self._last_tick_ns = now
        self._ticks += 1
        self._window[0] += 1
        self._window[4] = max(self._window[4], lateness)

    def observe_control(self, duration_ns: int) -> None:
        self._control.add(duration_ns)
        duration = max(0, int(duration_ns))
        self._window[5] += 1
        self._window[6] += duration
        self._window[7] = max(self._window[7], duration)

    def observe_control_phase(self, name: str, duration_ns: int) -> None:
        phase = self._control_phases.get(name)
        if phase is None:
            raise ValueError(f"unknown control timing phase: {name}")
        phase.add(duration_ns)
        if name == "PIPELINE_TOTAL":
            duration = max(0, int(duration_ns))
            self._window[8] += 1
            self._window[9] += duration
            self._window[10] = max(self._window[10], duration)

    def take_capture_window(self) -> RuntimeTimingWindow | None:
        """Small immutable observation, called only at a requested capture tick."""
        if self._window_start_ns is None or self._last_tick_ns is None:
            return None
        result = RuntimeTimingWindow(self._window_start_ns, self._last_tick_ns,
            self._target, *self._window)
        self._window = [0] * 11
        self._window_start_ns = None
        return result

    def observe_observer(self, duration_ns: int) -> None:
        self._observer.add(duration_ns)

    def observe_work(self, duration_ns: int) -> None:
        duration = max(0, int(duration_ns))
        self._work.add(duration)
        self._work_over_period += int(duration > self._target)

    def snapshot(self) -> RuntimeTimingEvidence:
        return RuntimeTimingEvidence(
            target_period_ns=self._target,
            tick_count=self._ticks,
            period_count=self._period.count,
            period_mean_ns=self._period.mean,
            period_p50_ns=self._period.percentile(0.50),
            period_p95_ns=self._period.percentile(0.95),
            period_p99_ns=self._period.percentile(0.99),
            period_max_ns=self._period.maximum,
            period_over_25ms_count=self._period_over_25,
            period_over_40ms_count=self._period_over_40,
            lateness_p99_ns=self._lateness.percentile(0.99),
            lateness_max_ns=self._lateness.maximum,
            lateness_over_2ms_count=self._lateness_over_2,
            control_p99_ns=self._control.percentile(0.99),
            control_max_ns=self._control.maximum,
            observer_p99_ns=self._observer.percentile(0.99),
            observer_max_ns=self._observer.maximum,
            work_p99_ns=self._work.percentile(0.99),
            work_max_ns=self._work.maximum,
            work_over_period_count=self._work_over_period,
            control_phases=tuple(
                self._control_phases[name].snapshot(name)
                for name in CONTROL_PHASE_ORDER
                if self._control_phases[name].histogram.count
            ),
        )


__all__ = [
    "AffinityEvidence",
    "RuntimeAffinityConfig",
    "RuntimePhaseTimingEvidence",
    "RuntimeTimingAccumulator",
    "RuntimeTimingEvidence",
    "CpuSet",
    "normalize_cpus",
    "apply_host_affinity",
    "apply_process_cpuset",
    "apply_current_affinity",
    "apply_process_affinity_layout",
    "load_runtime_affinity_config",
    "temporary_current_affinity",
]
