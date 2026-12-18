"""L2 freshness, ordering and source-health admission."""

from __future__ import annotations

from dataclasses import dataclass

from r2b4_motion.contracts import (
    AcquisitionFrame,
    AdmittedFrame,
    DeviceHealthState,
    Observation,
    RejectedObservation,
    RejectionReason,
)


@dataclass(frozen=True, slots=True)
class AdmissionConfig:
    """Immutable time-alignment limits injected into the L2 state owner."""

    max_sample_age_ns: int
    max_future_skew_ns: int
    global_pose_max_age_ns: int | None = None

    def __post_init__(self) -> None:
        for name in ("max_sample_age_ns", "max_future_skew_ns"):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")
        if self.global_pose_max_age_ns is not None and (
                type(self.global_pose_max_age_ns) is not int or self.global_pose_max_age_ns <= 0):
            raise ValueError("global_pose_max_age_ns must be a positive integer or None")


@dataclass(frozen=True, slots=True)
class AdmissionStateCheckpoint:
    last_sequences: tuple[tuple[str, str, int], ...]
    source_generations: tuple[tuple[str, str, str, int], ...] = ()
    mcu_samples: tuple[Observation, ...] = ()

    def __post_init__(self) -> None:
        for device_id, kind, sequence in self.last_sequences:
            if not device_id or not kind or sequence < 0:
                raise ValueError("admission checkpoint contains an invalid sequence")
        for device_id, kind, generation, measured_ns in self.source_generations:
            if not device_id or not kind or not generation or measured_ns < 0:
                raise ValueError("admission checkpoint contains invalid vision lineage")
        keys = [(item.source_device_id, item.kind) for item in self.mcu_samples]
        if len(keys) != len(set(keys)) or any(item.mcu_wheel is None for item in self.mcu_samples):
            raise ValueError('admission checkpoint contains invalid MCU sample identity')


class InputAdmission:
    """Own per-source sequence history and close L2 admission deterministically."""

    __slots__ = ("_config", "_last_sequences", "_source_generations", "_mcu_samples")

    def __init__(self, config: AdmissionConfig) -> None:
        self._config = config
        self._last_sequences: dict[tuple[str, str], int] = {}
        self._source_generations: dict[tuple[str, str], tuple[str, int]] = {}
        self._mcu_samples: dict[tuple[str, str], Observation] = {}

    def checkpoint(self) -> AdmissionStateCheckpoint:
        return AdmissionStateCheckpoint(
            tuple(
                (device_id, kind, sequence)
                for (device_id, kind), sequence in sorted(self._last_sequences.items())
            ),
            tuple((device_id, kind, generation, measured_ns)
                  for (device_id, kind), (generation, measured_ns)
                  in sorted(self._source_generations.items())),
            tuple(value for _, value in sorted(self._mcu_samples.items())),
        )

    def restore(self, checkpoint: AdmissionStateCheckpoint) -> None:
        if not isinstance(checkpoint, AdmissionStateCheckpoint):
            raise TypeError("checkpoint must be AdmissionStateCheckpoint")
        self._last_sequences = {
            (device_id, kind): sequence
            for device_id, kind, sequence in checkpoint.last_sequences
        }
        self._source_generations = {
            (device_id, kind): (generation, measured_ns)
            for device_id, kind, generation, measured_ns in checkpoint.source_generations
        }
        self._mcu_samples = {(item.source_device_id, item.kind): item
                             for item in checkpoint.mcu_samples}

    def __call__(self, frame: AcquisitionFrame) -> AdmittedFrame:
        present = {(sample.device_id, sample.kind) for sample in frame.samples if sample.mcu_wheel is not None}
        self._mcu_samples = {key: value for key, value in self._mcu_samples.items() if key in present}
        health_by_device = {item.device_id: item.state for item in frame.io_health}
        degraded = {
            item.device_id
            for item in frame.io_health
            if item.state is not DeviceHealthState.OK
        }
        accepted: list[Observation] = []
        rejected: list[RejectedObservation] = []
        mcu_feedback: dict[str, Observation] = {}
        rejection_keys: set[tuple[str, int, RejectionReason]] = set()

        for sample in frame.samples:
            key = (sample.device_id, sample.kind)
            previous_sequence = self._last_sequences.get(key)
            reason: RejectionReason | None = None
            age_ns = max(0, frame.context.monotonic_ns - sample.captured_monotonic_ns)
            values = {field.key: field.value for field in sample.values}
            maximum_age_ns = (self._config.global_pose_max_age_ns
                              if sample.kind == "lidar_pose" and self._config.global_pose_max_age_ns is not None
                              else self._config.max_sample_age_ns)
            measurement_timing_valid = values.get("measurement_timing_valid", True)
            measurement_stale = values.get("measurement_stale", False)
            if sample.kind == "ekf_heading" and values.get("sample_time_qualified") is True:
                # The physical interval is already closed by the producer.
                # Neither publication nor a newer control tick may shorten it.
                start = values.get("read_started_monotonic_ns")
                end = values.get("read_completed_monotonic_ns")
                latest = values.get("sample_time_latest_ns")
                if (any(type(t) is not int for t in (start, end, latest))
                        or not sample.captured_monotonic_ns <= start <= latest == end <= frame.context.monotonic_ns):
                    measurement_timing_valid = False
            generation = values.get("owner_generation", "") if sample.kind in {
                "camera_frame_health", "person_detection"
            } else ""
            if not isinstance(generation, str):
                raise ValueError(f"{sample.kind}.owner_generation must be str")
            current_generation = self._source_generations.get(key)
            generation_error = None
            if current_generation is not None and not generation:
                generation_error = RejectionReason.UNTRUSTED
            elif generation and (current_generation is None or generation != current_generation[0]):
                if current_generation is not None and sample.captured_monotonic_ns <= current_generation[1]:
                    generation_error = RejectionReason.OUT_OF_ORDER
                else:
                    # The prior physical device closes before the new owner
                    # generation measures; sequence may reset, time may not.
                    previous_sequence = None
            if generation_error is not None:
                degraded.add(sample.device_id)
            for value, name in (
                (measurement_timing_valid, "measurement_timing_valid"),
                (measurement_stale, "measurement_stale"),
            ):
                if type(value) is not bool:
                    raise ValueError(f"{sample.kind}.{name} must be bool")
            if not measurement_timing_valid or measurement_stale:
                degraded.add(sample.device_id)

            if generation_error is not None:
                reason = generation_error
            elif not measurement_timing_valid:
                reason = RejectionReason.TIME_ALIGNMENT_FAILED
            elif measurement_stale or age_ns > maximum_age_ns:
                reason = RejectionReason.STALE
            elif (
                sample.captured_monotonic_ns
                > frame.context.monotonic_ns + self._config.max_future_skew_ns
            ):
                reason = RejectionReason.TIME_ALIGNMENT_FAILED
            elif health_by_device.get(sample.device_id) in {
                None,
                DeviceHealthState.FAILED,
                DeviceHealthState.UNKNOWN,
            }:
                degraded.add(sample.device_id)
                reason = RejectionReason.UNTRUSTED
            elif previous_sequence is not None and sample.sequence == previous_sequence:
                reason = RejectionReason.DUPLICATE
            elif previous_sequence is not None and sample.sequence < previous_sequence:
                reason = RejectionReason.OUT_OF_ORDER

            observation = None
            if sample.mcu_wheel is not None:
                observation = Observation(sample.kind, sample.device_id, sample.sequence,
                    sample.captured_monotonic_ns, sample.values, sample.mcu_wheel, sample.lidar_safety)
                previous = self._mcu_samples.get(key)
                if reason is RejectionReason.DUPLICATE and observation != previous:
                    reason = RejectionReason.UNTRUSTED
                    degraded.add(sample.device_id)
                if reason is None:
                    self._mcu_samples[key] = observation
                if (reason in (None, RejectionReason.DUPLICATE)
                        and health_by_device.get(sample.device_id) is DeviceHealthState.OK):
                    mcu_feedback[sample.device_id] = observation
                else:
                    # A published loss cannot be healed by replaying the old sample.
                    self._mcu_samples.pop(key, None)
                    mcu_feedback.pop(sample.device_id, None)

            if (
                generation_error is None
                and reason is not RejectionReason.TIME_ALIGNMENT_FAILED
                and (previous_sequence is None or sample.sequence > previous_sequence)
            ):
                self._last_sequences[key] = sample.sequence
                if generation:
                    self._source_generations[key] = (generation, max(
                        sample.captured_monotonic_ns,
                        current_generation[1] if current_generation is not None else 0,
                    ))

            if reason is not None:
                rejection_key = (sample.device_id, sample.sequence, reason)
                if rejection_key not in rejection_keys:
                    rejected.append(
                        RejectedObservation(
                            source_device_id=sample.device_id,
                            source_sequence=sample.sequence,
                            reason=reason,
                            age_ns=age_ns,
                        )
                    )
                    rejection_keys.add(rejection_key)
                continue
            accepted.append(
                observation if observation is not None else Observation(
                    kind=sample.kind,
                    source_device_id=sample.device_id,
                    source_sequence=sample.sequence,
                    captured_monotonic_ns=sample.captured_monotonic_ns,
                    values=sample.values,
                    mcu_wheel=sample.mcu_wheel,
                    lidar_safety=sample.lidar_safety,
                )
            )

        return AdmittedFrame(
            frame.context,
            tuple(accepted),
            tuple(rejected),
            tuple(sorted(degraded)),
            frame.io_health,
            tuple(mcu_feedback.values()),
        )


def admit(frame: AcquisitionFrame) -> AdmittedFrame:
    """Admit a closed fake frame for the STOP-only validation composition."""

    accepted = tuple(
        Observation(
            kind=sample.kind,
            source_device_id=sample.device_id,
            source_sequence=sample.sequence,
            captured_monotonic_ns=sample.captured_monotonic_ns,
            values=sample.values,
            mcu_wheel=sample.mcu_wheel,
            lidar_safety=sample.lidar_safety,
        )
        for sample in frame.samples
    )
    degraded = tuple(
        health.device_id
        for health in frame.io_health
        if health.state is not DeviceHealthState.OK
    )
    return AdmittedFrame(frame.context, accepted, (), degraded, frame.io_health)


__all__ = ["AdmissionConfig", "AdmissionStateCheckpoint", "InputAdmission", "admit"]
