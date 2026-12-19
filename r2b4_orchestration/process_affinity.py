"""Linux task affinity primitives, independent of any robot executor."""
from __future__ import annotations

import os
import threading
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator


CpuSet = tuple[int, ...]


def normalize_cpus(cpus: int | CpuSet) -> CpuSet:
    """Canonical mask; integer input is retained for isolated adapter fixtures."""
    values = (cpus,) if type(cpus) is int else cpus
    if not isinstance(values, tuple) or not values:
        raise ValueError("CPU set must be a non-empty tuple of CPU ids")
    if any(type(cpu) is not int or cpu < 0 for cpu in values):
        raise ValueError("CPU ids must be non-negative integers")
    if len(set(values)) != len(values):
        raise ValueError("CPU set must not contain duplicate ids")
    return tuple(sorted(values))


@dataclass(frozen=True, slots=True)
class AffinityEvidence:
    role: str
    requested_cpus: CpuSet
    applied: bool
    allowed_cpus: CpuSet
    pid: int
    native_id: int
    error: str | None = None

    def as_dict(self) -> dict[str, object]:
        return {
            "role": self.role,
            "requested_cpus": list(self.requested_cpus),
            "applied": self.applied,
            "allowed_cpus": list(self.allowed_cpus),
            "pid": self.pid,
            "native_id": self.native_id,
            "error": self.error,
        }


def set_current_task_role(role: str) -> None:
    """Best-effort /proc role label, independent of CPU-affinity policy.

    Call once in a worker's main task, before device/compute startup. Failure
    never affects the worker's lifecycle; Linux truncates comm to 15 bytes.
    """

    if os.name != "posix":
        return
    safe = "r2b4-" + "".join(ch for ch in role.lower() if ch.isalnum() or ch == "-")
    safe = safe[:15] or "r2b4-worker"
    try:
        path = Path(f"/proc/self/task/{threading.get_native_id()}/comm")
        path.write_text(safe + "\n", encoding="ascii")
    except (OSError, UnicodeError):
        pass


def _current_allowed_cpus() -> tuple[int, ...]:
    getter = getattr(os, "sched_getaffinity", None)
    if not callable(getter):
        return ()
    return tuple(sorted(int(cpu) for cpu in getter(0)))


def _apply_task_affinity(cpus: CpuSet, *, role: str, strict: bool,
                         tid: int) -> AffinityEvidence:
    if not isinstance(role, str) or not role.strip():
        raise ValueError("role must be non-empty")
    if type(strict) is not bool:
        raise TypeError("strict must be bool")
    setter = getattr(os, "sched_setaffinity", None)
    getter = getattr(os, "sched_getaffinity", None)
    allowed: CpuSet = ()
    try:
        if not callable(setter) or not callable(getter):
            raise RuntimeError("OS_AFFINITY_UNAVAILABLE")
        setter(tid, set(cpus))
        allowed = tuple(sorted(getter(tid)))
        if allowed != cpus:
            raise RuntimeError(f"affinity verification failed: {allowed!r}")
        return AffinityEvidence(role, cpus, True, allowed, os.getpid(), tid)
    except ProcessLookupError:
        raise  # A task that exited during /proc enumeration is no longer relevant.
    except (OSError, RuntimeError) as exc:
        if strict:
            raise RuntimeError(f"cannot pin {role} to CPUs {cpus}: {exc}") from exc
        return AffinityEvidence(role, cpus, False, allowed, os.getpid(), tid,
                                f"{type(exc).__name__}:{exc}")


def apply_current_affinity(
    cpus: int | CpuSet, *, role: str, strict: bool = True,
    set_task_name: bool = True,
) -> AffinityEvidence:
    """Set and verify the calling Linux task's complete CPU mask."""
    evidence = _apply_task_affinity(normalize_cpus(cpus), role=role, strict=strict,
                                    tid=threading.get_native_id())
    if set_task_name:
        set_current_task_role(role)
    return evidence


@contextmanager
def temporary_current_affinity(
    cpus: int | CpuSet | None, *, role: str, strict: bool = True,
) -> Iterator[None]:
    """Give new threads/processes a mask, restoring even after startup failure."""
    if cpus is None:
        yield
        return
    cpus = normalize_cpus(cpus)
    getter = getattr(os, "sched_getaffinity", None)
    setter = getattr(os, "sched_setaffinity", None)
    if not callable(getter) or not callable(setter):
        if strict:
            raise RuntimeError("OS_AFFINITY_UNAVAILABLE")
        yield
        return
    previous = set(getter(0))
    comm = Path(f"/proc/self/task/{threading.get_native_id()}/comm")
    try:
        previous_name = comm.read_text(encoding="ascii")
    except (OSError, UnicodeError):
        previous_name = None
    try:
        apply_current_affinity(cpus, role=role, strict=strict)
        yield
    finally:
        if previous_name is not None:
            try:
                comm.write_text(previous_name, encoding="ascii")
            except OSError:
                pass
        try:
            setter(0, previous)
            if set(getter(0)) != previous:
                raise RuntimeError("restored affinity verification failed")
        except (OSError, RuntimeError) as exc:
            # A failed restore must never silently leave control on a worker CPU.
            raise RuntimeError(f"cannot restore affinity after {role}: {exc}") from exc


def apply_process_cpuset(
    cpus: int | CpuSet, *, role: str, strict: bool = True,
    set_task_name: bool = True,
) -> tuple[AffinityEvidence, ...]:
    """Pin all existing tasks; future helpers inherit their creator's mask.

    Call at process startup, before starting component workers. Native helper
    tasks already created by imports are included, not only the Python main.
    """
    cpus = normalize_cpus(cpus)
    main_tid = threading.get_native_id()
    evidence = [apply_current_affinity(cpus, role=role, strict=strict,
                                       set_task_name=set_task_name)]
    try:
        tids = sorted(int(path.name) for path in Path("/proc/self/task").iterdir()
                      if path.name.isdigit() and int(path.name) != main_tid)
    except OSError as exc:
        if strict:
            raise RuntimeError(f"cannot enumerate process tasks: {exc}") from exc
        evidence.append(AffinityEvidence(role, cpus, False, (), os.getpid(), main_tid,
                                         f"cannot enumerate process tasks: {exc}"))
        return tuple(evidence)
    for tid in tids:
        try:
            evidence.append(_apply_task_affinity(cpus, role=role, strict=strict, tid=tid))
        except ProcessLookupError:
            continue
    return tuple(evidence)


