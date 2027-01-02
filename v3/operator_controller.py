"""High-level, UI-agnostic operator API for the R2B4 V3 robot.

This module sits above the canonical command/runtime boundary.  It owns host-side
orchestration only: process lifecycle, capture lifecycle, readiness/ALLOW waits,
high-level test sequencing and diagnostics.  It does not own motor authority and
never bypasses the canonical V3 CommandGateway -> L5 -> ... -> L12 path.

The public ``OperatorController`` API is intentionally independent of the shell
launcher so the same surface can be used by a CLI, GUI, agent or AI tool.
"""

from __future__ import annotations

import fcntl
import functools
import json
import math
import os
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Mapping

from v3.capture_rate import DEFAULT_CAPTURE_HZ, validate_capture_hz
from v3.adapters.resident_command import ResidentCommandClient, ResidentCommandMailboxConfig
from v3.control_cli import RESIDENT_PROCESS_STATUS_SCHEMA, _read_status
from v3.contracts import ExplorePreferences
from v3.mcap_reader import McapReadError, McapReader
from v3.resident_status import HOST_STATUS_MAX_AGE_NS, status_is_fresh, stop_is_acknowledged


DEFAULT_CAPTURE_MODE = "full"
CAPTURE_MODES = frozenset({"alap", "full", "nincs"})


class OperatorError(RuntimeError):
    """A host/operator operation could not be completed safely."""

    def __init__(self, message: str, *, reason_code: str | None = None):
        self.reason_code = reason_code
        super().__init__(f"{reason_code}:{message}" if reason_code else message)


def _runtime_failure_error(diagnostics: Mapping[str, object], message: str, *,
                           baseline: Mapping[str, object] | None = None) -> OperatorError:
    """Keep a failed runtime's root cause compact at the host execution edge.

    Full status/log diagnostics remain observation data. They must not become
    an exception payload that can break the Brain's bounded result contract.
    """
    status = diagnostics.get("status")
    status = status if isinstance(status, Mapping) else {}
    if baseline is not None and status == baseline:
        status = {}  # A previous runtime's report is not this startup's fault.
    payload = status
    # A startup failure may exit before the status sidecar publishes its report.
    # The existing runtime log can still identify that failure without copying
    # its complete report into the execution result.
    tail = diagnostics.get("runtime_log_tail", ())
    for line in reversed(tail if isinstance(tail, (tuple, list)) else ()):
        if not isinstance(line, str) or len(line) > 65_536:
            continue
        try:
            record = json.loads(line)
        except (ValueError, TypeError):
            continue
        if isinstance(record, Mapping) and (record.get("fault_layer") or record.get("error_type")):
            payload = record
            break
    report = payload.get("report")
    report = report if isinstance(report, Mapping) else payload
    fault = report.get("fault_layer") or payload.get("fault_layer")
    error_type = payload.get("error_type")
    if fault:
        code = "RUNTIME_FAULT:" + str(fault)[:32]
    elif error_type or payload.get("state", payload.get("status")) in {"ERROR", "STOPPED"}:
        code = "PROCESS_CRASH:" + str(error_type or "RUNTIME_EXITED")[:64]
    else:
        code = "TRANSPORT_FAILURE:RUNTIME_READY_TIMEOUT"
    fields = {
        "state": payload.get("state", payload.get("status")),
        "fault_layer": fault,
        "reason": report.get("final_reason", report.get("exit_reason", payload.get("safety_reason"))),
        "error_type": error_type,
        "tick_id": payload.get("tick_id", report.get("last_tick_id")),
    }
    detail = "; ".join(f"{key}={str(value)[:96]}" for key, value in fields.items() if value is not None)
    runtime_log = diagnostics.get("runtime_log")
    if isinstance(runtime_log, str):
        detail += "; runtime_log=" + runtime_log[:256]
    return OperatorError(message + ("; " + detail if detail else ""), reason_code=code)


@dataclass(frozen=True, slots=True)
class OperatorEvent:
    kind: str
    message: str
    data: Mapping[str, object] | None = None


@dataclass(frozen=True, slots=True)
class MotionHandle:
    pid: int
    label: str
    command_id: str
    capture_mode: str


@dataclass(frozen=True, slots=True)
class MotionPreparation:
    # Proof that finite-motion state and admission share one runtime session.
    runtime_pid: int
    capture_mode: str
    capture_hz: int
    capture: bool


@dataclass(frozen=True, slots=True)
class OperatorSnapshot:
    runtime_running: bool
    runtime_pid: int | None
    capture_mode: str | None
    status: Mapping[str, object] | None


def _serialized_operator_transition(method):
    @functools.wraps(method)
    def wrapped(self, *args, **kwargs):
        with self.operator_transition():
            return method(self, *args, **kwargs)

    return wrapped


class OperatorController:
    """General R2B4 operator/session controller.

    ``event_sink`` is optional.  A GUI/agent can consume structured events;
    callers that only need programmatic control may omit it entirely.
    """

    def __init__(
        self,
        project_root: Path | str | None = None,
        *,
        event_sink: Callable[[OperatorEvent], None] | None = None,
        python_executable: str | None = None,
        live_io_dir: Path | str | None = None,
    ) -> None:
        root = Path(project_root) if project_root is not None else Path(__file__).resolve().parents[1]
        self.root = root.resolve()
        self.runtime_dir = self.root / "runtime"
        self.capture_dir = self.runtime_dir / "captures"
        if live_io_dir is None:
            self.status_file = self.runtime_dir / "v3_status.json"
            self.command_file = self.runtime_dir / "v3_command.json"
        else:
            from v3.live_io_paths import runtime_mailbox_path
            self.status_file = runtime_mailbox_path(Path(live_io_dir)/"v3_status.json", self.root,
                                                   filename="v3_status.json")
            self.command_file = runtime_mailbox_path(Path(live_io_dir)/"v3_command.json", self.root,
                                                    filename="v3_command.json")
        self.runtime_pid_file = self.runtime_dir / ".r2b4_runtime_pid"
        self.command_pid_file = self.runtime_dir / ".r2b4_command_pid"
        self.sequence_pid_file = self.runtime_dir / ".r2b4_sequence_pid"
        self.capture_path_file = self.runtime_dir / ".r2b4_capture_path"
        self.capture_used_file = self.runtime_dir / ".r2b4_capture_triggered"
        self.capture_mode_file = self.runtime_dir / ".r2b4_capture_mode"
        self.capture_hz_file = self.runtime_dir / ".r2b4_capture_hz"
        self.movement_capture_file = self.runtime_dir / ".r2b4_movement_capture"
        self.runtime_log_file = self.runtime_dir / ".r2b4_runtime_log"
        self.command_log_file = self.runtime_dir / ".r2b4_command_log"
        self.operator_lock_file = self.runtime_dir / ".r2b4_operator.lock"
        self.physics_file = self.root / "conf" / "fizika.json"
        self.python = python_executable or sys.executable
        self._event_sink = event_sink
        self._transition_thread_lock = threading.RLock()
        self._transition_depth = 0
        self._transition_stream = None
        self._transition_deadline = None
        self._transition_cancel_event = None
        self._runtime_start_identity: tuple[int, int | None] = (0, None)
        self._command_process: subprocess.Popen | None = None

    # ------------------------------------------------------------------
    # Public API: status / lifecycle
    # ------------------------------------------------------------------

    @property
    def runtime_start_identity(self) -> tuple[int, int | None]:
        """Local creation identity; another operator instance cannot claim it."""
        return self._runtime_start_identity

    def snapshot(self) -> OperatorSnapshot:
        pid = self._runtime_pid()
        status = self._read_status_optional()
        return OperatorSnapshot(
            runtime_running=pid is not None,
            runtime_pid=pid,
            capture_mode=self.current_capture_mode(),
            status=status,
        )

    def status(self) -> dict[str, object]:
        snap = self.snapshot()
        return {
            "runtime_running": snap.runtime_running,
            "runtime_pid": snap.runtime_pid,
            "capture_mode": snap.capture_mode,
            "capture_hz": self.current_capture_hz(),
            "status": dict(snap.status) if snap.status is not None else None,
        }

    def diagnostics(self) -> dict[str, object]:
        result = self.status()
        runtime_log = self._stored_path(self.runtime_log_file)
        command_log = self._stored_path(self.command_log_file)
        result["runtime_log"] = str(runtime_log) if runtime_log else None
        result["command_log"] = str(command_log) if command_log else None
        result["runtime_log_tail"] = self._tail(runtime_log, 20) if runtime_log else []
        result["command_log_tail"] = self._tail(command_log, 20) if command_log else []
        return result

    def live_runtime_status(self, *, max_age_ns: int = HOST_STATUS_MAX_AGE_NS) -> dict[str, object] | None:
        """Return only status proven to belong to a currently live resident runtime."""
        if not isinstance(max_age_ns, int) or isinstance(max_age_ns, bool) or max_age_ns <= 0:
            raise ValueError("max_age_ns must be a positive integer")
        if self._runtime_pid() is None:
            return None
        status = self._read_status_optional()
        if status is None or status.get("state") != "RUNNING":
            return None
        if not status_is_fresh(status, max_age_ns=max_age_ns):
            return None
        return status

    @contextmanager
    def operator_transition(self, *, deadline: float | None = None,
                            cancel_event: threading.Event | None = None):
        """Cross-process serialization for host/session state transitions only."""
        while not self._transition_thread_lock.acquire(timeout=0.05):
            self._check_budget(deadline, cancel_event)
        try:
            if self._transition_depth > 0:
                self._check_transition_budget()
                self._transition_depth += 1
                try:
                    yield
                finally:
                    self._transition_depth -= 1
                return

            self._check_budget(deadline, cancel_event)
            self._transition_deadline = deadline
            self._transition_cancel_event = cancel_event
            self.runtime_dir.mkdir(parents=True, exist_ok=True)
            stream = self.operator_lock_file.open("a+")
            self.operator_lock_file.chmod(0o600)
            try:
                while True:
                    self._check_transition_budget()
                    try:
                        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                        break
                    except BlockingIOError:
                        self._transition_sleep(0.05)
                self._transition_stream = stream
                self._transition_depth = 1
                try:
                    yield
                finally:
                    self._transition_depth = 0
                    self._transition_stream = None
                    fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
            finally:
                stream.close()
        finally:
            if self._transition_depth == 0:
                self._transition_deadline = None
                self._transition_cancel_event = None
            self._transition_thread_lock.release()

    @staticmethod
    def _check_budget(deadline, cancel_event) -> None:
        if cancel_event is not None and cancel_event.is_set():
            raise TimeoutError("operator transition cancelled")
        if deadline is not None and time.monotonic() >= deadline:
            raise TimeoutError("operator transition deadline reached")

    def _check_transition_budget(self) -> None:
        self._check_budget(getattr(self, "_transition_deadline", None),
                           getattr(self, "_transition_cancel_event", None))

    def _transition_sleep(self, seconds: float) -> None:
        self._check_transition_budget()
        deadline = getattr(self, "_transition_deadline", None)
        if deadline is not None:
            seconds = min(seconds, max(0.0, deadline - time.monotonic()))
        cancel = getattr(self, "_transition_cancel_event", None)
        if cancel is None:
            time.sleep(seconds)
        else:
            cancel.wait(seconds)
        self._check_transition_budget()

    @_serialized_operator_transition
    def runtime_start(
        self, capture_mode: str = DEFAULT_CAPTURE_MODE, capture_hz: int = DEFAULT_CAPTURE_HZ
    ) -> int:
        mode = self._validate_capture_mode(capture_mode)
        hz = self._validate_capture_hz(capture_hz)
        old = self._runtime_pid()
        if old is not None:
            self._emit("info", "runtime: existing instance -> STOP")
            self.runtime_stop()
            if self._runtime_owns_resources(old):
                raise OperatorError(f"old runtime still running (PID {old})")
            self._unlink(self.runtime_pid_file)
        else:
            self._stop_command_producers()

        self._unlink(self.command_file)
        baseline = self._read_status_optional()
        capture = self._new_capture_path()
        self._write_private_text(self.capture_path_file, str(capture))
        self._write_private_text(self.capture_mode_file, mode)
        self._write_private_text(self.capture_hz_file, str(hz))
        self._unlink(self.capture_used_file)
        self._unlink(self.movement_capture_file)

        runtime_log = self._new_temp_log("r2b4-runtime.")
        self._write_private_text(self.runtime_log_file, str(runtime_log))
        self._unlink(self.runtime_pid_file)

        with runtime_log.open("ab", buffering=0) as log:
            supervisor = subprocess.Popen(
                [
                    self.python,
                    "-m",
                    "v3.operator_cli",
                    "__runtime-session",
                    "--command-path", str(self.command_file),
                    "--status-path", str(self.status_file),
                    "--capture-path",
                    str(capture),
                    "--capture-mode",
                    mode,
                    "--capture-hz",
                    str(hz),
                ],
                cwd=self.root,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                close_fds=True,
            )

        pid: int | None = None
        # The existing host supervisor first prepares configured sensor edges.
        # Their cold startup is not the resident's readiness budget.
        try:
            for _ in range(700):
                pid = self._read_pid_file(self.runtime_pid_file)
                if pid is not None:
                    break
                if supervisor.poll() is not None:
                    break
                self._transition_sleep(0.05)
            self._transition_sleep(0.20)
        except BaseException:
            self._cancel_runtime_start(supervisor)
            raise

        if pid is None or not self._pid_matches(pid, ("v3_process_runtime.py",)):
            self._unlink(self.runtime_pid_file)
            diag = self.diagnostics()
            self._cancel_runtime_start(supervisor)
            error = _runtime_failure_error(diag, "runtime failed to start", baseline=baseline)
            try:
                self._emit("error", str(error), diag)
            except Exception:
                pass  # Passive diagnostics must not mask the startup failure.
            raise error

        # Record creation before readiness can fail. The host skill supervisor
        # can release its own failed startup without adopting a manual session.
        self._runtime_start_identity = (self._runtime_start_identity[0] + 1, pid)

        try:
            ready = self._wait_fresh_ready(pid, baseline, timeout=20.0)
        except BaseException:
            self._cancel_runtime_start(supervisor)
            raise
        if not ready:
            diag = self.diagnostics()
            try:
                self.runtime_stop()
            except Exception:
                pass
            error = _runtime_failure_error(diag, "runtime did not publish a fresh ready status", baseline=baseline)
            try:
                self._emit("error", str(error), diag)
            except Exception:
                pass
            raise error

        try:
            self._wait_runtime_dependencies(pid, supervisor)
        except BaseException:
            try:
                self.runtime_stop()
            finally:
                self._cancel_runtime_start(supervisor)
            raise

        self._emit("info", f"runtime: STARTED (PID {pid})")
        if mode == "alap":
            self._emit(
                "info", f"capture: ARMED (ALAP, native MCAP 8+2 bounded ring, {hz} Hz)"
            )
            self._emit("info", f"capture file: {self._display_path(capture)}")
        elif mode == "full":
            self._emit(
                "info", f"capture: RECORDING (FULL append-only, {hz} Hz until runtime shutdown)"
            )
            self._emit("info", f"capture file: {self._display_path(capture)}")
        else:
            self._emit("info", "capture: OFF (no native capture consumer/writer)")
        self._emit("info", f"runtime log: {runtime_log}")
        return pid

    def _cancel_runtime_start(self, supervisor):
        """A cancelled cold start must not outlive the requesting invocation."""
        try:
            if supervisor.poll() is None:
                supervisor.terminate()
                try:
                    supervisor.wait(timeout=45.0)
                except subprocess.TimeoutExpired:
                    # This unreaped Popen child created its own session here;
                    # a failed cold startup cannot retain a resident process.
                    if supervisor.poll() is None and os.getpgid(supervisor.pid) == supervisor.pid:
                        os.killpg(supervisor.pid, signal.SIGKILL)
                    supervisor.wait(timeout=5.0)
        except Exception as exc:
            try:
                self._emit("warning", f"runtime startup cleanup failed: {exc}")
            except Exception:
                pass

    @_serialized_operator_transition
    def ensure_runtime(
        self, capture_mode: str = DEFAULT_CAPTURE_MODE, capture_hz: int = DEFAULT_CAPTURE_HZ
    ) -> int:
        requested = self._validate_capture_mode(capture_mode)
        requested_hz = self._validate_capture_hz(capture_hz)
        pid = self._runtime_pid()
        if pid is not None:
            current = self.current_capture_mode() or DEFAULT_CAPTURE_MODE
            current_hz = self.current_capture_hz() or DEFAULT_CAPTURE_HZ
            if current == requested and current_hz == requested_hz:
                return pid
            self._emit("warning", f"capture remains {current}@{current_hz}Hz in the active runtime")
            return pid
        return self.runtime_start(requested, requested_hz)

    @contextmanager
    def finite_motion_transaction(
        self,
        *,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        deadline: float | None = None,
        cancel_event: threading.Event | None = None,
    ):
        # Serialize finite-motion world-state capture and command admission.
        #
        # Safety-critical ordering:
        # runtime/capture stabilization -> STOP/IDLE -> fresh readiness
        # -> caller pose snapshot/target construction -> prepared NAVIGATE.
        requested = self._validate_capture_mode(capture_mode)
        hz = self._validate_capture_hz(capture_hz)
        with self.operator_transition(deadline=deadline, cancel_event=cancel_event):
            self.ensure_runtime(requested, hz)
            self.stop()

            mode = self.current_capture_mode() or DEFAULT_CAPTURE_MODE
            if mode == "alap" and capture:
                # A used diagnostic slot never replaces the device owners.
                self._ensure_fresh_capture_slot()
                self._wait_ready()
            else:
                self._unlink(self.movement_capture_file)

            pid = self._runtime_pid()
            actual_mode = self.current_capture_mode() or DEFAULT_CAPTURE_MODE
            actual_hz = self.current_capture_hz() or DEFAULT_CAPTURE_HZ
            if pid is None:
                raise OperatorError("runtime disappeared while preparing finite motion")
            self._check_transition_budget()
            yield MotionPreparation(
                runtime_pid=pid,
                capture_mode=actual_mode,
                capture_hz=actual_hz,
                capture=bool(capture),
            )

    def _preempt_motion_once(self) -> Exception | None:
        error: Exception | None = None
        try:
            self._publish_stop()
        except Exception:
            # An active producer may contend with this early STOP. Successful
            # producer revocation and the final STOP complete the operation.
            pass
        try:
            self._stop_command_producers()
        except Exception as exc:
            error = exc
        # Cleanup must not retain motion authority, even if an earlier producer
        # was already unwinding when the first STOP replaced its publication.
        try:
            self._publish_stop()
        except Exception as exc:
            if error is None:
                error = exc
        return error

    def stop(self, *, wait_idle: bool = True) -> None:
        # Request STOP before waiting for the orchestration lock, then repeat it
        # under the lock so a concurrent ACTIVE transition cannot slip behind it.
        producer_error = self._preempt_motion_once()
        with self.operator_transition():
            if producer_error is None:
                producer_error = self._preempt_motion_once()
            try:
                self._trigger_movement_capture_if_needed()
            except Exception as exc:
                self._emit("warning", f"movement capture trigger failed: {exc}")
            finally:
                self._unlink(self.movement_capture_file)

            if producer_error is not None:
                self._emit("warning", "STOP could not be completed cleanly; requesting runtime shutdown")
                self._runtime_kill()
                raise OperatorError(str(producer_error))

            if wait_idle and self._runtime_pid() is not None:
                self.wait_idle()

    def runtime_stop(self) -> None:
        # Shutdown must request canonical STOP before waiting for a concurrent
        # startup/command admission. Keep the repeated STOP and shutdown in one
        # transition so no ACTIVE admission fits between them.
        try:
            self._publish_stop()
        except Exception:
            self._runtime_kill()
        with self.operator_transition():
            self._runtime_stop_locked()

    def _runtime_stop_locked(self) -> None:
        try:
            self.stop(wait_idle=False)
        except Exception:
            self._runtime_kill()

        pid = self._runtime_pid()
        if pid is None:
            self._emit("info", "runtime: already STOPPED")
            return

        # The resident inherits the existing host supervisor's process group.
        # Wait for that verified host to release its owned compute edges too.
        try:
            session_pid = os.getpgid(pid)
        except ProcessLookupError:
            session_pid = None
        if session_pid is not None and not self._pid_matches(
                session_pid, ("v3.operator_cli", "__runtime-session")):
            session_pid = None

        mode = self.current_capture_mode()
        if mode == "alap":
            if not self._capture_used():
                try:
                    self._trigger_current_capture("runtime-shutdown")
                except Exception as exc:
                    self._emit("warning", f"capture trigger failed during shutdown: {exc}")

        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            released = not self._runtime_owns_resources(pid)
            exited = not self._pid_matches(pid, ("v3_process_runtime.py",))
            if released or exited:
                if self._read_pid_file(self.runtime_pid_file) == pid:
                    self._unlink(self.runtime_pid_file)
                # A verified release already includes dependency cleanup. Legacy
                # or exceptional exits still wait for their supervisor to do it.
                if exited and session_pid is not None and not self._wait_gone(session_pid, timeout=25.0):
                    raise OperatorError("runtime supervisor did not release its dependencies")
                self._emit("info", f"runtime: STOPPED (PID {pid})")
                self._emit("info", "capture: finalization continues independently")
                return
            self._transition_sleep(0.05)
        raise OperatorError(f"runtime did not exit after shutdown (PID {pid})")

    def shutdown(self) -> None:
        self.runtime_stop()

    def panic(self) -> None:
        self.runtime_stop()

    # ------------------------------------------------------------------
    # Public API: motion
    # ------------------------------------------------------------------

    def forward(
        self,
        speed_mps: float = 0.15,
        *,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        speed = self._positive_speed(speed_mps)
        return self.start_teleop(
            v_mps=speed, omega_rad_s=0.0, max_v_mps=speed, max_omega_rad_s=0.60,
            label=f"forward {speed:g} m/s", capture=capture, capture_mode=capture_mode, capture_hz=capture_hz,
            session_owner_pid=session_owner_pid, session_watchdog_s=session_watchdog_s,
        )

    def backward(
        self,
        speed_mps: float = 0.15,
        *,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        speed = self._positive_speed(speed_mps)
        return self.start_teleop(
            v_mps=-speed, omega_rad_s=0.0, max_v_mps=speed, max_omega_rad_s=0.60,
            label=f"backward {speed:g} m/s", capture=capture, capture_mode=capture_mode, capture_hz=capture_hz,
            session_owner_pid=session_owner_pid, session_watchdog_s=session_watchdog_s,
        )

    def start_teleop(
        self,
        *,
        v_mps: float,
        omega_rad_s: float,
        max_v_mps: float = 0.50,
        max_omega_rad_s: float = 1.20,
        label: str = "teleop",
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        v = self._finite(v_mps, "v_mps")
        omega = self._finite(omega_rad_s, "omega_rad_s")
        max_v = self._finite(max_v_mps, "max_v_mps")
        max_omega = self._finite(max_omega_rad_s, "max_omega_rad_s")
        if abs(v) > 0.50:
            raise OperatorError("v_mps must stay within [-0.50, 0.50]")
        if abs(omega) > 1.20:
            raise OperatorError("omega_rad_s must stay within [-1.20, 1.20]")
        if max_v <= 0 or max_v > 0.50 or abs(v) > max_v + 1e-12:
            raise OperatorError("max_v_mps must be >0, <=0.50 and >= abs(v_mps)")
        if max_omega <= 0 or max_omega > 1.20 or abs(omega) > max_omega + 1e-12:
            raise OperatorError("max_omega_rad_s must be >0, <=1.20 and >= abs(omega_rad_s)")
        if abs(v) <= 1e-12 and abs(omega) <= 1e-12:
            raise OperatorError("zero TELEOP target is STOP; use stop()")

        command_id = f"operator-teleop-{time.time_ns()}-{os.getpid()}"
        args = [
            self.python, "-m", "v3.control_cli", "teleop", "--command-id", command_id,
            "--v-mps", str(v), "--omega-rad-s", str(omega),
            "--max-v-mps", str(max_v), "--max-omega-rad-s", str(max_omega),
        ]
        pid, mode = self._start_motion(
            label, capture, capture_mode, args,
            capture_hz=capture_hz, session_owner_pid=session_owner_pid,
            session_watchdog_s=session_watchdog_s,
        )
        return MotionHandle(pid=pid, label=label, command_id=command_id, capture_mode=mode)

    def navigate(
        self, *, x_m: float, y_m: float, yaw_rad: float | None = None,
        frame_id: str = "R2B4_BOOT_ROBOT_MAP",
        max_v_mps: float = 0.20, max_omega_rad_s: float = 0.60,
        goal_tolerance_m: float | None = None, yaw_tolerance_rad: float | None = None,
        capture: bool = True, capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
        preparation: MotionPreparation | None = None,
    ) -> MotionHandle:
        if frame_id not in ("R2B4_BOOT_ROBOT_MAP", "R2B4_ODOM_LOCAL"):
            raise OperatorError("unsupported navigation frame")
        x = self._finite(x_m, "x_m")
        y = self._finite(y_m, "y_m")
        yaw = None if yaw_rad is None else self._finite(yaw_rad, "yaw_rad")
        max_v = self._finite(max_v_mps, "max_v_mps")
        max_omega = self._finite(max_omega_rad_s, "max_omega_rad_s")
        if not 0.0 < max_v <= 0.50 or not 0.0 < max_omega <= 1.20:
            raise OperatorError("navigation speed limits must be >0, v<=0.50, omega<=1.20")
        command_id = f"operator-navigate-{time.time_ns()}-{os.getpid()}"
        args = [
            self.python, "-m", "v3.control_cli", "navigate", "--command-id", command_id,
            # Bind numeric values to their options: argparse otherwise treats
            # negative scientific notation (e.g. a near-zero HOME origin) as
            # another option and exits before publishing the mission.
            f"--x-m={x}", f"--y-m={y}", "--frame-id", frame_id,
            f"--max-v-mps={max_v}", f"--max-omega-rad-s={max_omega}",
        ]
        if yaw is not None:
            args += [f"--yaw-rad={yaw}"]
        for name, value in (("goal_tolerance_m", goal_tolerance_m), ("yaw_tolerance_rad", yaw_tolerance_rad)):
            if value is not None:
                tolerance = self._finite(value, name)
                if tolerance < 0.0:
                    raise OperatorError(f"{name} must be nonnegative")
                args += ["--" + name.replace("_", "-") + "=" + str(tolerance)]
        pid, mode = self._start_motion(
            "navigate", capture, capture_mode, args, require_real_motion=False,
            navigate_command_id=command_id, capture_hz=capture_hz,
            session_owner_pid=session_owner_pid, session_watchdog_s=session_watchdog_s,
            preparation=preparation,
        )
        return MotionHandle(pid=pid, label="navigate", command_id=command_id, capture_mode=mode)

    def wheels(
        self,
        left_mps: float,
        right_mps: float,
        *,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        v, omega, max_v, max_omega, track = self.wheel_targets_to_twist(left_mps, right_mps)
        self._emit("info", f"wheel target: left={left_mps:g} m/s, right={right_mps:g} m/s")
        self._emit("info", f"canonical target: v={v:g} m/s, omega={omega:g} rad/s (track={track:g} m)")
        return self.start_teleop(
            v_mps=v, omega_rad_s=omega, max_v_mps=max_v, max_omega_rad_s=max_omega,
            label=f"wheels L={left_mps:g} R={right_mps:g} m/s", capture=capture,
            capture_mode=capture_mode, capture_hz=capture_hz,
            session_owner_pid=session_owner_pid,
            session_watchdog_s=session_watchdog_s,
        )

    def roomcruise(
        self,
        *,
        max_v_mps: float | None = None,
        max_omega_rad_s: float | None = None,
        explore_preferences: ExplorePreferences | None = None,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        from r2b4_orchestration.config import ConfigResolver
        resolved = ConfigResolver.for_project(self.root).resolve()
        profile = resolved.roomcruise
        max_v = profile.max_v_mps if max_v_mps is None else self._finite(max_v_mps, "max_v_mps")
        max_omega = profile.max_omega_rad_s if max_omega_rad_s is None else self._finite(max_omega_rad_s, "max_omega_rad_s")
        ingress = resolved.edges.command_ingress
        if not 0 < max_v <= ingress.maximum_linear_speed_mps or not 0 < max_omega <= ingress.maximum_angular_speed_rad_s:
            raise OperatorError("RoomCruise envelope exceeds configured ingress acceptance limits")
        preferences = profile.preferences if explore_preferences is None else explore_preferences
        if not isinstance(preferences, ExplorePreferences):
            raise TypeError("explore_preferences must be ExplorePreferences")
        command_id = f"operator-roomcruise-{time.time_ns()}-{os.getpid()}"
        args = [self.python, "-m", "v3.control_cli", "explore", "--command-id", command_id,
                "--max-v-mps", str(max_v), "--max-omega-rad-s", str(max_omega)]
        for field in preferences.as_fields():
            args.extend(["--" + field.key.replace("_", "-"), str(field.value)])
        pid, mode = self._start_motion(
            "roomcruise", capture, capture_mode, args,
            mission_command_id=command_id, mission_mode="EXPLORE",
            capture_hz=capture_hz, session_owner_pid=session_owner_pid,
            session_watchdog_s=session_watchdog_s,
        )
        return MotionHandle(pid=pid, label="roomcruise", command_id=command_id, capture_mode=mode)

    def faceperson(
        self,
        *,
        max_omega_rad_s: float = 0.50,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        max_omega = self._finite(max_omega_rad_s, "max_omega_rad_s")
        if max_omega <= 0.0 or max_omega > 1.20:
            raise OperatorError("max_omega_rad_s must be >0 and <=1.20")
        command_id = f"operator-faceperson-{time.time_ns()}-{os.getpid()}"
        args = [
            self.python, "-m", "v3.control_cli", "faceperson", "--command-id", command_id,
            "--max-omega-rad-s", str(max_omega),
        ]
        pid, mode = self._start_motion(
            "faceperson", capture, capture_mode, args, require_real_motion=False,
            capture_hz=capture_hz, session_owner_pid=session_owner_pid,
            session_watchdog_s=session_watchdog_s,
        )
        return MotionHandle(pid=pid, label="faceperson", command_id=command_id, capture_mode=mode)

    def followperson(
        self,
        *,
        max_v_mps: float | None = None,
        max_omega_rad_s: float | None = None,
        target_track_id: str | None = None,
        capture: bool = True,
        capture_mode: str = DEFAULT_CAPTURE_MODE,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> MotionHandle:
        from r2b4_orchestration.config import ConfigResolver
        resolved = ConfigResolver.for_project(self.root).resolve()
        profile = resolved.followperson
        max_v = profile.max_v_mps if max_v_mps is None else self._finite(max_v_mps, "max_v_mps")
        max_omega = profile.max_omega_rad_s if max_omega_rad_s is None else self._finite(max_omega_rad_s, "max_omega_rad_s")
        ingress = resolved.edges.command_ingress
        if not 0 < max_v <= ingress.maximum_linear_speed_mps or not 0 < max_omega <= ingress.maximum_angular_speed_rad_s:
            raise OperatorError("FollowPerson envelope exceeds configured ingress acceptance limits")
        command_id = f"operator-followperson-{time.time_ns()}-{os.getpid()}"
        args = [
            self.python, "-m", "v3.control_cli", "followperson", "--command-id", command_id,
            "--max-v-mps", str(max_v), "--max-omega-rad-s", str(max_omega),
        ]
        if target_track_id is not None:
            from v3.contracts.base import require_token
            require_token(target_track_id, "target_track_id")
            if not target_track_id.startswith("person-") or len(target_track_id) > 256:
                raise OperatorError("invalid bound person track")
            args.extend(["--target-track-id", target_track_id])
        pid, mode = self._start_motion(
            "followperson", capture, capture_mode, args, require_real_motion=False,
            mission_command_id=command_id, mission_mode="FOLLOW_PERSON",
            capture_hz=capture_hz, session_owner_pid=session_owner_pid,
            session_watchdog_s=session_watchdog_s,
        )
        return MotionHandle(pid=pid, label="followperson", command_id=command_id, capture_mode=mode)

    def wheel_targets_to_twist(
        self,
        left_mps: float,
        right_mps: float,
    ) -> tuple[float, float, float, float, float]:
        left = self._finite(left_mps, "left_mps")
        right = self._finite(right_mps, "right_mps")
        if abs(left) > 0.50 or abs(right) > 0.50:
            raise OperatorError("each wheel speed must stay within [-0.50, 0.50] m/s")
        if abs(left) <= 1e-12 and abs(right) <= 1e-12:
            raise OperatorError("both wheel targets are zero; use stop()")
        try:
            physics = json.loads(self.physics_file.read_text(encoding="utf-8"))
            track = float(physics["nyomtav_szelesseg_m"])
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            raise OperatorError(f"cannot read valid track width from {self.physics_file}: {exc}") from exc
        if not math.isfinite(track) or track <= 0:
            raise OperatorError("nyomtav_szelesseg_m must be finite and positive")
        v = 0.5 * (left + right)
        omega = (right - left) / track
        if abs(v) > 0.50 + 1e-12:
            raise OperatorError(f"wheel pair requires v={v:.6f} m/s above resident limit")
        if abs(omega) > 1.20 + 1e-12:
            raise OperatorError(f"wheel pair requires omega={omega:.6f} rad/s above resident limit")
        max_v = max(abs(v), 1e-6)
        max_omega = min(1.20, abs(omega) + 0.60)
        return v, omega, max_v, max_omega, track

    # ------------------------------------------------------------------
    # Public API: capture
    # ------------------------------------------------------------------

    def current_capture_mode(self) -> str | None:
        try:
            value = self.capture_mode_file.read_text(encoding="utf-8").strip()
        except OSError:
            value = ""
        if value in CAPTURE_MODES:
            return value
        if self._runtime_pid() is not None:
            return DEFAULT_CAPTURE_MODE
        return None

    def current_capture_hz(self) -> int | None:
        try:
            raw = self.capture_hz_file.read_text(encoding="utf-8").strip()
            return self._validate_capture_hz(raw)
        except (OSError, OperatorError, ValueError):
            if self._runtime_pid() is not None:
                return DEFAULT_CAPTURE_HZ
            return None

    def current_capture_path(self) -> Path | None:
        try:
            raw = self.capture_path_file.read_text(encoding="utf-8").strip()
        except OSError:
            return None
        return Path(raw) if raw else None

    @_serialized_operator_transition
    def capture_start(
        self, capture_mode: str | None = None, capture_hz: int | None = None
    ) -> Path | None:
        if capture_mode is None:
            mode = self.current_capture_mode() if self._runtime_pid() is not None else DEFAULT_CAPTURE_MODE
        else:
            mode = self._validate_capture_mode(capture_mode)
        hz = (
            self.current_capture_hz() if capture_hz is None and self._runtime_pid() is not None
            else DEFAULT_CAPTURE_HZ if capture_hz is None
            else self._validate_capture_hz(capture_hz)
        )
        assert mode is not None and hz is not None
        self.ensure_runtime(mode, hz)
        if mode == "alap":
            self._ensure_fresh_capture_slot()
            self._trigger_current_capture("manual")
        elif mode == "full":
            self._emit("info", "capture: FULL already recording")
        else:
            raise OperatorError("capture is OFF (nincs)")
        return self.current_capture_path()

    @_serialized_operator_transition
    def capture_stop(self) -> dict[str, object]:
        path = self.current_capture_path()
        mode = self.current_capture_mode()
        hz = self.current_capture_hz()
        if path is None:
            raise OperatorError("capture is not armed")
        if mode == "nincs":
            return {"state": "OFF", "mode": mode, "hz": hz, "path": str(path)}
        if mode == "full":
            self._emit("info", "capture: FULL remains continuous until runtime stop/shutdown")
            return {"state": "RECORDING", "mode": mode, "hz": hz, "path": str(path)}

        if self.movement_capture_file.exists() and not self.capture_used_file.exists() and not path.exists():
            self._trigger_current_capture("capture-stop")
        if not self.capture_used_file.exists() and not path.exists():
            return {"state": "ARMED", "mode": mode, "hz": hz, "path": str(path)}
        for _ in range(70):
            if self._capture_ready(path):
                break
            self._transition_sleep(0.05)
        return self.capture_status()

    def capture_status(self) -> dict[str, object]:
        path = self.current_capture_path()
        mode = self.current_capture_mode()
        hz = self.current_capture_hz()
        if mode == "nincs":
            return {"state": "OFF", "mode": mode, "hz": hz, "path": str(path) if path else None}
        if path is None:
            return {"state": "NOT_ARMED", "mode": mode, "hz": hz, "path": None}
        if path.is_file():
            integrity_error = None
            try:
                final = self._verified_capture_final(path)
                complete = True
            except (OSError, ValueError, McapReadError) as exc:
                final = {}
                complete = False
                integrity_error = str(exc)[:512]
                # A finalized FAIL is evidence of an incomplete capture, not a
                # recording that is still in progress. Preserve its native claim.
                try:
                    reader = McapReader(path)
                    if reader.inspect(verify_chunks=True).valid:
                        for _, row in reader.iter_json_messages(topics=["/r2b4/event"]):
                            if isinstance(row, Mapping) and row.get("event_type") == "capture_finalized":
                                final = row
                except (OSError, ValueError, McapReadError):
                    pass
            integrity = final.get("integrity", {})
            integrity = integrity if isinstance(integrity, Mapping) else {}
            return {
                "state": "FINALIZED" if complete else "FINALIZED_INCOMPLETE" if final else "RECORDING_OR_FINALIZING",
                "mode": mode,
                "hz": hz,
                "path": str(path),
                "status": final.get("status"),
                "ticks": final.get("captured_tick_count"),
                "trigger": final.get("trigger_reason"),
                "complete": complete,
                "integrity_error": integrity_error,
                "raw_evidence_complete": integrity.get("raw_evidence_complete", False),
                "sample_complete": integrity.get("sample_complete", False),
                "raw_evidence_requested": integrity.get("raw_evidence_requested", False),
                "navigation_map_requested": integrity.get("navigation_map_requested", False),
                "navigation_map_complete": integrity.get("navigation_map_complete", False),
                "navigation_map_integrity_reasons": integrity.get("navigation_map_integrity_reasons", []),
                "local_costmap_requested": integrity.get("local_costmap_requested", False),
                "local_costmap_snapshot_count": integrity.get("local_costmap_snapshot_count", 0),
                "local_costmap_available_count": integrity.get("local_costmap_available_count", 0),
                "replay_core_complete": integrity.get("replay_complete", False),
                "integrity_warnings": integrity.get("integrity_warnings", []),
                "integrity_reasons": integrity.get("replay_integrity_reasons", []),
            }
        if mode == "full":
            state = "RECORDING"
        elif self.capture_used_file.exists():
            state = "TRIGGERED_OR_FINALIZING"
        elif self.movement_capture_file.exists():
            state = "ARMED_FOR_MOVEMENT"
        else:
            state = "ARMED"
        return {"state": state, "mode": mode, "hz": hz, "path": str(path)}

    # ------------------------------------------------------------------
    # Public API: integrated physical test sequence
    # ------------------------------------------------------------------

    def run_proba(
        self, *, capture_mode: str = DEFAULT_CAPTURE_MODE, capture_hz: int = DEFAULT_CAPTURE_HZ
    ) -> None:
        mode = self._validate_capture_mode(capture_mode)
        hz = self._validate_capture_hz(capture_hz)
        with self.operator_transition():
            self.ensure_runtime(mode, hz)
            self.stop()
            if mode == "alap":
                self._ensure_fresh_capture_slot()
                self._write_private_text(self.movement_capture_file, "movement")
            else:
                self._unlink(self.movement_capture_file)
            # The existing sequence marker also identifies this invocation. STOP
            # revokes it for every caller (launcher, interface, embedded host).
            sequence_owner = f"{os.getpid()}\n{time.monotonic_ns()}"
            self._write_private_text(self.sequence_pid_file, sequence_owner)

        try:
            track = self._track_width()
            arc_v = 0.15
            arc_omega = arc_v / 1.0
            pivot_omega = min(0.4, 0.20 / track)
            phases = (
                (1, "előre, 5 s, 0.15 m/s", 0.15, 0.0, 0.0),
                (2, "hátra, 5 s, 0.15 m/s", -0.15, 0.0, 0.0),
                (3, "jobbra előre, 5 s, R=1.0 m", arc_v, -arc_omega, 0.0),
                (4, "jobbra hátra, 5 s, R=1.0 m", -arc_v, arc_omega, 0.0),
                (5, "balra előre, 5 s, R=1.0 m", arc_v, arc_omega, 0.0),
                (6, "balra hátra, 5 s, R=1.0 m", -arc_v, -arc_omega, 0.0),
                (7, "helyben jobbra 90°", 0.0, -0.4, -math.pi / 2),
                (8, "helyben balra 90°", 0.0, 0.4, math.pi / 2),
                (9, "jobbra 180°, jobb kerék célja 0", pivot_omega * track / 2, -pivot_omega, -math.pi),
                (10, "balra 180°, jobb kerék célja 0", -pivot_omega * track / 2, pivot_omega, math.pi),
            )
            for index, label, v, omega, angle in phases:
                self._run_proba_phase(index, label, v, omega, angle, sequence_owner=sequence_owner)
                self._proba_idle(5.0 if index < 10 else 0.0)
            self._emit("info", "proba: kész, IDLE")
        except KeyboardInterrupt:
            self._emit("warning", "proba: megszakítva")
            raise
        finally:
            with self.operator_transition():
                # A revoked/older sequence must not stop a newer owner's command.
                if self._proba_owner() == sequence_owner:
                    self.stop(wait_idle=False)

    # ------------------------------------------------------------------
    # Internal worker API used by operator_cli.  Not a motor bypass.
    # ------------------------------------------------------------------

    def run_runtime_session(
        self, capture: Path, mode: str, capture_hz: int = DEFAULT_CAPTURE_HZ
    ) -> int:
        mode = self._validate_capture_mode(mode)
        hz = self._validate_capture_hz(capture_hz)
        capture = Path(capture).resolve()
        command = [self.python, "v3_process_runtime.py", "--approval", "native-resident-v3",
                   "--command-path", str(self.command_file), "--status-path", str(self.status_file)]
        if mode != "nincs":
            command += ["--capture-hz", str(hz)]
        if mode == "alap":
            command += [
                "--capture-path", self._display_path(capture),
                "--capture-mode", "triggered",
                "--capture-pre-event-ns", "8000000000",
                "--capture-post-event-ns", "2000000000",
                "--capture-max-ticks", "768",
                "--capture-max-raw-scans", "128",
            ]
        elif mode == "full":
            command += [
                "--capture-path", self._display_path(capture),
                "--capture-mode", "append_only",
            ]

        proc = None
        resident_start = None
        stopped = False
        started = []
        dependencies_released = False
        release_read, release_write = os.pipe2(os.O_CLOEXEC | os.O_NONBLOCK)
        command += ["--release-fd", str(release_write)]
        old_handlers: dict[int, object] = {}

        def forward_signal(signum: int, _frame: object) -> None:
            nonlocal stopped
            stopped = True
            if proc is not None and proc.poll() is None:
                try:
                    proc.send_signal(signum)
                except ProcessLookupError:
                    pass

        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.getsignal(sig)
            signal.signal(sig, forward_signal)
        try:
            dependencies = self._runtime_dependencies()
            # SLAM consumes the resident's exported scans. Navigation is
            # acquired separately when a navigation capability is requested.
            for name, service in dependencies:
                if name == "slam":
                    self._start_runtime_dependency(name, service, started)
            if stopped:
                return 130
            baseline = self._read_status_optional()
            proc = subprocess.Popen(command, cwd=self.root, pass_fds=(release_write,))
            os.close(release_write)
            release_write = None
            from tools.ros_service_demand import _process_start
            resident_start = _process_start(proc.pid)
            self._write_private_text(self.runtime_pid_file, str(proc.pid))
            while proc.poll() is None:
                readable, _, _ = select.select([release_read], [], [], .05)
                if not readable:
                    continue
                message = os.read(release_read, 1)
                if message != b"R":
                    break  # EOF or malformed acknowledgement: wait for exit.
                self._release_runtime_dependencies(proc.pid, resident_start, started)
                dependencies_released = True
                from r2b4_orchestration.runtime_release import acknowledge
                acknowledge(self.root, proc.pid, resident_start)
                break
            # No production transition waits for this passive artifact drain.
            rc = proc.wait()
        finally:
            # Resident shutdown closes the only motor owner before compute
            # dependencies are released. Never adopt a manually started edge.
            try:
                if proc is not None and proc.poll() is None:
                    from v3.process_sidecars import observation_shutdown_budget_s
                    proc.terminate()
                    try:
                        proc.wait(timeout=10 + observation_shutdown_budget_s(capture_enabled=mode != "nincs"))
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(timeout=5)
            finally:
                try:
                    if not dependencies_released:
                        self._release_runtime_dependencies(
                            None if proc is None else proc.pid, resident_start, started)
                finally:
                    os.close(release_read)
                    if release_write is not None:
                        os.close(release_write)
                    for sig, handler in old_handlers.items():
                        signal.signal(sig, handler)

        if capture.is_file():
            self._emit("info", f"capture: finalized -> {self._display_path(capture)}")
        else:
            self._emit("info", "capture: no finalized MCAP for this runtime session")
        return rc

    def _release_runtime_dependencies(self, pid, resident_start, started):
        if pid is not None and resident_start is not None:
            from tools import nav2_planner
            for service in ("navigation", "following"):
                nav2_planner.release_consumer(self.root, pid, resident_start,
                    **({"service": "following"} if service == "following" else {}))
        while started:
            name, service, lease = started[-1]
            service.release(self.root, lease)
            started.pop()

    def _runtime_dependencies(self):
        """Configured host compute edges; production layers do not call this."""
        from r2b4_orchestration.config import ConfigResolver
        from tools import slam_toolbox

        resolved = ConfigResolver.for_project(self.root).resolve()
        dependencies = []
        if resolved.lidar.global_backend == "slam_toolbox":
            dependencies.append(("slam", slam_toolbox))
        return dependencies

    @_serialized_operator_transition
    def prepare_navigation(self, *, following=False):
        """Activate Nav2 for a real navigation consumer, independently of V3 boot."""
        from tools import nav2_planner
        from tools.ros_service_demand import _process_start
        from r2b4_orchestration.config import ConfigResolver
        navigation = ConfigResolver.for_project(self.root).resolve().runtime.composition.live_control.control.navigation
        if not (navigation.full_nav2_enabled or navigation.global_planner_enabled):
            return
        pid = self._runtime_pid()
        if pid is None:
            raise OperatorError("navigation requires a live motion input owner")
        process_start = _process_start(pid)
        if process_start is None:
            raise OperatorError("motion input owner identity unavailable")
        # The resident consumes guidance after this admission and owns demand
        # until its input ports close. Its supervisor releases by PID/start.
        nav2_planner.acquire(self.root, consumer_pid=pid, consumer_process_start=process_start,
                            **({"service": "following"} if following else {}))

    @_serialized_operator_transition
    def release_navigation(self, *, following=False):
        """Release this stopped resident's ROS demand, preserving other owners."""
        from tools import nav2_planner
        from tools.ros_service_demand import _process_start
        status = self.live_runtime_status()
        if (status is None or (status.get("mission") or {}).get("mode") != "STOP"
                or status.get("enabled") is not False
                or status.get("left_output") != 0 or status.get("right_output") != 0):
            raise OperatorError("navigation release requires an observed stationary STOP")
        pid = self._runtime_pid()
        start = None if pid is None else _process_start(pid)
        if start is None:
            raise OperatorError("motion input owner identity unavailable")
        return nav2_planner.release_consumer(self.root, pid, start,
            service="following" if following else "navigation")

    def _start_runtime_dependency(self, name, service, started):
        lease = service.acquire(self.root)
        started.append((name, service, lease))
        result = lease["state"]
        if (result.get("running") is not True or result.get("state") != "RUNNING"
                or name == "nav2" and result.get("ready") is not True):
            raise OperatorError(f"{name} did not become ready", reason_code="DEPENDENCY_NOT_READY")

    def _wait_runtime_dependencies(self, runtime_pid, supervisor):
        dependencies = self._runtime_dependencies()
        deadline = time.monotonic() + 35.0
        while True:
            pending = []
            for name, service in dependencies:
                state = service.status(self.root)
                if (state.get("running") is not True or state.get("state") != "RUNNING"
                        or name == "nav2" and state.get("ready") is not True):
                    pending.append(name)
            if not pending:
                return
            if (supervisor.poll() is not None
                    or not self._pid_matches(runtime_pid, ("v3_process_runtime.py",))
                    or time.monotonic() >= deadline):
                raise OperatorError("runtime dependencies unavailable: " + ", ".join(pending),
                                    reason_code="DEPENDENCY_NOT_READY")
            self._transition_sleep(.1)

    # ------------------------------------------------------------------
    # Internal motion/session helpers
    # ------------------------------------------------------------------

    @_serialized_operator_transition
    def _start_motion(
        self,
        label: str,
        capture: bool,
        capture_mode: str,
        command: list[str],
        *,
        capture_hz: int = DEFAULT_CAPTURE_HZ,
        require_real_motion: bool = True,
        navigate_command_id: str | None = None,
        mission_command_id: str | None = None,
        mission_mode: str | None = None,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
        preparation: MotionPreparation | None = None,
    ) -> tuple[int, str]:
        requested = self._validate_capture_mode(capture_mode)
        hz = self._validate_capture_hz(capture_hz)

        if preparation is None:
            self.ensure_runtime(requested, hz)
            self.stop()
            mode = self.current_capture_mode() or DEFAULT_CAPTURE_MODE
            if mode == "alap" and capture:
                self._ensure_fresh_capture_slot()
                self._wait_ready()
                self._write_private_text(self.movement_capture_file, "movement")
            else:
                self._unlink(self.movement_capture_file)
        else:
            if not isinstance(preparation, MotionPreparation):
                raise OperatorError("invalid finite-motion preparation token")
            if preparation.capture != bool(capture):
                raise OperatorError("prepared capture policy does not match motion request")
            pid = self._runtime_pid()
            mode = self.current_capture_mode() or DEFAULT_CAPTURE_MODE
            current_hz = self.current_capture_hz() or DEFAULT_CAPTURE_HZ
            if pid != preparation.runtime_pid:
                raise OperatorError("prepared runtime session changed before motion admission")
            # Stabilization/STOP already happened inside finite_motion_transaction.
            # Do not restart or preempt again after the target was derived.
            if mode == "alap" and capture:
                self._write_private_text(self.movement_capture_file, "movement")
            else:
                self._unlink(self.movement_capture_file)

        if navigate_command_id is not None or mission_mode in ("EXPLORE", "FOLLOW_PERSON"):
            self.prepare_navigation(**({"following": True} if mission_mode == "FOLLOW_PERSON" else {}))
        status = self._read_status_optional()
        baseline = self._tick(status) if status else -1
        try:
            self._check_transition_budget()
            acknowledgement_deadline = (None if session_watchdog_s is None else
                time.monotonic()+session_watchdog_s)
            if session_owner_pid is None and session_watchdog_s is None:
                pid = self._spawn_control_process(command)
            else:
                pid = self._spawn_control_process(
                    command, session_owner_pid=session_owner_pid,
                    session_watchdog_s=session_watchdog_s,
                )
            if navigate_command_id is not None:
                accepted = self._wait_allow(
                    pid, baseline, label, require_real_motion=False,
                    navigate_command_id=navigate_command_id,
                )
            elif mission_command_id is not None:
                accepted = self._wait_allow(
                    pid, baseline, label, require_real_motion=False,
                    mission_command_id=mission_command_id, mission_mode=mission_mode,
                )
            elif require_real_motion:
                motion_id = command[command.index('--command-id')+1] if '--command-id' in command else None
                accepted = self._wait_allow(pid, baseline, label,
                    motion_command_id=motion_id,
                    acknowledgement_deadline=acknowledgement_deadline)
            else:
                accepted = self._wait_allow(pid, baseline, label, require_real_motion=False)
            if not accepted:
                raise OperatorError(f"{label} was not acknowledged by the runtime")
        except BaseException:
            self.stop(wait_idle=False)
            raise

        self._emit("info", f"{label}: STARTED")
        if navigate_command_id is not None:
            self._emit("info", "command: NAVIGATE mission acknowledged")
        elif mission_command_id is not None:
            self._emit("info", f"command: {mission_mode} mission acknowledged")
        elif require_real_motion:
            self._emit("info", "motor: ALLOW confirmed")
        else:
            self._emit("info", "command: ACTIVE/ALLOW confirmed (zero motion is valid)")
        if mode == "alap":
            if capture:
                path = self.current_capture_path()
                self._emit(
                    "info",
                    f"capture: ALAP {hz} Hz armed for STOP/FAULT -> "
                    f"{self._display_path(path) if path else '-'}",
                )
            else:
                self._emit("info", "capture: movement trigger skipped by nocapture")
        elif mode == "full":
            self._emit("info", f"capture: FULL continuous recording @ {hz} Hz")
        else:
            self._emit("info", "capture: OFF")
        return pid, mode

    def _spawn_control_process(
        self,
        command: list[str],
        *,
        session_owner_pid: int | None = None,
        session_watchdog_s: float | None = None,
    ) -> int:
        prepared = list(command)
        cli_options: list[str] = ["--command-path", str(self.command_file),
                                  "--status-path", str(self.status_file)]
        if session_owner_pid is not None:
            if not isinstance(session_owner_pid, int) or isinstance(session_owner_pid, bool) or session_owner_pid <= 0:
                raise OperatorError("session_owner_pid must be a positive integer")
            cli_options += ["--owner-pid", str(session_owner_pid)]
        if session_watchdog_s is not None:
            watchdog = self._finite(session_watchdog_s, "session_watchdog_s")
            if watchdog <= 0.0:
                raise OperatorError("session_watchdog_s must be > 0")
            cli_options += ["--max-runtime-s", str(watchdog)]
        if cli_options:
            if len(prepared) < 4 or prepared[1:3] != ["-m", "v3.control_cli"]:
                raise OperatorError("session watchdog requires canonical v3.control_cli producer")
            prepared[3:3] = cli_options

        command_log = self._new_temp_log("r2b4-command.")
        self._write_private_text(self.command_log_file, str(command_log))
        with command_log.open("ab", buffering=0) as log:
            proc = subprocess.Popen(
                prepared, cwd=self.root, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True, close_fds=True,
            )
        self._command_process = proc
        self._write_private_text(self.command_pid_file, str(proc.pid))
        return proc.pid

    def _wait_allow(
        self,
        pid: int,
        baseline: int,
        label: str,
        *,
        require_real_motion: bool = True,
        navigate_command_id: str | None = None,
        mission_command_id: str | None = None,
        mission_mode: str | None = None,
        motion_command_id: str | None = None,
        acknowledgement_deadline: float | None = None,
    ) -> bool:
        last: Mapping[str, object] | None = None
        # A cold command interpreter can spend several seconds importing and
        # resolving config before its first publication. Keep that startup
        # inside a bounded host wait, without changing the command's own TTL.
        deadline = time.monotonic() + 10.0
        if acknowledgement_deadline is not None:
            deadline = min(deadline, acknowledgement_deadline)
        for _ in range(200):
            if time.monotonic() >= deadline:
                break
            if not self._pid_matches(pid, ("v3.control_cli",)):
                process = self._command_process
                code = process.poll() if process is not None and process.pid == pid else None
                if process is not None and process.pid == pid and code is None:
                    # The child handle establishes ownership/liveness while
                    # /proc may briefly lack a readable exec identity. Wait
                    # inside the original absolute ACK budget; do not accept
                    # any status until the canonical identity is visible.
                    self._transition_sleep(.01)
                    continue
                self._emit('error', f'{label}: command producer unavailable before acknowledgement (PID {pid}, returncode={code})')
                self._failure_report(label, last)
                return False
            if self._runtime_pid() is None:
                self._emit('error', f'{label}: resident process unavailable before acknowledgement')
                self._failure_report(label, last)
                return False
            last = self.live_runtime_status()
            if time.monotonic() >= deadline:
                break
            if last is None:
                self._transition_sleep(0.05)
                continue
            if self._tick(last) > baseline:
                if self._status_is_fault(last):
                    self._failure_report(label, last)
                    return False
                if navigate_command_id is not None:
                    # Acceptance is not motion or completion. An already reached
                    # goal and an async planner pending tick may both be STOP.
                    mission = last.get("mission")
                    navigation = last.get("navigation")
                    if (
                        isinstance(mission, Mapping)
                        and isinstance(navigation, Mapping)
                        and mission.get("mission_id") == f"mission-{navigate_command_id}"
                        and navigation.get("mission_id") == mission.get("mission_id")
                    ):
                        return True
                    self._transition_sleep(0.05)
                    continue
                if mission_command_id is not None:
                    # An autonomous mission is accepted before it can produce
                    # motion: planner/localization/path holds are valid states.
                    # Bind the acknowledgement to this ACTIVE command rather
                    # than another mission's ALLOW or nonzero motor output.
                    mission = last.get("mission")
                    navigation = last.get("navigation")
                    if (
                        isinstance(mission, Mapping)
                        and isinstance(navigation, Mapping)
                        and mission.get("mission_id") == f"mission-{mission_command_id}"
                        and mission.get("mode") == mission_mode
                        and mission.get("lifecycle") == "ACTIVE"
                        and navigation.get("mission_id") == mission.get("mission_id")
                    ):
                        if not self._status_has_real_allow(last):
                            self._emit(
                                "info", f"{label}: mission accepted, awaiting motion; "
                                f"navigation={navigation.get('status')}/{navigation.get('reason')} "
                                f"goal={navigation.get('goal_selection_reason')}",
                            )
                        return True
                    self._transition_sleep(0.05)
                    continue
                allowed = (
                    self._status_has_real_allow(last)
                    if require_real_motion
                    else self._status_has_allow(last)
                )
                if allowed and motion_command_id is not None:
                    mission = last.get('mission')
                    allowed = (isinstance(mission, Mapping)
                        and mission.get('mission_id') == f'mission-{motion_command_id}')
                if allowed:
                    return True
            self._transition_sleep(0.05)
        self._emit('error', f'{label}: acknowledgement deadline expired')
        self._failure_report(label, last)
        return False

    def _failure_report(self, label: str, status: Mapping[str, object] | None) -> None:
        self._emit("error", f"{label}: runtime acknowledgement condition was not met")
        if status is not None:
            self._emit(
                "error",
                f"state={status.get('state')} tick={status.get('tick_id')} "
                f"fault={status.get('fault_layer')} safety={status.get('safety_decision')}/{status.get('safety_reason')} "
                f"motors={status.get('left_output')}/{status.get('right_output')}",
            )
            mission = status.get("mission")
            navigation = status.get("navigation")
            if isinstance(mission, Mapping) and isinstance(navigation, Mapping):
                self._emit(
                    "error", f"mission={mission.get('mission_id')} "
                    f"mode={mission.get('mode')} lifecycle={mission.get('lifecycle')} "
                    f"navigation={navigation.get('status')}/{navigation.get('reason')} "
                    f"goal={navigation.get('goal_selection_reason')}",
                )

    def _proba_owner(self) -> str | None:
        try:
            return self.sequence_pid_file.read_text(encoding="ascii").strip()
        except (OSError, UnicodeError):
            return None

    def _run_proba_phase(
        self, index: int, label: str, v: float, omega: float, angle: float,
        *, sequence_owner: str,
    ) -> None:
        self._emit("info", f"proba {index}/10: {label}")

        command_id = f"operator-proba-{os.getpid()}-{index}-{time.monotonic_ns()}"
        command = [
            self.python, "-m", "v3.control_cli", "teleop",
            "--command-id", command_id,
            "--v-mps", str(v),
            "--omega-rad-s", str(omega),
            "--max-v-mps", "0.25",
            "--max-omega-rad-s", "0.60",
        ]
        turned = 0.0
        started = time.monotonic()
        allowed = False
        try:
            with self.operator_transition():
                if self._proba_owner() != sequence_owner:
                    raise OperatorError("proba sequence cancelled by STOP or a newer command")
                # Check ownership and start under the same transition as STOP.
                self._publish_stop()
                self.wait_idle()
                initial = self._runtime_status()
                previous_yaw = self._yaw(initial) if angle else 0.0
                phase_start_ns = time.monotonic_ns()
                pid = self._spawn_control_process(
                    command, session_owner_pid=os.getpid(), session_watchdog_s=35.0,
                )
            while True:
                if self._proba_owner() != sequence_owner:
                    raise OperatorError("proba sequence cancelled by STOP or a newer command")
                if not self._pid_matches(pid, ("v3.control_cli",)):
                    raise OperatorError("phase command producer stopped unexpectedly")
                now = time.monotonic()
                elapsed = now - started
                status = self._runtime_status()
                status_ns = int(status.get("monotonic_ns", 0))
                if status_ns > phase_start_ns:
                    if status.get("safety_decision") == "ALLOW" and status.get("enabled") is True:
                        if not allowed:
                            started = now
                        allowed = True
                    elif allowed or status.get("safety_reason") != "NOT_ACTIVE":
                        raise OperatorError(f"motion stopped by safety: {status}")
                if not allowed and elapsed > 1.5:
                    raise OperatorError("phase did not reach ALLOW")

                if not allowed:
                    self._transition_sleep(0.05)
                    continue
                elapsed = now - started
                if angle:
                    current_yaw = self._yaw(status)
                    turned += math.atan2(
                        math.sin(current_yaw - previous_yaw),
                        math.cos(current_yaw - previous_yaw),
                    )
                    previous_yaw = current_yaw
                    remaining = abs(angle) - math.copysign(1.0, angle) * turned
                    if remaining <= math.radians(2):
                        break
                    if elapsed > 30.0:
                        raise OperatorError("turn did not reach its target within 30 s")
                elif elapsed >= 5.0:
                    break
                self._transition_sleep(0.05)
        finally:
            with self.operator_transition():
                if self._proba_owner() == sequence_owner:
                    try:
                        self._stop_control_cli_only()
                    finally:
                        self._publish_stop()

    def _proba_idle(self, pause: float) -> None:
        # Quiet pause: the next phase requests fresh readiness. The operator
        # does not impose a health policy on the resident runtime during IDLE.
        self._transition_sleep(pause)

    # ------------------------------------------------------------------
    # Capture internals
    # ------------------------------------------------------------------

    def _new_capture_path(self) -> Path:
        self.capture_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        return self.capture_dir / f"v3_{stamp}_{os.getpid()}_capture.mcap"

    def _capture_used(self) -> bool:
        if self.current_capture_mode() != "alap":
            return False
        if self.capture_used_file.exists():
            return True
        path = self.current_capture_path()
        return bool(path and path.is_file())

    def _ensure_fresh_capture_slot(self) -> None:
        if self.current_capture_mode() != "alap" or not self._capture_used():
            return
        self._emit("warning", "capture: bounded slot used; operation continues without a new recording")

    def _trigger_current_capture(self, origin: str) -> None:
        pid = self._runtime_pid()
        if pid is None:
            raise OperatorError("runtime is not running")
        mode = self.current_capture_mode()
        if mode == "full":
            self._emit("info", "capture: FULL already records continuously; trigger not required")
            return
        if mode == "nincs":
            raise OperatorError("capture is OFF (nincs)")
        if mode != "alap":
            raise OperatorError("unknown runtime capture mode")
        path = self.current_capture_path()
        if path is None:
            raise OperatorError("no operator-managed capture path")
        if self._capture_used():
            return
        try:
            os.kill(pid, signal.SIGUSR1)
        except ProcessLookupError as exc:
            raise OperatorError("capture trigger failed") from exc
        self._write_private_text(
            self.capture_used_file,
            f"origin={origin}\ntriggered_at_ns={time.time_ns()}\n",
        )
        self._emit("info", f"capture: TRIGGERED ({origin})")
        self._emit("info", f"capture file: {self._display_path(path)}")

    def _trigger_movement_capture_if_needed(self) -> None:
        if self.current_capture_mode() != "alap":
            return
        if not self.movement_capture_file.exists() or self._capture_used() or self._runtime_pid() is None:
            return
        self._trigger_current_capture("movement-stop")

    def _capture_ready(self, path: Path) -> bool:
        if not path.is_file() or path.is_symlink():
            return False
        try:
            self._verified_capture_final(path)
        except (OSError, ValueError, McapReadError):
            return False
        return True

    @staticmethod
    def _verified_capture_final(path: Path) -> dict[str, object]:
        reader = McapReader(path)
        if not reader.inspect(verify_chunks=True).valid:
            raise McapReadError("capture container integrity failed")
        # The reader checks final['integrity']['complete'], including required
        # delivery loss and the message digest. There is no top-level complete.
        return reader.capture_integrity()

    # ------------------------------------------------------------------
    # Runtime/status internals
    # ------------------------------------------------------------------

    def wait_idle(self, timeout: float = 3.0) -> None:
        runtime_pid = self._runtime_pid()
        if runtime_pid is None:
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self._read_status_optional()
            current_pid = self._runtime_pid()
            if current_pid is not None and current_pid != runtime_pid:
                raise OperatorError("runtime session changed while waiting for IDLE")
            report = status.get("report") if status is not None else None
            if (status is not None and status.get("state") == "STOPPED" and status_is_fresh(status)
                    and isinstance(report, Mapping) and report.get("status") == "PASS"
                    and report.get("termination_class") == "SHUTDOWN_SAFE_LOW"
                    and report.get("fault_layer") is None):
                return  # The resident has already verified output-owner close.
            if current_pid is None:
                raise OperatorError("runtime exited without verified output-owner close")
            if status is None:
                self._transition_sleep(0.05)
                continue
            if (
                status.get("state") == "RUNNING"
                and status_is_fresh(status)
                and self._stopped(status)
            ):
                return
            if status.get("state") != "RUNNING" or status.get("fault_layer") or status.get("safety_decision") == "FAULT":
                break
            self._transition_sleep(0.05)
        raise OperatorError("runtime did not confirm STOP mission with inactive outputs")

    def _wait_ready(self, timeout: float = 8.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._runtime_pid() is None:
                break
            status = self.live_runtime_status()
            if status and status.get("state") == "RUNNING" and status.get("ready_for_active") is True:
                return
            self._transition_sleep(0.05)
        raise OperatorError("runtime not ready")

    def _wait_fresh_ready(
        self,
        pid: int,
        baseline: Mapping[str, object] | None,
        *,
        timeout: float,
    ) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self._pid_matches(pid, ("v3_process_runtime.py",)):
                return False
            status = self._read_status_optional()
            if (
                status is not None
                and status_is_fresh(status)
                and status != baseline
                and status.get("state") == "RUNNING"
                and status.get("ready_for_active") is True
            ):
                return True
            self._transition_sleep(0.05)
        return False

    def _read_status_optional(self) -> dict[str, object] | None:
        try:
            status = _read_status(self.status_file)
        except (OSError, ValueError):
            return None
        if status.get("schema") != RESIDENT_PROCESS_STATUS_SCHEMA:
            return None
        return status

    def _runtime_status(self) -> dict[str, object]:
        status = self._read_status_optional()
        if status is None:
            raise OperatorError("runtime status unavailable")
        age = time.monotonic_ns() - int(status.get("monotonic_ns", 0))
        if (
            status.get("state") != "RUNNING"
            or not 0 <= age < 500_000_000
            or status.get("fault_layer")
            or status.get("safety_decision") == "FAULT"
        ):
            error = _runtime_failure_error({"status": status}, "runtime telemetry unavailable, stale or faulted")
            if status.get("state") == "RUNNING" and not status.get("fault_layer") and status.get("safety_decision") != "FAULT":
                error = OperatorError("runtime telemetry unavailable, stale or faulted", reason_code="STALE_WORLD:STATUS_STALE")
            raise error
        return status

    @staticmethod
    def _status_is_fault(status: Mapping[str, object]) -> bool:
        return (
            status.get("state") != "RUNNING"
            or status.get("safety_decision") == "FAULT"
            or status.get("fault_layer") is not None
        )

    @staticmethod
    def _status_has_allow(status: Mapping[str, object]) -> bool:
        return (
            status.get("state") == "RUNNING"
            and status.get("safety_decision") == "ALLOW"
            and status.get("enabled") is True
        )

    @staticmethod
    def _status_has_real_allow(status: Mapping[str, object]) -> bool:
        if not OperatorController._status_has_allow(status):
            return False
        servo = status.get('wheel_servo')
        if servo is not None:
            feedback = status.get('mcu_feedback')
            if not isinstance(servo, Mapping) or not isinstance(feedback, Mapping):
                return False
            permit = servo.get('mcu_permit')
            if not isinstance(permit, Mapping) or servo.get('arm_zero') is True:
                return False
            speeds = [servo.get('left_mps'), servo.get('right_mps')]
            if (any(type(v) not in (int, float) or not math.isfinite(v) for v in speeds)
                    or not any(abs(v) > 1e-9 for v in speeds)):
                return False
            keys = ('boot_id', 'session_id', 'arm_epoch', 'config_revision', 'config_crc32')
            if any(type(permit.get(k)) is not int or permit[k] != feedback.get(k) for k in keys):
                return False
            now, captured = status.get('monotonic_ns'), feedback.get('earliest_capture_ns')
            receipt = feedback.get('receipt_ns')
            if (type(now) is not int or type(captured) is not int or type(receipt) is not int
                    or not 0 <= now-captured <= 100_000_000 or not captured <= receipt <= now
                    or feedback.get('state') != 2 or feedback.get('fault') != 0
                    or feedback.get('config_confirmed') is not True
                    or type(feedback.get('applied_sequence')) is not int or feedback['applied_sequence'] <= 0
                    or type(feedback.get('output_applied_us')) is not int
                    or type(feedback.get('capture_us')) is not int
                    or feedback['output_applied_us'] <= 0
                    # Encoder acquisition precedes the same-cycle motor write.
                    # Application may follow capture_us; it may not be in the
                    # future even under the earliest qualified clock bound.
                    or captured+(feedback['output_applied_us']-feedback['capture_us'])*1000 > receipt):
                return False
            outputs = [feedback.get('left_output_ppm'), feedback.get('right_output_ppm')]
            return (all(type(v) is int and abs(v) <= 1_000_000 for v in outputs)
                    and any(v != 0 for v in outputs))
        left = status.get("left_output")
        right = status.get("right_output")
        return (
            type(left) in (int, float) and math.isfinite(left)
            and type(right) in (int, float) and math.isfinite(right)
            and (abs(float(left)) > 1e-9 or abs(float(right)) > 1e-9)
        )

    @staticmethod
    def _stopped(status: Mapping[str, object]) -> bool:
        return stop_is_acknowledged(status)

    @staticmethod
    def _tick(status: Mapping[str, object]) -> int:
        value = status.get("tick_id", -1)
        return int(value) if isinstance(value, int) and not isinstance(value, bool) else -1

    @staticmethod
    def _yaw(status: Mapping[str, object]) -> float:
        estimate = status.get("estimate")
        value = estimate.get("yaw_rad") if isinstance(estimate, Mapping) else None
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(float(value)):
            raise OperatorError("missing/invalid runtime yaw")
        return float(value)

    # ------------------------------------------------------------------
    # Command/process internals
    # ------------------------------------------------------------------

    def _publish_stop(self) -> None:
        try:
            # Use the canonical writer directly: STOP needs neither a new
            # interpreter nor host configuration resolution. A one-ns lease
            # fits every positive runtime TTL; an expired request is also STOP.
            client = ResidentCommandClient(ResidentCommandMailboxConfig(path=self.command_file))
            client.publish_stop(f"operator-stop-{time.time_ns()}-{os.getpid()}", ttl_ns=1)
        except Exception as exc:
            raise OperatorError(f"canonical STOP publication failed: {exc}") from exc

    def _stop_command_producers(self) -> None:
        sequence_owner = self._proba_owner()
        seq = self._read_pid_file(self.sequence_pid_file)
        self._unlink(self.sequence_pid_file)
        # Older PID-only sequences do not check revocation between phases.
        if sequence_owner == str(seq) and seq is not None and seq != os.getpid() and self._pid_matches(seq, ("v3.operator_cli", "proba")):
            try:
                os.kill(seq, signal.SIGTERM)
            except ProcessLookupError:
                pass
            if not self._wait_gone(seq, 2.0):
                raise OperatorError(f"proba sequence did not stop (PID {seq})")
        # A sequence started by the previous shell launcher may still exist.
        legacy = self._find_pid(("r2b4-proba",))
        if legacy is not None:
            try:
                os.kill(legacy, signal.SIGTERM)
            except ProcessLookupError:
                pass
            if not self._wait_gone(legacy, 2.0):
                raise OperatorError(f"legacy proba sequence did not stop (PID {legacy})")
        self._stop_control_cli_only()

    def _stop_control_cli_only(self) -> None:
        pid = self._read_pid_file(self.command_pid_file)
        if pid is None or not self._command_producer_pid_matches(pid):
            pid = self._find_command_producer_pid()
        while pid is not None:
            if pid != os.getpid():
                self._stop_control_producer(pid)
            self._unlink(self.command_pid_file)
            pid = self._find_command_producer_pid()

    def _stop_control_producer(self, pid: int) -> None:
        # Pin this process instance across both signals. A PID reused while
        # cleanup waits must never redirect SIGKILL to an unrelated owner.
        try:
            descriptor = os.pidfd_open(pid)
        except ProcessLookupError:
            return
        try:
            if not self._command_producer_pid_matches(pid):
                return
            try:
                signal.pidfd_send_signal(descriptor, signal.SIGTERM)
                if not select.select([descriptor], [], [], 1.0)[0]:
                    signal.pidfd_send_signal(descriptor, signal.SIGKILL)
                    if not select.select([descriptor], [], [], 1.0)[0]:
                        raise OperatorError(f"command heartbeat did not stop (PID {pid})")
            except ProcessLookupError:
                return
        finally:
            os.close(descriptor)

    def _find_command_producer_pid(self) -> int | None:
        proc = Path("/proc")
        if not proc.is_dir():
            return None
        for entry in proc.iterdir():
            if entry.name.isdigit() and self._command_producer_pid_matches(int(entry.name)):
                return int(entry.name)
        return None

    def _command_producer_pid_matches(self, pid: int) -> bool:
        argv = self._pid_argv(pid)
        if argv is None or argv[1:3] != ["-m", "v3.control_cli"]:
            return False
        # STOP and passive clients may run concurrently with producer cleanup.
        # Match the operation, not a token in --command-id or an option value.
        arguments = iter(argv[3:])
        command_path = self.command_file
        for argument in arguments:
            if not argument.startswith("--"):
                return (
                    argument in {"teleop", "navigate", "explore", "faceperson", "followperson"}
                    and command_path == self.command_file
                )
            option, separator, value = argument.partition("=")
            if option not in {
                "--command-path", "--status-path", "--owner-pid", "--max-runtime-s",
                "--ttl-ms", "--heartbeat-ms",
            }:
                return False
            if not separator:
                value = next(arguments, None)
            if value is None:
                return False
            if option == "--command-path":
                command_path = (self.root / value).resolve()
        return False

    def _runtime_kill(self) -> None:
        pid = self._runtime_pid()
        if pid is not None:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

    def _runtime_owns_resources(self, pid):
        from r2b4_orchestration.runtime_release import released
        return self._pid_matches(pid, ("v3_process_runtime.py",)) and not released(self.root, pid)

    def _runtime_pid(self) -> int | None:
        pid = self._read_pid_file(self.runtime_pid_file)
        if pid is not None and self._runtime_owns_resources(pid):
            return pid
        # A previous resident may still be finalizing its own capture.
        proc = Path("/proc")
        if proc.is_dir():
            for entry in proc.iterdir():
                if entry.name.isdigit() and self._runtime_owns_resources(int(entry.name)):
                    return int(entry.name)
        return None

    def _find_pid(self, required_args: tuple[str, ...]) -> int | None:
        proc = Path("/proc")
        if not proc.is_dir():
            return None
        for entry in proc.iterdir():
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            if self._pid_matches(pid, required_args):
                return pid
        return None

    def _pid_matches(self, pid: int, required_args: tuple[str, ...]) -> bool:
        argv = self._pid_argv(pid)
        return argv is not None and all(token in argv for token in required_args)

    def _pid_argv(self, pid: int) -> list[str] | None:
        if pid <= 0:
            return None
        proc = Path("/proc") / str(pid)
        try:
            cwd = Path(os.readlink(proc / "cwd")).resolve()
            raw = (proc / "cmdline").read_bytes()
        except OSError:
            return None
        if cwd != self.root:
            return None
        return [part.decode("utf-8", "replace") for part in raw.split(b"\0") if part]

    def _wait_gone(self, pid: int, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                return True
            try:
                state = (Path("/proc") / str(pid) / "stat").read_text(encoding="utf-8")
                if ") Z" in state:
                    return True
            except OSError:
                return True
            self._transition_sleep(0.05)
        return False

    # ------------------------------------------------------------------
    # Small utilities
    # ------------------------------------------------------------------

    def _track_width(self) -> float:
        try:
            data = json.loads(self.physics_file.read_text(encoding="utf-8"))
            value = float(data["nyomtav_szelesseg_m"])
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            raise OperatorError(f"invalid track width: {exc}") from exc
        if not math.isfinite(value) or value <= 0:
            raise OperatorError("invalid track width")
        return value

    @staticmethod
    def _positive_speed(value: float) -> float:
        speed = OperatorController._finite(value, "speed_mps")
        if not 0 < speed <= 0.50:
            raise OperatorError("speed must be >0 and <=0.50 m/s")
        return speed

    @staticmethod
    def _finite(value: float, name: str) -> float:
        try:
            result = float(value)
        except (TypeError, ValueError) as exc:
            raise OperatorError(f"{name} must be numeric") from exc
        if not math.isfinite(result):
            raise OperatorError(f"{name} must be finite")
        return result

    @staticmethod
    def _validate_capture_mode(mode: str) -> str:
        if mode not in CAPTURE_MODES:
            raise OperatorError("capture mode must be one of: alap, full, nincs")
        return mode

    @staticmethod
    def _validate_capture_hz(value: object) -> int:
        try:
            return validate_capture_hz(value)
        except ValueError as exc:
            raise OperatorError(str(exc)) from exc

    def _display_path(self, path: Path | None) -> str:
        if path is None:
            return "-"
        try:
            return str(path.resolve().relative_to(self.root))
        except ValueError:
            return str(path)

    @staticmethod
    def _new_temp_log(prefix: str) -> Path:
        descriptor, raw_path = tempfile.mkstemp(prefix=prefix, suffix=".log", dir="/tmp")
        os.close(descriptor)
        return Path(raw_path)

    @staticmethod
    def _tail(path: Path, lines: int) -> list[str]:
        try:
            return path.read_text(encoding="utf-8", errors="replace").splitlines()[-lines:]
        except OSError:
            return []

    @staticmethod
    def _stored_path(pointer: Path) -> Path | None:
        try:
            raw = pointer.read_text(encoding="utf-8").strip()
        except OSError:
            return None
        return Path(raw) if raw else None

    @staticmethod
    def _read_pid_file(path: Path) -> int | None:
        try:
            raw = path.read_text(encoding="ascii").strip()
            value = int(raw.splitlines()[0])
        except (OSError, ValueError, IndexError):
            return None
        return value if value > 0 else None

    @staticmethod
    def _unlink(path: Path) -> None:
        try:
            path.unlink()
        except FileNotFoundError:
            pass

    @staticmethod
    def _write_private_text(path: Path, text: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text.rstrip("\n") + "\n", encoding="utf-8")
        path.chmod(0o600)

    def _emit(self, kind: str, message: str, data: Mapping[str, object] | None = None) -> None:
        if self._event_sink is not None:
            self._event_sink(OperatorEvent(kind=kind, message=message, data=data))


__all__ = [
    "CAPTURE_MODES",
    "DEFAULT_CAPTURE_MODE",
    "MotionHandle",
    "OperatorController",
    "OperatorError",
    "OperatorEvent",
    "OperatorSnapshot",
]
