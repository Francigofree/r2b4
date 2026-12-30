"""Developer/transport CLI; behavior defaults and acceptance come from ConfigResolver."""

from __future__ import annotations

import argparse
import json
import math
import os
import stat
import sys
import time
import uuid
from pathlib import Path
from typing import Callable

from v3.adapters.resident_command import (
    CommandPublicationRejected,
    ResidentCommandClient,
    ResidentCommandMailboxConfig,
)
from v3.contracts import ExplorePreferences


PROJECT_ROOT = Path(__file__).resolve().parents[1]
CONTROL_CLI_RESULT_SCHEMA = "R2B4_V3_CONTROL_CLI_RESULT_V1"
RESIDENT_PROCESS_STATUS_SCHEMA = "R2B4_V3_RESIDENT_PROCESS_STATUS_V1"
DEFAULT_HEARTBEAT_NS = 100_000_000
_STATUS_MAXIMUM_BYTES = 65_536


def _runtime_path(value: str | None, project_root: Path | None = None, *, filename: str | None = None) -> Path:
    if project_root is None:
        project_root = PROJECT_ROOT
    if filename is not None:
        from v3.live_io_paths import runtime_mailbox_path
        return runtime_mailbox_path(value, project_root, filename=filename)
    if (project_root / "runtime").is_symlink():
        raise ValueError("canonical runtime directory must not be a symlink")
    path = Path(value)
    if not path.is_absolute():
        path = project_root / path
    path = path.resolve(strict=False)
    try:
        path.relative_to((project_root / "runtime").resolve())
    except ValueError as exc:
        raise ValueError("CLI paths must stay below the canonical runtime directory") from exc
    return path


def _read_status(path: Path) -> dict[str, object]:
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError as exc:
        raise ValueError("resident status cannot be opened safely") from exc
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("resident status must be a regular file")
        if metadata.st_uid != os.geteuid():
            raise ValueError("resident status owner is not trusted")
        if stat.S_IMODE(metadata.st_mode) & 0o022:
            raise ValueError("resident status must not be group/world writable")
        if metadata.st_size > _STATUS_MAXIMUM_BYTES:
            raise ValueError("resident status exceeds the CLI size limit")
        raw = os.read(descriptor, _STATUS_MAXIMUM_BYTES + 1)
    finally:
        os.close(descriptor)
    try:
        payload = json.loads(raw.decode("utf-8"))
    except (UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("resident status must contain valid UTF-8 JSON") from exc
    if not isinstance(payload, dict):
        raise ValueError("resident status root must be an object")
    if payload.get("schema") != RESIDENT_PROCESS_STATUS_SCHEMA:
        raise ValueError("resident status schema is invalid")
    return payload


def _logical_id(mode: str) -> str:
    return f"v3-cli.{mode}.{uuid.uuid4().hex}"


def _result(status: str, **values: object) -> dict[str, object]:
    return {
        "schema": CONTROL_CLI_RESULT_SCHEMA,
        "status": status,
        **values,
    }


def _active_preflight(status_path: Path, *, timeout_s: float = 2.0) -> None:
    from v3.resident_status import status_is_fresh
    # Readiness can fall between host STOP/prepare and this cold interpreter's
    # first publication. Wait only before admission, without creating an ACTIVE
    # request or starting/renewing its heartbeat or absolute execution budget.
    deadline = time.monotonic() + timeout_s
    while True:
        status = _read_status(status_path)
        fresh = status_is_fresh(status)
        if fresh and status.get("state") == "RUNNING" and status.get("ready_for_active") is True:
            return
        remaining = deadline - time.monotonic()
        if (remaining <= 0 or status.get("state") != "RUNNING"
                or status.get("fault_layer") or status.get("safety_decision") == "FAULT"):
            raise ValueError("resident runtime is not ready for an ACTIVE command: "
                f"state={status.get('state')}, fresh={fresh}, ready={status.get('ready_for_active')}")
        time.sleep(min(.05, remaining))


def _pid_alive(pid: int) -> bool:
    if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _run_active(
    client: ResidentCommandClient,
    publish: Callable[[str], int],
    *,
    command_id: str,
    ttl_ns: int,
    heartbeat_ns: int,
    owner_pid: int | None = None,
    max_runtime_s: float | None = None,
    sleep: Callable[[float], None] = time.sleep,
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
) -> int:
    if heartbeat_ns <= 0 or heartbeat_ns >= ttl_ns:
        raise ValueError("heartbeat interval must be positive and shorter than TTL")
    if owner_pid is not None and (isinstance(owner_pid, bool) or owner_pid <= 0):
        raise ValueError("owner_pid must be a positive process id")
    watchdog_ns: int | None = None
    if max_runtime_s is not None:
        runtime_s = float(max_runtime_s)
        if not math.isfinite(runtime_s) or runtime_s <= 0.0:
            raise ValueError("max_runtime_s must be finite and > 0")
        watchdog_ns = int(runtime_s * 1e9)

    started_ns = monotonic_ns()
    deadline_ns = started_ns + watchdog_ns if watchdog_ns is not None else None
    client.set_active_deadline(deadline_ns)

    def stop_with_reason(reason: str, returncode: int) -> int:
        stop_id = _logical_id("stop")
        revision = client.publish_stop(stop_id, ttl_ns=ttl_ns)
        print(
            json.dumps(
                _result(
                    "STOP_PUBLISHED",
                    command_id=stop_id,
                    revision=revision,
                    stopped_command_id=command_id,
                    reason=reason,
                ),
                sort_keys=True,
            ),
            flush=True,
        )
        return returncode

    def guard_reason() -> str | None:
        if owner_pid is not None and not _pid_alive(owner_pid):
            return "OWNER_EXITED"
        if deadline_ns is not None and monotonic_ns() >= deadline_ns:
            return "WATCHDOG_TIMEOUT"
        return None

    client.set_active_guard(guard_reason)
    try:
        # stdout is passive and may block on its consumer or disk. Report the
        # attempt before issuing any lease; runtime acknowledgement remains
        # the authority for ACTIVE. No diagnostic I/O belongs between live
        # heartbeat publications.
        print(json.dumps(_result("STARTING", command_id=command_id), sort_keys=True), flush=True)
        reason = guard_reason()
        if reason is not None:
            return stop_with_reason(reason, 0)
        next_heartbeat_ns = monotonic_ns() + heartbeat_ns
        publish(command_id)
        while True:
            reason = guard_reason()
            if reason is not None:
                return stop_with_reason(reason, 0)
            remaining_ns = next_heartbeat_ns - monotonic_ns()
            if remaining_ns > 0:
                if deadline_ns is not None:
                    remaining_ns = min(remaining_ns, max(0, deadline_ns-monotonic_ns()))
                sleep(remaining_ns / 1e9)
            reason = guard_reason()
            if reason is not None:
                return stop_with_reason(reason, 0)
            publish(command_id)
            next_heartbeat_ns += heartbeat_ns
            now_ns = monotonic_ns()
            if next_heartbeat_ns <= now_ns:
                missed = ((now_ns - next_heartbeat_ns) // heartbeat_ns) + 1
                next_heartbeat_ns += missed * heartbeat_ns
    except CommandPublicationRejected as exc:
        return stop_with_reason(exc.reason, 0)
    except KeyboardInterrupt:
        return stop_with_reason("KEYBOARD_INTERRUPT", 130)
    except Exception:
        try:
            client.publish_stop(_logical_id("stop"), ttl_ns=ttl_ns)
        except Exception:
            pass
        raise
    finally:
        client.set_active_guard(None)
        client.set_active_deadline(None)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Control the native resident V3 runtime")
    parser.add_argument("--command-path")
    parser.add_argument("--status-path")
    parser.add_argument("--owner-pid", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--max-runtime-s", type=float, help=argparse.SUPPRESS)
    parser.add_argument("--ttl-ms", type=int, help="default: resolved command ingress TTL")
    parser.add_argument(
        "--heartbeat-ms",
        type=int,
        help="default: bounded by resolved command TTL",
    )
    subcommands = parser.add_subparsers(dest="operation", required=True)
    subcommands.add_parser("status", help="print the resident status JSON")
    subcommands.add_parser("config", help="print resolved configuration and passive limit diagnostics; no hardware")

    stop = subcommands.add_parser("stop", help="publish one STOP command")
    stop.add_argument("--command-id")

    teleop = subcommands.add_parser("teleop", help="heartbeat a bounded TELEOP command")
    teleop.add_argument("--command-id")
    teleop.add_argument("--v-mps", type=float, required=True)
    teleop.add_argument("--omega-rad-s", type=float, required=True)
    teleop.add_argument("--max-v-mps", type=float, default=0.50)
    teleop.add_argument("--max-omega-rad-s", type=float, default=1.20)

    navigate = subcommands.add_parser("navigate", help="heartbeat a closed-loop NAVIGATE pose goal")
    navigate.add_argument("--command-id")
    navigate.add_argument("--x-m", type=float, required=True)
    navigate.add_argument("--y-m", type=float, required=True)
    navigate.add_argument("--yaw-rad", type=float)
    navigate.add_argument("--frame-id", choices=("R2B4_BOOT_ROBOT_MAP", "R2B4_ODOM_LOCAL"), default="R2B4_BOOT_ROBOT_MAP")
    navigate.add_argument("--max-v-mps", type=float, default=0.20)
    navigate.add_argument("--max-omega-rad-s", type=float, default=0.60)
    navigate.add_argument("--goal-tolerance-m", type=float)
    navigate.add_argument("--yaw-tolerance-rad", type=float)

    explore = subcommands.add_parser(
        "explore",
        help="heartbeat a generic EXPLORE mission (Room Cruise)",
    )
    explore.add_argument("--command-id")
    explore.add_argument("--max-v-mps", type=float, help="default: behavior.roomcruise.max_v_mps")
    explore.add_argument("--max-omega-rad-s", type=float, help="default: behavior.roomcruise.max_omega_rad_s")
    for name in sorted(ExplorePreferences.field_names()):
        explore.add_argument("--" + name.replace("_", "-"), type=float,
                            help="default: resolved RoomCruise profile preference")

    faceperson = subcommands.add_parser(
        "faceperson",
        help="heartbeat FACE_PERSON: rotate in place toward the selected person",
    )
    faceperson.add_argument("--command-id")
    faceperson.add_argument("--max-omega-rad-s", type=float, default=0.50)

    followperson = subcommands.add_parser(
        "followperson",
        help="heartbeat FOLLOW_PERSON: safely follow the selected person",
    )
    followperson.add_argument("--command-id")
    followperson.add_argument("--target-track-id")
    followperson.add_argument("--max-v-mps", type=float, help="default: behavior.followperson.max_v_mps")
    followperson.add_argument("--max-omega-rad-s", type=float, help="default: behavior.followperson.max_omega_rad_s")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        command_path = _runtime_path(args.command_path, filename="v3_command.json")
        status_path = _runtime_path(args.status_path, filename="v3_status.json")
        if command_path == status_path:
            raise ValueError("command and status paths must differ")
        if args.operation == "status":
            print(json.dumps(_read_status(status_path), sort_keys=True))
            return 0

        from r2b4_orchestration.config import ConfigResolver
        try:
            resolved = ConfigResolver.for_project(PROJECT_ROOT).resolve()
        except (ValueError, TypeError, KeyError, OSError):
            if args.operation != "stop":
                raise
            # STOP remains available if host configuration is broken. A one-ns
            # lease fits every positive runtime TTL; an expired request is STOP
            # as well. No active envelope is synthesized in this fallback.
            resolved = None
        if args.operation == "config":
            print(json.dumps({"effective_config": resolved.as_dict(),
                              "config_snapshot_id": resolved.snapshot_id,
                              "configuration_diagnostics": resolved.configuration_diagnostics()}, sort_keys=True))
            return 0
        policy = None if resolved is None else resolved.edges.command_ingress
        config = (ResidentCommandMailboxConfig(path=command_path) if policy is None
                  else ResidentCommandMailboxConfig.from_policy(command_path, policy))
        ttl_ns = (1 if policy is None else policy.maximum_ttl_ns) if args.ttl_ms is None else args.ttl_ms * 1_000_000
        heartbeat_ns = min(DEFAULT_HEARTBEAT_NS, max(1, ttl_ns // 2)) if args.heartbeat_ms is None else args.heartbeat_ms * 1_000_000
        if args.operation not in {"stop", "status", "config"} and not 0 < heartbeat_ns < ttl_ns:
            raise ValueError("heartbeat must be positive and shorter than command TTL")
        client = ResidentCommandClient(config)
        command_id = args.command_id or _logical_id(args.operation)
        if args.operation == "stop":
            revision = client.publish_stop(command_id, ttl_ns=ttl_ns)
            print(
                json.dumps(
                    _result(
                        "STOP_PUBLISHED",
                        command_id=command_id,
                        revision=revision,
                    ),
                    sort_keys=True,
                )
            )
            return 0

        _active_preflight(status_path)
        if args.operation == "teleop":
            publish = lambda logical_id: client.publish_teleop(
                logical_id,
                v_mps=args.v_mps,
                omega_rad_s=args.omega_rad_s,
                max_v_mps=args.max_v_mps,
                max_omega_rad_s=args.max_omega_rad_s,
                ttl_ns=ttl_ns,
            )
        elif args.operation == "navigate":
            publish = lambda logical_id: client.publish_navigate(
                logical_id, x_m=args.x_m, y_m=args.y_m, yaw_rad=args.yaw_rad, frame_id=args.frame_id,
                max_v_mps=args.max_v_mps, max_omega_rad_s=args.max_omega_rad_s,
                goal_tolerance_m=args.goal_tolerance_m, yaw_tolerance_rad=args.yaw_tolerance_rad,
                ttl_ns=ttl_ns,
            )
        elif args.operation == "explore":
            profile = resolved.roomcruise
            preferences = ExplorePreferences.from_mapping({
                name: getattr(profile.preferences, name) if getattr(args, name) is None else getattr(args, name)
                for name in ExplorePreferences.field_names()
            })
            publish = lambda logical_id: client.publish_explore(
                logical_id,
                max_v_mps=profile.max_v_mps if args.max_v_mps is None else args.max_v_mps,
                max_omega_rad_s=profile.max_omega_rad_s if args.max_omega_rad_s is None else args.max_omega_rad_s,
                preferences=preferences,
                ttl_ns=ttl_ns,
            )
        elif args.operation == "faceperson":
            publish = lambda logical_id: client.publish_face_person(
                logical_id,
                max_omega_rad_s=args.max_omega_rad_s,
                ttl_ns=ttl_ns,
            )
        else:
            profile = resolved.followperson
            publish = lambda logical_id: client.publish_follow_person(
                logical_id,
                max_v_mps=profile.max_v_mps if args.max_v_mps is None else args.max_v_mps,
                max_omega_rad_s=profile.max_omega_rad_s if args.max_omega_rad_s is None else args.max_omega_rad_s,
                ttl_ns=ttl_ns,
                target_track_id=args.target_track_id,
            )
        return _run_active(
            client,
            publish,
            command_id=command_id,
            ttl_ns=ttl_ns,
            heartbeat_ns=heartbeat_ns,
            owner_pid=args.owner_pid,
            max_runtime_s=args.max_runtime_s,
        )
    except Exception as exc:
        print(
            json.dumps(
                _result(
                    "ERROR",
                    error_type=type(exc).__name__,
                    error=str(exc),
                ),
                sort_keys=True,
            ),
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = [
    "CONTROL_CLI_RESULT_SCHEMA",
    "DEFAULT_HEARTBEAT_NS",
    "PROJECT_ROOT",
    "main",
]
