"""Read-only liveness on the service socket, independent of passive JSON files."""
from __future__ import annotations

import json
import os
import secrets
import socket
import struct
import time

from .lifecycle import Nav2LifecycleMonitor

READINESS_OPERATION = "SERVICE_READINESS"
READINESS_SCHEMA = "R2B4_NAV2_SERVICE_READINESS_V1"
PROBE_TIMEOUT_S = .15
PROBE_MAX_AGE_NS = 250_000_000
MAX_READINESS_BYTES = 2048


def _reason(state, lifecycle, now_ns):
    checked = lifecycle.get("last_response_checked_ns")
    if state != "RUNNING":
        return "BRIDGE_" + str(state)[:32]
    if lifecycle.get("active") is not True:
        return "LIFECYCLE_INACTIVE"
    if (type(checked) is not int or not 0 < checked <= now_ns
            or now_ns-checked >= Nav2LifecycleMonitor.FRESHNESS_NS):
        return "LIFECYCLE_STALE"
    return "READY"


def readiness_response(packet, *, service, pid, state, lifecycle, now_ns):
    """Answer only a current probe for this process; never mutate service state."""
    requested = packet.get("requested_ns")
    token = packet.get("token")
    if (packet.get("operation") != READINESS_OPERATION or packet.get("service") != service
            or type(packet.get("expected_pid")) is not int or packet["expected_pid"] != pid
            or not isinstance(token, str) or len(token) != 32
            or any(c not in "0123456789abcdef" for c in token)
            or type(requested) is not int or not 0 < requested <= now_ns
            or now_ns-requested > PROBE_MAX_AGE_NS):
        return None
    current = {key: lifecycle.get(key) for key in ("active", "last_response_checked_ns",
        "startup_started_ns", "startup_deadline_ns",
        "query_pending", "query_timeouts", "max_poll_gap_ns")}
    reason = _reason(state, current, now_ns)
    return dict(schema=READINESS_SCHEMA, token=token, service=service, pid=pid,
        requested_ns=requested, observed_monotonic_ns=now_ns,
        state=state, lifecycle_status=current, ready=reason == "READY", reason=reason)


def send_readiness(channel, packet, address, *, service, state, lifecycle, now_ns):
    response = readiness_response(packet, service=service, pid=os.getpid(),
        state=state, lifecycle=lifecycle, now_ns=now_ns)
    if response is not None:
        try:
            channel.sendto(json.dumps(response, allow_nan=False, separators=(",", ":")).encode(), address)
        except (OSError, ValueError):
            pass  # A departed observer cannot affect the service or its mission.


def probe_service(endpoint, *, pid, service, timeout_s=PROBE_TIMEOUT_S):
    """Bounded local handshake; kernel credentials bind the reply to its owner."""
    started = time.monotonic_ns()
    result = dict(ready=False, reason="READINESS_IDENTITY_UNAVAILABLE", checked_monotonic_ns=started)
    if type(pid) is not int or pid <= 1 or service not in {"navigation", "following"}:
        return result
    token = secrets.token_hex(16)
    packet = dict(operation=READINESS_OPERATION, token=token, expected_pid=pid,
        service=service, requested_ns=started)
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
            channel.bind(f"\0r2b4-ready-{os.getpid()}-{token}")
            channel.settimeout(timeout_s)
            channel.sendto(json.dumps(packet, separators=(",", ":")).encode(), str(endpoint))
            data, ancillary, flags, address = channel.recvmsg(
                MAX_READINESS_BYTES+1, socket.CMSG_SPACE(struct.calcsize("3i")))
        now = time.monotonic_ns()
        credentials = [struct.unpack("3i", value[:struct.calcsize("3i")])
            for level, kind, value in ancillary
            if level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS]
        if address != str(endpoint) or not credentials or credentials[0][0] != pid:
            return {**result, "reason": "READINESS_PEER_MISMATCH"}
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(data) > MAX_READINESS_BYTES:
            raise ValueError("oversized readiness response")
        reply = json.loads(data)
        if (not isinstance(reply, dict) or reply.get("schema") != READINESS_SCHEMA
                or reply.get("token") != token or reply.get("requested_ns") != started
                or type(reply.get("pid")) is not int or reply["pid"] != pid
                or reply.get("service") != service):
            raise ValueError("readiness response identity mismatch")
        observed = reply.get("observed_monotonic_ns")
        lifecycle = reply.get("lifecycle_status")
        if (type(observed) is not int or not started <= observed <= now
                or now-started > PROBE_MAX_AGE_NS or not isinstance(lifecycle, dict)):
            raise ValueError("stale readiness response")
        reason = _reason(reply.get("state"), lifecycle, now)
        return {**reply, "ready": reason == "READY", "reason": reason,
            "checked_monotonic_ns": now}
    except socket.timeout:
        return {**result, "reason": "READINESS_TIMEOUT"}
    except OSError as exc:
        return {**result, "reason": f"READINESS_TRANSPORT:{type(exc).__name__}"}
    except (ValueError, TypeError, KeyError, struct.error):
        return {**result, "reason": "READINESS_INVALID_REPLY"}
