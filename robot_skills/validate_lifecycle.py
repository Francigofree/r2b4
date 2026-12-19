"""Exercise independent measurement release and reattach through the public SDK."""
import asyncio
import time

from r2b4_orchestration.system_validation import case, report, unsupported, validation_timeout


def _identity(snapshot):
    return (snapshot.get("generation"), snapshot.get("config_id"),
            tuple(sorted((r["device_id"], r["kind"], r.get("generation"), r.get("frame_id"))
                         for r in snapshot.get("devices", []))))


async def _progress(session, baseline, timeout_s, after_ns):
    deadline = asyncio.get_running_loop().time() + timeout_s
    original = {(r["device_id"], r["kind"]): r for r in baseline.get("devices", [])}
    while True:
        state = await asyncio.wait_for(session.snapshot(), timeout_s)
        if not state.get("devices") and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(.05)
            continue
        if _identity(state) != _identity(baseline):
            raise ValueError("PRODUCER_OR_ODOMETRY_IDENTITY_CHANGED")
        rows = state.get("devices", [])
        if rows and all(r.get("state") == "FRESH" and r.get("valid") is True
                        and r.get("sequence", -1) > original[(r["device_id"], r["kind"])].get("sequence", -1)
                        and r.get("measurement_time_ns", 0) > max(after_ns,
                            original[(r["device_id"], r["kind"])].get("measurement_time_ns", 0))
                        for r in rows):
            return state
        if asyncio.get_running_loop().time() >= deadline:
            raise TimeoutError("PEER_MEASUREMENTS_DID_NOT_PROGRESS")
        await asyncio.sleep(.05)


async def run(robot, *, environment="offline", timeout_s=5):
    timeout_s = validation_timeout(timeout_s)
    catalog = await robot.capabilities()
    descriptor = catalog.get("capabilities", {}).get("measurements.open", {})
    if descriptor.get("environment") != environment or descriptor.get("supported") is not True:
        return await unsupported(robot, "lifecycle", "lifecycle.selected_environment_unavailable", environment=environment)
    cases, sessions = [], []
    try:
        for _ in range(2):
            session = robot.measurements()
            await session.__aenter__()
            sessions.append(session)
        own, peer = sessions
        baseline = await peer.snapshot()
        # Opening a client may precede the producer's first complete snapshot.
        deadline = asyncio.get_running_loop().time() + timeout_s
        while not baseline.get("devices") and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(.05)
            baseline = await peer.snapshot()
        if not baseline.get("devices"):
            raise TimeoutError("NO_MEASUREMENT_BASELINE")
        if own.handle == peer.handle:
            raise ValueError("MEASUREMENT_CLIENTS_SHARE_HANDLE")
        await asyncio.wait_for(own.close(), 2)
        after_ns = time.monotonic_ns()
        after = await peer.snapshot()
        if _identity(after) != _identity(baseline):
            raise ValueError("PRODUCER_RESTARTED_ON_RELEASE")
        fresh = await _progress(peer, after, timeout_s, after_ns)
        cases.append(case("lifecycle.consumer_release", "PASS", "PEER_MEASUREMENTS_PROGRESS_AFTER_OWN_CLOSE",
                          config_id=fresh.get("config_id")))
        reattached = robot.measurements()
        await reattached.__aenter__()
        sessions.append(reattached)
        await _progress(reattached, fresh, timeout_s, time.monotonic_ns())
        cases.append(case("lifecycle.reattach_continuity", "PASS", "SAME_PRODUCER_AND_ODOMETRY_GENERATION"))
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        cases.append(case("lifecycle.measurements", "INCONCLUSIVE" if isinstance(exc, TimeoutError) else "FAIL",
                          f"{type(exc).__name__}:{exc}"[:180]))
    finally:
        for session in reversed(sessions):
            try:
                await asyncio.wait_for(session.close(), 2)
            except Exception as exc:
                cases.append(case("lifecycle.cleanup", "FAIL", f"{type(exc).__name__}:{exc}"[:180]))
    cases.append(case("lifecycle.blocked_observer_release", "INCONCLUSIVE", "REQUIRES_OBSERVER_FAULT_INJECTION"))
    return await report(robot, "lifecycle", cases, environment=environment)
