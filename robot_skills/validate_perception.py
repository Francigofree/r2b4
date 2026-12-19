"""Original detector frames and independent observation demands; no motion."""
import asyncio
import time

from r2b4_orchestration.system_validation import case, report, unsupported, validation_timeout


async def _progress(observer, baseline, timeout_s, *, after_ns=0):
    deadline = asyncio.get_running_loop().time() + timeout_s
    while True:
        state = await asyncio.wait_for(observer.status(), timeout_s)
        if state.get("owner_generation") != baseline.get("owner_generation"):
            raise ValueError("VISION_GENERATION_CHANGED")
        if state.get("status") != "READY":
            raise ValueError("OBSERVER_" + str(state.get("status")))
        fields = ("source_sequence", "source_frame_sequence", "last_measurement_monotonic_ns")
        if (state.get("clock_domain") == "host_monotonic" and state.get("measurement_state") == "FRESH"
                and state.get("owner_generation") and state.get("geometry_state") == "VALID"
                and all(type(state.get(k)) is int and type(baseline.get(k)) is int
                        and state[k] > baseline[k] for k in fields)
                and state["last_measurement_monotonic_ns"] > after_ns
                and type(state.get("completed_monotonic_ns")) is int
                and state["last_measurement_monotonic_ns"] <= state["completed_monotonic_ns"] <= state["monotonic_ns"]):
            return state
        if asyncio.get_running_loop().time() >= deadline:
            raise TimeoutError("NO_FRESH_ORIGINAL_FRAME_PROGRESS")
        await asyncio.sleep(.05)


async def run(robot, *, environment="offline", timeout_s=5):
    timeout_s = validation_timeout(timeout_s)
    catalog = await robot.capabilities()
    descriptor = catalog.get("capabilities", {}).get("observe.open", {})
    if descriptor.get("environment") != environment or descriptor.get("supported") is not True:
        return await unsupported(robot, "perception", "perception.selected_environment_unavailable", environment=environment)
    cases, sessions = [], []
    try:
        for _ in range(2):
            observer = robot.observe(ready_timeout_s=timeout_s)
            await observer.__aenter__()
            sessions.append(observer)
        first, peer = sessions
        if first.handle == peer.handle:
            raise ValueError("OBSERVERS_SHARE_HANDLE")
        baseline = await first.status()
        peer_before = await peer.status()
        if not baseline.get("owner_generation") or peer_before.get("owner_generation") != baseline["owner_generation"]:
            raise ValueError("VISION_GENERATION_MISMATCH")
        fresh = await _progress(first, baseline, timeout_s)
        cases.append(case("perception.original_frame_progress", "PASS", "FRESH_CALIBRATED_DETECTOR_MEASUREMENT",
                          generation=fresh["owner_generation"], source_frame_sequence=fresh["source_frame_sequence"]))
        await asyncio.wait_for(first.close(), 2)
        cases.append(case("perception.own_release", "PASS", "OWN_OBSERVER_CLOSED"))
        after_ns = time.monotonic_ns()
        peer_baseline = await peer.status()
        if peer_baseline.get("owner_generation") != baseline["owner_generation"]:
            raise ValueError("VISION_RESTARTED_ON_RELEASE")
        fresh = await _progress(peer, peer_baseline, timeout_s, after_ns=after_ns)
        await _progress(peer, fresh, timeout_s, after_ns=after_ns)
        cases.append(case("perception.consumer_isolation", "PASS", "PEER_RECEIVED_NEW_FRAMES_AFTER_RELEASE"))
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        cases.append(case("perception.observation", "INCONCLUSIVE" if isinstance(exc, TimeoutError) else "FAIL",
                          f"{type(exc).__name__}:{exc}"[:180]))
    finally:
        for observer in reversed(sessions):
            try:
                await asyncio.wait_for(observer.close(), 2)
            except Exception as exc:
                cases.append(case("perception.cleanup", "FAIL", f"{type(exc).__name__}:{exc}"[:180]))
    cases.extend([case("perception.calibrated_pixels", "INCONCLUSIVE", "DETECTOR_METADATA_ONLY"),
                  case("perception.target_loss_epoch", "INCONCLUSIVE", "REQUIRES_INJECTED_TARGET_CASE")])
    return await report(robot, "perception", cases, environment=environment)
