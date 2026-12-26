"""SLAM/Nav2 consumer demand, always under the service's command.lock.

No polling daemon or motion authority. Dead consumers are pruned on the next
lifecycle operation; an unrecognized existing service is treated as manual.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile
import uuid


def _process_start(pid):
    try:
        value = Path(f"/proc/{pid}/stat").read_text()
        fields = value[value.rfind(")") + 2:].split()
        return None if fields[0] == "Z" else fields[19]
    except (OSError, IndexError):
        return None


def _identity(state):
    return [state.get("pid"), state.get("process_start")]


def _load(paths, state, *, prune=True):
    path = paths["work"] / "demand.json"
    try:
        if path.stat().st_size > 32_768:
            raise ValueError("ROS service demand exceeded its bound")
        demand = json.loads(path.read_text())
    except FileNotFoundError:
        demand = {}
    if demand.get("identity") != _identity(state):
        demand = {"identity": _identity(state), "manual": state.get("running") is True, "consumers": {}}
    if prune:
        _prune(demand)
    return demand


def _prune(demand):
    demand["consumers"] = {token: consumer for token, consumer in demand["consumers"].items()
                           if type(consumer.get("pid")) is int and consumer["pid"] > 0
                           and isinstance(consumer.get("process_start"), str) and consumer["process_start"]
                           and _process_start(consumer["pid"]) == consumer["process_start"]}


def _save(paths, demand):
    paths["work"].mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=paths["work"], prefix=".demand-", delete=False) as stream:
        temporary = Path(stream.name)
        json.dump(demand, stream, allow_nan=False, separators=(",", ":"))
    try:
        os.replace(temporary, paths["work"] / "demand.json")
    finally:
        temporary.unlink(missing_ok=True)


def acquire(paths, status, start, stop, *, consumer_pid=None, consumer_process_start=None, cancelled=None):
    if cancelled is not None and cancelled():
        raise RuntimeError("ROS consumer revoked before startup")
    before = status()
    demand = _load(paths, before)
    if len(demand["consumers"]) >= 32:
        raise RuntimeError("ROS service consumer bound reached")
    pid = os.getpid() if consumer_pid is None else consumer_pid
    if type(pid) is not int or pid <= 0:
        raise ValueError("ROS consumer PID must be a positive integer")
    process_start = _process_start(pid)
    if process_start is None or consumer_process_start is not None and consumer_process_start != process_start:
        raise RuntimeError("ROS consumer identity unavailable")
    current = start()
    if _identity(current) != demand["identity"]:
        demand = {"identity": _identity(current), "manual": False, "consumers": {}}
    # A navigation request retains one demand for the resident input consumer,
    # even across multiple skills. Ordinary acquire calls keep distinct tokens.
    token = next((token for token, owner in demand["consumers"].items()
                  if consumer_pid is not None and owner == {"pid": pid, "process_start": process_start}), uuid.uuid4().hex)
    demand["consumers"][token] = {"pid": pid, "process_start": process_start}
    try:
        if cancelled is not None and cancelled():
            raise RuntimeError("ROS consumer revoked during startup")
        if _process_start(pid) != process_start:
            raise RuntimeError("ROS consumer exited during startup")
        _save(paths, demand)
    except BaseException:
        if before.get("running") is not True:
            stop()
        raise
    return {"token": token, "identity": demand["identity"], "state": current}


def release(paths, lease, status, stop):
    current = status()
    demand = _load(paths, current)
    if lease.get("identity") != demand["identity"] or lease.get("token") not in demand["consumers"]:
        return current
    del demand["consumers"][lease["token"]]
    if not demand["manual"] and not demand["consumers"]:
        current = stop()
    # Preserve the last token when shutdown fails, so cleanup can be retried.
    _save(paths, demand)
    return current


def release_consumer(paths, pid, process_start, status, stop):
    current = status()
    demand = _load(paths, current, prune=False)
    matching = [token for token, owner in demand["consumers"].items()
                if owner == {"pid": pid, "process_start": process_start}]
    if not matching:
        return current
    for token in matching:
        del demand["consumers"][token]
    _prune(demand)
    if not demand["manual"] and not demand["consumers"]:
        current = stop()
    _save(paths, demand)
    return current


def manual_start(paths, start):
    current = start()
    demand = _load(paths, current)
    demand["manual"] = True
    _save(paths, demand)
    return current


def manual_stop(paths, status, stop):
    current = status()
    demand = _load(paths, current)
    demand["manual"] = False
    _save(paths, demand)
    if demand["consumers"]:
        return {**current, "in_use": True, "consumers": len(demand["consumers"])}
    return stop()
