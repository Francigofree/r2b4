"""Identity-bound host acknowledgement of released production resources.

A marker is written by the existing supervisor only after the resident has
closed hardware/command inputs and the supervisor has released its own demands.
It says nothing about capture finalization or success of the robot task.
"""
from pathlib import Path

from tools.ros_service_demand import _process_start


def _marker(root, pid, started):
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    return Path(root) / "runtime" / "released_residents" / f"{boot}.{pid}.{started}"


def released(root, pid):
    started = _process_start(pid)
    return started is not None and _marker(root, pid, started).is_file()


def acknowledge(root, pid, started):
    if started is None or _process_start(pid) != started:
        raise RuntimeError("resident identity changed before release acknowledgement")
    marker = _marker(root, pid, started)
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.touch(mode=0o600, exist_ok=False)
