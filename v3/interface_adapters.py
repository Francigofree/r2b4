"""Static composition of thin RobotInterface adapters.

This is host-side composition only. It owns no runtime/control authority and
stores no registry or duplicated robot state.
"""

from __future__ import annotations

from pathlib import Path

from r2b4_perception.camera import CameraInterfaceAdapter
from v3.adapters.operator import OperatorInterfaceAdapter
from v3.adapters.system import SystemInterfaceAdapter
from v3.adapters.v3_control import V3ControlInterfaceAdapter
from v3.adapters.motion_interface import MotionInterfaceAdapter


def build_adapters(controller: object, root: Path) -> tuple[object, ...]:
    """Build the live RobotInterface adapter set from the canonical adapters."""
    from r2b4_orchestration.subsystems import SubsystemInterfaceAdapter
    from r2b4_orchestration.measurements import MeasurementInterfaceAdapter
    from tools import slam_toolbox, nav2_planner, following_server

    return (
        V3ControlInterfaceAdapter(controller),
        MotionInterfaceAdapter(controller),
        MeasurementInterfaceAdapter(root),
        OperatorInterfaceAdapter(controller),
        CameraInterfaceAdapter(controller),
        SystemInterfaceAdapter(root),
        SubsystemInterfaceAdapter(root, {"mapping": slam_toolbox, "navigation": nav2_planner,
                                         "following": following_server}),
    )


__all__ = ["build_adapters"]
