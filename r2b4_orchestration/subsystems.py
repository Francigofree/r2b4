"""Public lifecycle of the installed mapping/navigation compute owners.

Providers are injected at composition. These operations never start motion or
replace sensor input; readiness remains the installed owner's responsibility.
"""


class SubsystemInterfaceAdapter:
    name = "subsystems"

    def __init__(self, root, services):
        self.root, self.services = root, dict(services)
        self.capability_names = frozenset(f"subsystem.{name}.{operation}"
                                         for name in services for operation in ("status", "start", "stop"))

    def capabilities(self):
        return {name: {"kind": "read" if name.endswith(".status") else "action",
                       "supported": True, "available": True, "ready": True,
                       "description": "Independent compute owner lifecycle; active consumers retain their demand.",
                       "parameters": {}}
                for name in self.capability_names}

    @property
    def read_capability_names(self):
        return frozenset(name for name in self.capability_names if name.endswith(".status"))

    @staticmethod
    def _state(name, state):
        return {"schema": "R2B4_SUBSYSTEM_STATE_V1", "name": name,
                "running": state.get("running") is True, "state": state.get("state", "UNKNOWN"),
                "ready": state.get("ready", state.get("running") is True and state.get("state") == "RUNNING"),
                "in_use": state.get("in_use", False), "consumers": state.get("consumers")}

    def read(self, resource):
        _, name, operation = resource.split(".")
        if operation != "status":
            raise KeyError(resource)
        return self._state(name, self.services[name].status(self.root))

    def execute(self, action, **parameters):
        if parameters:
            raise ValueError("subsystem lifecycle accepts no parameters")
        _, name, operation = action.split(".")
        if operation not in {"start", "stop"}:
            raise KeyError(action)
        return self._state(name, getattr(self.services[name], operation)(self.root))
