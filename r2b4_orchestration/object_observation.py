"""Invocation-owned observations of the existing generic object tracker."""
import threading
import uuid


class ObjectObservationAdapter:
    capability_names = frozenset({"objects.open", "objects.snapshot", "objects.close"})

    def __init__(self, client_factory, consume):
        self.client_factory, self.consume = client_factory, consume
        self._lock = threading.Lock()
        self._sessions = {}

    @property
    def active(self):
        with self._lock:
            return bool(self._sessions)

    def descriptors(self):
        return {name: {"kind": "action", "supported": True, "available": True, "ready": True,
                       "owner": "object-observation"} for name in self.capability_names}

    def call(self, action, parameters, invocation_id=None):
        owner = invocation_id or "public"
        if action == "objects.open":
            if parameters:
                raise ValueError("objects.open accepts no parameters")
            with self._lock:
                if len(self._sessions) >= 8:
                    raise RuntimeError("OBJECT_SESSION_CAPACITY")
                handle = uuid.uuid4().hex
                self._sessions[handle] = owner, self.client_factory()
            return {"handle": handle}
        if set(parameters) != {"handle"} or not isinstance(parameters["handle"], str):
            raise ValueError("object operation requires its handle")
        with self._lock:
            handle = parameters["handle"]
            entry = self._sessions.get(handle)
            if entry is None or entry[0] != owner:
                raise RuntimeError("OBJECT_SESSION_REVOKED")
            client = entry[1]
            if action == "objects.close":
                del self._sessions[handle]
        if action == "objects.close":
            client.close()
            return {"status": "CLOSED", "cleanup": getattr(client, "cleanup_state", {"state": "CLOSED"})}
        if action != "objects.snapshot":
            raise KeyError(action)
        state = client.snapshot()
        with self._lock:
            if handle not in self._sessions:
                raise RuntimeError("OBJECT_SESSION_REVOKED")
        self.consume(state)
        return state

    def close_invocation(self, invocation_id):
        with self._lock:
            clients = [self._sessions.pop(key)[1] for key, entry in tuple(self._sessions.items())
                       if entry[0] == invocation_id]
        self._close_clients(clients)

    def close(self):
        with self._lock:
            clients = [entry[1] for entry in self._sessions.values()]
            self._sessions.clear()
        self._close_clients(clients)

    @staticmethod
    def _close_clients(clients):
        error = None
        for client in clients:
            try:
                client.close()
            except Exception as exc:
                error = error or exc
        if error is not None:
            raise error
