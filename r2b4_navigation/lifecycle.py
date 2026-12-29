"""Read-only readiness of the one external Nav2 lifecycle manager."""
from __future__ import annotations

import time


class Nav2LifecycleMonitor:
    """One bounded asynchronous query; no lifecycle transition authority.

    The manager owns configure/activate/deactivate and bonds. The existing
    process supervisor owns process termination. Loss of manager readiness
    closes the bridge, so an old successful startup cannot authorize proposals.
    """

    POLL_NS = 500_000_000
    RESPONSE_TIMEOUT_NS = 1_000_000_000
    FRESHNESS_NS = 1_500_000_000
    STARTUP_TIMEOUT_NS = 25_000_000_000

    def __init__(self, node, started_ns, *, service_type=None, monotonic_ns=time.monotonic_ns,
                 manager="navigation"):
        if service_type is None:
            from std_srvs.srv import Trigger
            service_type = Trigger
        self._service_type = service_type
        if manager not in {"navigation", "following"}:
            raise ValueError("unsupported navigation lifecycle manager")
        self._client = node.create_client(service_type, f"/lifecycle_manager_{manager}/is_active")
        # Process/ROS construction is bounded by the supervisor. The manager's
        # convergence window starts only once this monitor can actually poll.
        self._started_ns = None
        self._future = None
        self._requested_ns = 0
        self._checked_ns = 0
        self._active = False
        self._ever_active = False
        self._last_poll_ns = None
        self._max_poll_gap_ns = 0
        self._timeouts = 0
        self._late_completed = 0
        self._monotonic_ns = monotonic_ns
        self._completed_ns = None

    def _completed(self, future):
        if future is self._future:
            self._completed_ns = self._monotonic_ns()

    def snapshot(self, now_ns):
        """Fixed scalar evidence; no extra ROS query, queue or control payload."""
        return {"query_requested_ns": self._requested_ns,
                "startup_started_ns": self._started_ns,
                "startup_deadline_ns": (None if self._started_ns is None else
                                        self._started_ns+self.STARTUP_TIMEOUT_NS),
                "last_response_checked_ns": self._checked_ns,
                "last_response_age_ns": None if not self._checked_ns else now_ns-self._checked_ns,
                "query_pending": self._future is not None,
                "query_done": self._future is not None and self._future.done(),
                "query_timeouts": self._timeouts,
                "late_completed_queries": self._late_completed,
                "max_poll_gap_ns": self._max_poll_gap_ns,
                "active": self._active}

    def poll(self, now_ns):
        if self._started_ns is None:
            self._started_ns = self._last_poll_ns = now_ns
        self._max_poll_gap_ns = max(self._max_poll_gap_ns, now_ns-self._last_poll_ns)
        self._last_poll_ns = now_ns
        if self._future is not None:
            completed_ns = self._completed_ns
            if (self._future.done() and completed_ns is not None
                    and self._requested_ns <= completed_ns < self._requested_ns+self.RESPONSE_TIMEOUT_NS
                    and completed_ns <= now_ns):
                try:
                    response = self._future.result()
                except Exception as exc:
                    raise RuntimeError("NAV2_LIFECYCLE_QUERY_FAILED") from exc
                self._future = None
                self._active = response is not None and response.success is True
                # Delayed polling cannot refresh the original response time.
                self._checked_ns = completed_ns
                if self._ever_active and not self._active:
                    raise RuntimeError("NAV2_LIFECYCLE_INACTIVE")
                self._ever_active |= self._active
            elif now_ns-self._requested_ns >= self.RESPONSE_TIMEOUT_NS:
                self._timeouts += 1
                self._late_completed += int(self._future.done())
                self._client.remove_pending_request(self._future)
                self._future.cancel()
                self._future = None
        if self._ever_active and now_ns-self._checked_ns >= self.FRESHNESS_NS:
            raise RuntimeError("NAV2_LIFECYCLE_STATUS_STALE")
        if not self._ever_active and now_ns-self._started_ns >= self.STARTUP_TIMEOUT_NS:
            raise RuntimeError("NAV2_LIFECYCLE_STARTUP_TIMEOUT")
        if self._future is None and now_ns-self._requested_ns >= self.POLL_NS:
            if self._client.service_is_ready():
                self._requested_ns = now_ns
                self._completed_ns = None
                self._future = self._client.call_async(self._service_type.Request())
                self._future.add_done_callback(self._completed)
        return self._active
