"""Localization loss and bounded runtime recovery using the host intent boundary.

This owner never resumes the old task. Host replacement revokes the existing
intent before canonical runtime STOP/start; user STOP invalidates the recovery.
"""
import threading


class RelocationTrigger:
    def __init__(self):
        self.epoch = None
        self.localized = False
        self.last_scan_ns = self.suspected_ns = None
        self.requested = False

    def observe(self, status, runtime_pid, slam_status):
        bridge = slam_status.get('bridge') or {}
        search = bridge.get('global_localization') or {}
        epoch = runtime_pid, search.get('started_ns')
        if epoch != self.epoch:
            self.__init__()
            self.epoch = epoch
        if self.requested or search.get('enabled') is not True:
            return None
        if search.get('state') == 'READY':
            self.localized = True
        if self.localized and search.get('relocation_required'):
            self.requested = True
            return 'SCAN_MAP_MISMATCH'
        if not self.localized:
            return None
        quality = (status.get('estimate') or {}).get('localization_quality') or {}
        scan = quality.get('relative_interval_end_ns')
        if type(scan) is not int or self.last_scan_ns is not None and scan <= self.last_scan_ns:
            return None
        self.last_scan_ns = scan
        fresh = all(type(quality.get(k)) is int and 0 <= quality[k] < 300_000_000
                    for k in ('encoder_age_ns', 'imu_age_ns', 'lidar_age_ns'))
        mismatch = quality.get('relative_interval_translation_error_m')
        handling = (quality.get('slip_suspected') is True or quality.get('pose_discontinuity') is True
                    or type(mismatch) in (float, int) and mismatch > .2)
        if not fresh or not handling:
            self.suspected_ns = None
        elif self.suspected_ns is None:
            self.suspected_ns = scan
        elif scan-self.suspected_ns >= 1_000_000_000:
            self.requested = True
            return 'LOCAL_MOTION_INCONSISTENT'
        return None


class RelocationRecovery:
    def __init__(self, interface, *, replace_intent, generation):
        self.interface = interface
        self.replace_intent, self.generation = replace_intent, generation
        self.trigger = RelocationTrigger()
        self.state = {"state": "IDLE", "reason": None}
        self.search = None
        self._thread = None

    @property
    def active(self):
        return self.state["state"] in {"STOPPING", "RESTARTING", "GLOBAL_SEARCH"}

    def snapshot(self):
        return {"search": self.search, "recovery": dict(self.state)}

    def observe(self, status, runtime_pid, slam_status):
        self.search = (slam_status.get("bridge") or {}).get("global_localization")
        search = self.search or {}
        if self.state["state"] == "GLOBAL_SEARCH" and runtime_pid != self.state.get("runtime_pid"):
            if search.get("state") == "READY":
                self.state.update(state="READY", recovered_runtime_pid=runtime_pid)
            elif search.get("state") == "FAILED":
                self.state.update(state="FAILED", error=search.get("error"))
        expected_generation = self.generation()
        reason = self.trigger.observe(status, runtime_pid, slam_status) if not self.active and type(runtime_pid) is int else None
        if reason:
            self.state = {"state": "STOPPING", "reason": reason, "runtime_pid": runtime_pid}
            self._thread = threading.Thread(target=self.recover, args=(runtime_pid, expected_generation, reason),
                                            name="localization-recovery", daemon=True)
            self._thread.start()

    def recover(self, expected_pid, expected_generation, reason):
        try:
            if self.interface.read("operator.status").get("runtime_pid") != expected_pid:
                self.state["state"] = "SUPERSEDED"
                return
            generation = self.replace_intent("ROBOT_RELOCATED:" + reason,
                                              expected_generation=expected_generation)
            if generation is None:
                self.state["state"] = "CANCELLED"
                return
            with self.interface.controller.operator_transition():
                if generation != self.generation():
                    self.state["state"] = "CANCELLED"
                    return
                current = self.interface.read("operator.status")
                if current.get("runtime_pid") != expected_pid:
                    self.state["state"] = "SUPERSEDED"
                    return
                recording = {"capture_mode": current.get("capture_mode"),
                             "capture_hz": current.get("capture_hz")}
                self.interface.execute("operator.runtime.stop")
                if generation != self.generation():
                    self.state["state"] = "CANCELLED"
                    return
                self.state["state"] = "RESTARTING"
                self.interface.execute("operator.runtime.start", **recording)
                self.state["state"] = (
                    "GLOBAL_SEARCH" if generation == self.generation() else "CANCELLED")
        except Exception as exc:
            self.state.update(state="FAILED", error=str(exc)[:256])

