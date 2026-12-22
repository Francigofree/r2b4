"""Detect loss of geometric localization; the host owns STOP and recovery."""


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
