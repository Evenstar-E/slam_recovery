"""Identify a missing LiDAR slot from already received sensor timestamps."""
from statistics import median


CALIBRATION_NS = 31_000_000_000


class ScanGap:
    def __init__(self):
        self.origin_ns = None
        self.previous_ns = None
        self.intervals_ns = []
        self.period_ns = None
        self.first_eligible_ns = None

    def observe(self, stamp_ns):
        previous = self.previous_ns
        self.previous_ns = stamp_ns
        if previous is None:
            self.origin_ns = stamp_ns
            return None
        interval = stamp_ns - previous
        if interval <= 0:
            raise ValueError(f"Non-increasing LiDAR timestamps: {previous}, {stamp_ns}")
        if stamp_ns < self.origin_ns + CALIBRATION_NS:
            self.intervals_ns.append(interval)
            return None
        if self.period_ns is None:
            self.period_ns = int(median(self.intervals_ns))
            self.first_eligible_ns = stamp_ns
        # The midpoint between one and two sensor periods separates their nominal slots.
        slots = (2 * interval + self.period_ns) // (2 * self.period_ns)
        if slots > 1:
            return dict(previous_scan_ns=previous, alarm_scan_ns=stamp_ns,
                        estimated_onset_ns=previous + self.period_ns, estimated_missing=slots - 1)
