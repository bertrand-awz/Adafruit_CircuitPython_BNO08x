# SPDX-FileCopyrightText: 2027 BNO08x contributors
#
# SPDX-License-Identifier: MIT
"""Optional stream of individual calibrated BNO08x measurements."""

import time
from collections import namedtuple

from . import BNO_REPORT_ACCELEROMETER, BNO_REPORT_GYROSCOPE, BNO_REPORT_MAGNETOMETER

_SENSOR_IDS = (BNO_REPORT_ACCELEROMETER, BNO_REPORT_GYROSCOPE, BNO_REPORT_MAGNETOMETER)

SensorReport = namedtuple(
    "SensorReport",
    ["report_id", "sequence", "accuracy", "values", "timestamp_ns", "timestamp_source"],
)
"""An immutable individual measurement, including its sensor sequence and timing."""


class _ReportQueue:
    """Bound memory usage without keeping references to packet buffers."""

    def __init__(self, capacity):
        if isinstance(capacity, bool) or not isinstance(capacity, int) or capacity < 1:
            raise ValueError("capacity must be a positive integer")
        if not hasattr(time, "monotonic_ns"):
            raise NotImplementedError("Report buffering requires time.monotonic_ns()")
        self.capacity = capacity
        self.pending = []
        self.dropped = 0

    def start_packet(self, host_ns):
        self._host_ns = time.monotonic_ns() if host_ns is None else host_ns

    def record(self, data, values):
        report_id = data[0]
        if report_id not in _SENSOR_IDS:
            return
        report = SensorReport(report_id, data[1], data[2] & 3, values, self._host_ns, "host")
        if len(self.pending) == self.capacity:
            self.pending.pop(0)
            self.dropped += 1
        self.pending.append(report)

    def drain(self):
        reports = self.pending
        self.pending = []
        return reports
