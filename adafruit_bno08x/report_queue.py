# SPDX-FileCopyrightText: 2027 BNO08x contributors
#
# SPDX-License-Identifier: MIT
"""Optional stream of individual calibrated BNO08x measurements."""

import time
from collections import namedtuple
from struct import unpack_from

from . import (
    _BASE_TIMESTAMP,
    _TIMESTAMP_REBASE,
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_MAGNETOMETER,
)

_TICK_NS = 100_000
_BASE_OVERFLOW = 0x7FFFFFFF

_SENSOR_IDS = (BNO_REPORT_ACCELEROMETER, BNO_REPORT_GYROSCOPE, BNO_REPORT_MAGNETOMETER)

SensorReport = namedtuple(
    "SensorReport",
    ["report_id", "sequence", "accuracy", "values", "timestamp_ns", "timestamp_source"],
)
"""An immutable individual measurement, including its sensor sequence and timing."""


class _ReportQueue:
    """Bound memory usage without keeping references to packet buffers."""

    def __init__(self, capacity, interrupt_timestamp_ns):
        if isinstance(capacity, bool) or not isinstance(capacity, int) or capacity < 1:
            raise ValueError("capacity must be a positive integer")
        if not hasattr(time, "monotonic_ns"):
            raise NotImplementedError("Report buffering requires time.monotonic_ns()")
        if interrupt_timestamp_ns is not None and not callable(interrupt_timestamp_ns):
            raise TypeError("interrupt_timestamp_ns must be callable")
        self._interrupt_timestamp_ns = interrupt_timestamp_ns
        self.capacity = capacity
        self.pending = []
        self._latest_ns = {}
        self.dropped = 0

    def start_packet(self, header, host_ns):
        # SH-2 section 7.2. A missing reference cannot inherit another batch's base.
        self._offset_ticks = None
        self._host_ns = time.monotonic_ns() if host_ns is None else host_ns
        edge_ns = None
        if self._interrupt_timestamp_ns is not None:
            edge_ns = self._interrupt_timestamp_ns(header.channel_number, header.sequence_number)
        if edge_ns is None:
            self._reference_ns = self._host_ns
            self._source = "sh2_poll"
        else:
            if isinstance(edge_ns, bool) or not isinstance(edge_ns, int) or edge_ns < 0:
                raise ValueError("HINT timestamp must be a non-negative integer or None")
            self._reference_ns = edge_ns
            self._source = "sh2_interrupt"

    def update_timebase(self, data):
        report_id = data[0]
        if report_id == _BASE_TIMESTAMP:
            delta = unpack_from("<i", data, 1)[0]
            self._offset_ticks = None if delta == _BASE_OVERFLOW else -delta
        elif report_id == _TIMESTAMP_REBASE:
            if self._offset_ticks is not None:
                self._offset_ticks += unpack_from("<i", data, 1)[0]

    def record(self, data, values):
        """Buffer a calibrated report and return whether to refresh its cached value."""
        report_id = data[0]
        if report_id not in _SENSOR_IDS:
            return True
        timestamp, source = self._timestamp(data)
        self._insert(SensorReport(report_id, data[1], data[2] & 3, values, timestamp, source))
        if timestamp < self._latest_ns.get(report_id, -1):
            return False
        self._latest_ns[report_id] = timestamp
        return True

    def _timestamp(self, data):
        if self._offset_ticks is not None:
            # Six high delay bits share the status byte with two accuracy bits.
            delay = ((data[2] & 0xFC) << 6) | data[3]
            timestamp = self._reference_ns + (self._offset_ticks + delay) * _TICK_NS
            if timestamp >= 0:
                return timestamp, self._source
        return self._host_ns, "host"

    def _insert(self, report):
        # Wake and normal batches can overlap. Keep equal timestamps in wire order.
        index = len(self.pending)
        while index and self.pending[index - 1].timestamp_ns > report.timestamp_ns:
            index -= 1
        if len(self.pending) == self.capacity:
            self.dropped += 1
            if index == 0:
                return
            self.pending.pop(0)
            index -= 1
        self.pending.insert(index, report)

    def drain(self):
        reports = self.pending
        self.pending = []
        return reports
