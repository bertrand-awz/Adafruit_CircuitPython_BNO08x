# SPDX-FileCopyrightText: 2027 BNO08x contributors
#
# SPDX-License-Identifier: MIT

"""Feed a complete SHTP transfer through the real I2C adapter and BusDevice."""

import unittest
from struct import pack
from unittest.mock import patch

from adafruit_bno08x import BNO08X
from adafruit_bno08x.i2c import BNO08X_I2C


class _ReplayBus:
    """Repeat the SHTP header on each read until the full packet is consumed."""

    def __init__(self):
        self.locked = False
        self.reads = []
        # Transport sequence 99. Base 30 ticks. Gyro sequence 254, then 255.
        payload = bytes.fromhex(
            "fb 1e 00 00 00 02 fe 03 00  00 02 00 fe 00 00 02 ff 02 0a  00 04 00 fc 00 00"
        )
        self.payload = pack("<HBB", 4 + len(payload), 3, 99) + payload

    def try_lock(self):
        self.locked = True
        return True

    def unlock(self):
        self.locked = False

    def writeto(self, address, data):
        if not self.locked or address != 0x4A or data:
            raise AssertionError("Unexpected bus write")

    def readfrom_into(self, address, buf, *, start, end):
        if not self.locked or address != 0x4A:
            raise AssertionError("Unexpected bus read")
        size = end - start
        self.reads.append(size)
        buf[start:end] = self.payload[:size]
        if size == len(self.payload):
            self.payload = bytes(4)


class I2CReportsTests(unittest.TestCase):
    def setUp(self):
        self.bus = _ReplayBus()
        with patch.object(BNO08X, "initialize"):
            self.imu = BNO08X_I2C(self.bus)

    def test_host_reference_is_captured_once_before_packet_transfer(self):
        def host_clock():
            self.assertEqual(self.bus.reads, [4])
            return 123_000_000

        self.imu.enable_report_queue()
        with patch("adafruit_bno08x.time.monotonic_ns", side_effect=host_clock) as clock:
            readings = self.imu.read_reports()
            clock.assert_called_once_with()
        self.assertEqual([r.timestamp_ns for r in readings], [120_000_000, 121_000_000])
        self.assertEqual([r.timestamp_source for r in readings], ["sh2_poll", "sh2_poll"])
        self.assertEqual([r.sequence for r in readings], [254, 255])
        self.assertEqual(self.imu.gyro, (2, -2, 0))
        self.assertEqual(readings[0].values, (1, -1, 0))
        self.assertFalse(self.bus.locked)
        self.assertEqual(self.imu.read_reports(), [])

    def test_interrupt_is_matched_to_packet_not_to_individual_reads(self):
        with patch("adafruit_bno08x.time.monotonic_ns", return_value=150_000_000):
            self.imu.enable_report_queue(
                interrupt_timestamp_ns=lambda chan, seq: {(3, 99): 120_000_000}[(chan, seq)]
            )
            self.assertEqual(self.imu.gyro, (2, -2, 0))
            reports = self.imu.read_reports(0)
        self.assertEqual([r.timestamp_ns for r in reports], [117_000_000, 118_000_000])
        self.assertEqual(reports[0].timestamp_source, "sh2_interrupt")

    def test_existing_properties_do_not_require_nanosecond_clock(self):
        with patch("adafruit_bno08x.time.monotonic_ns", side_effect=AssertionError):
            self.assertEqual(self.imu.gyro, (2, -2, 0))
        with self.assertRaises(RuntimeError):
            self.imu.read_reports()
