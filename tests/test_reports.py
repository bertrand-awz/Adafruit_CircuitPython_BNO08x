# SPDX-FileCopyrightText: 2027 BNO08x contributors
#
# SPDX-License-Identifier: MIT

"""Exercise SHTP packets without opening a hardware bus."""

import unittest
from struct import pack

from adafruit_bno08x import (
    BNO08X,
    Packet,
    PacketError,
)
from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER as ACCEL,
)
from adafruit_bno08x import (
    BNO_REPORT_GYROSCOPE as GYRO,
)
from adafruit_bno08x import (
    BNO_REPORT_MAGNETOMETER as MAG,
)


def packet(*reports, channel=3, sequence=42):
    """Build a packet with a sequence number independent of its reports."""
    payload = b"".join(reports)
    return Packet(bytearray(pack("<HBB", len(payload) + 4, channel, sequence) + payload))


def vector(report_id, sequence, x, *, delay=0, accuracy=3):
    status = (delay >> 8) << 2 | accuracy
    return pack("<BBBBhhh", report_id, sequence, status, delay & 255, x, 0, -x)


class FakeSensor(BNO08X):
    def initialize(self):
        self.packets = []
        self.polls = 0

    @property
    def _data_ready(self):
        self.polls += 1
        return bool(self.packets)

    def _send_me_command(self, subcommand_params):
        pass  # The status property normally sends a calibration query first.

    def _read_packet(self):
        result = self.packets.pop(0)
        if isinstance(result, PacketError):
            raise result
        return result


class BatchTests(unittest.TestCase):
    def setUp(self):
        self.imu = FakeSensor()

    def test_latest_reading_and_magnetic_accuracy_follow_wire_order(self):
        self.imu.packets.append(
            packet(
                vector(ACCEL, 255, 256),
                vector(MAG, 7, 16, accuracy=1),
                vector(ACCEL, 0, 512),
                vector(MAG, 8, 48, accuracy=2),
            )
        )
        self.assertEqual(self.imu.acceleration, (2.0, 0.0, -2.0))
        self.assertEqual(self.imu.magnetic, (3.0, 0.0, -3.0))
        self.assertEqual(self.imu.calibration_status, 2)

    def test_truncated_batch_cannot_leak_into_the_next_packet(self):
        self.imu.packets.append(packet(vector(ACCEL, 0, 256), b"\x02"))
        with self.assertRaisesRegex(RuntimeError, "Unprocessable Batch"):
            _ = self.imu.acceleration
        self.imu.packets.append(packet(vector(GYRO, 0, 512)))
        self.assertEqual(self.imu.gyro, (1.0, 0.0, -1.0))
        with self.assertRaisesRegex(RuntimeError, "No accel report"):
            _ = self.imu.acceleration
