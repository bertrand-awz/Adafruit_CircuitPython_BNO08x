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


class QueueTests(unittest.TestCase):
    def setUp(self):
        self.imu = FakeSensor()
        self.imu.enable_report_queue()

    def test_each_calibrated_report_is_delivered_once_including_sequence_wrap(self):
        self.imu.packets.append(
            packet(
                vector(ACCEL, 255, 256),
                vector(GYRO, 10, 1024, accuracy=1),
                vector(MAG, 31, 48, accuracy=2),
                vector(ACCEL, 0, 1024),
                vector(GYRO, 12, 2560),
            )
        )
        reports = self.imu.read_reports()
        self.assertEqual([r.report_id for r in reports], [ACCEL, GYRO, MAG, ACCEL, GYRO])
        self.assertEqual([r.sequence for r in reports], [255, 10, 31, 0, 12])
        self.assertEqual([r.accuracy for r in reports], [3, 1, 2, 3, 3])
        self.assertEqual([r.values[0] for r in reports], [1, 2, 3, 4, 5])
        self.assertEqual(self.imu.gyro, reports[-1].values)
        self.assertEqual(self.imu.read_reports(), [])

    def test_property_reads_feed_queue_without_replaying_cached_values(self):
        self.imu.packets.append(packet(vector(ACCEL, 9, 512), vector(ACCEL, 10, 512)))
        self.assertEqual(self.imu.acceleration, (2, 0, -2))
        self.assertEqual(self.imu.acceleration, (2, 0, -2))
        polls = self.imu.polls
        self.assertEqual([r.sequence for r in self.imu.read_reports(max_packets=0)], [9, 10])
        self.assertEqual(self.imu.polls, polls)
        self.assertEqual(self.imu.read_reports(), [])

    def test_control_responses_and_other_features_do_not_generate_fake_measurements(self):
        self.imu.packets.extend(
            [
                packet(pack("<BBBHIII", 0xFC, ACCEL, 0, 0, 10000, 0, 0), channel=2),
                packet(vector(6, 8, 512)),  # gravity, not calibrated acceleration
            ]
        )
        self.assertEqual(self.imu.read_reports(max_packets=2), [])
        self.assertEqual(self.imu.acceleration, (0, 0, 0))
        self.assertEqual(self.imu.gravity, (2, 0, -2))

    def test_bounded_queue_tracks_eviction_and_can_be_disabled(self):
        self.imu.enable_report_queue(capacity=2)
        self.imu.packets.append(packet(*(vector(MAG, i, i * 16) for i in range(5))))
        self.assertEqual([r.sequence for r in self.imu.read_reports()], [3, 4])
        self.assertEqual(self.imu.dropped_report_count, 3)
        self.imu.disable_report_queue()
        with self.assertRaises(RuntimeError):
            self.imu.read_reports()
        self.assertEqual(self.imu.magnetic, (4, 0, -4))
        self.imu.enable_report_queue()
        self.assertEqual(self.imu.read_reports(), [])
        self.assertEqual(self.imu.dropped_report_count, 0)

    def test_read_limit_counts_attempts_and_does_not_probe_one_extra_packet(self):
        self.imu.packets.extend([PacketError("bad header"), packet(vector(MAG, 17, 16))])
        self.assertEqual(self.imu.read_reports(), [])
        self.assertEqual(self.imu.polls, 1)
        self.assertEqual(self.imu.read_reports()[0].sequence, 17)
        self.assertEqual(self.imu.polls, 2)

    def test_invalid_limits_are_rejected(self):
        for limit in (-1, 1.5, True, None):
            with self.assertRaises(ValueError):
                self.imu.enable_report_queue(limit)
            with self.assertRaises(ValueError):
                self.imu.read_reports(limit)
        with self.assertRaises(ValueError):
            self.imu.enable_report_queue(0)
