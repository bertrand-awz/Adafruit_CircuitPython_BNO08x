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


def base(ticks):
    return pack("<Bi", 0xFB, ticks)


def rebase(ticks):
    return pack("<Bi", 0xFA, ticks)


class TimestampTests(unittest.TestCase):
    def setUp(self):
        self.imu = FakeSensor()
        self.interrupts = []

        def interrupt(channel, sequence):
            self.interrupts.append((channel, sequence))
            return 5_000_000_000

        self.imu.enable_report_queue(interrupt_timestamp_ns=interrupt)

    def test_datasheet_example_recovers_sample_times_from_one_interrupt(self):
        # BNO08x datasheet section 1.3.5.3, Figure 1-36.
        self.imu.packets.append(
            packet(base(120), vector(ACCEL, 3, 0), vector(GYRO, 4, 0, delay=17))
        )
        a, g = self.imu.read_reports()
        self.assertEqual(self.interrupts, [(3, 42)])
        self.assertEqual(a.timestamp_ns, 4_988_000_000)
        self.assertEqual(g.timestamp_ns, 4_989_700_000)
        self.assertEqual(g.timestamp_source, "sh2_interrupt")

    def test_sh2_manual_example_and_signed_rebases(self):
        # SH-2 section 7.2.2. T = 5 s, base = 4 s, rebase = 1.5 s, delay = 1 s.
        self.imu.packets.append(
            packet(
                base(40000),
                rebase(15000),
                vector(GYRO, 9, 0, delay=10000, accuracy=2),
                rebase(-200),
                vector(GYRO, 10, 0, delay=0x3FFF, accuracy=1),
                channel=4,
                sequence=253,
            )
        )
        a, b = self.imu.read_reports()
        self.assertEqual(self.interrupts, [(4, 253)])
        self.assertEqual((a.timestamp_ns, a.accuracy), (3_500_000_000, 2))
        self.assertEqual((b.timestamp_ns, b.accuracy), (4_118_300_000, 1))

    def test_signed_base_and_new_reference_replace_previous_offset(self):
        self.imu.packets.append(packet(base(-5), vector(ACCEL, 5, 0), base(25), vector(MAG, 99, 0)))
        reports = self.imu.read_reports()
        self.assertEqual([r.timestamp_ns for r in reports], [4_997_500_000, 5_000_500_000])

    def test_unavailable_interrupt_uses_one_poll_time_for_the_batch(self):
        self.imu.enable_report_queue(interrupt_timestamp_ns=lambda *_: None)
        self.imu._handle_packet(
            packet(base(50), vector(MAG, 1, 16), vector(ACCEL, 7, 256, delay=20)),
            host_ns=20_000_000,
        )
        a, b = self.imu.read_reports(0)
        self.assertEqual((a.timestamp_ns, b.timestamp_ns), (15_000_000, 17_000_000))
        self.assertEqual(a.timestamp_source, "sh2_poll")

    def test_absent_overflowed_or_impossible_base_falls_back_to_host_time(self):
        for timing in (b"", rebase(12), base(0x7FFFFFFF) + rebase(5), base(60000)):
            self.imu._handle_packet(packet(base(100), vector(GYRO, 1, 0)), host_ns=6_000_000_000)
            self.imu._handle_packet(packet(timing, vector(ACCEL, 2, 0)), host_ns=7_000_000_000)
            _, sample = self.imu.read_reports(0)
            self.assertEqual(
                (sample.timestamp_ns, sample.timestamp_source), (7_000_000_000, "host")
            )

    def test_chronological_drain_across_overlapping_batches_preserves_ties(self):
        self.imu.packets.extend(
            [
                packet(base(100), vector(ACCEL, 11, 0, delay=35), vector(MAG, 2, 0, delay=10)),
                packet(base(150), vector(GYRO, 3, 0, delay=60), channel=4),
            ]
        )
        reports = self.imu.read_reports(2)
        self.assertEqual([r.report_id for r in reports], [MAG, GYRO, ACCEL])
        self.assertEqual(reports[0].timestamp_ns, reports[1].timestamp_ns)
        self.assertLess(reports[1].timestamp_ns, reports[2].timestamp_ns)

    def test_overflow_keeps_newest_even_if_older_packet_arrives_last(self):
        self.imu.enable_report_queue(capacity=2)
        for seq, delta in enumerate((20, 10, 60, 15)):
            self.imu._handle_packet(packet(base(delta), vector(MAG, seq, 0)), host_ns=100_000_000)
        self.assertEqual([r.sequence for r in self.imu.read_reports(0)], [3, 1])
        self.assertEqual(self.imu.dropped_report_count, 2)

    def test_late_reports_are_delivered_but_do_not_rewind_the_cache(self):
        self.imu.packets.append(packet(base(10), vector(MAG, 7, 32, accuracy=3)))
        newest = self.imu.read_reports()[0]
        self.imu.packets.append(packet(base(20), vector(MAG, 6, 16, accuracy=1), channel=4))
        delayed = self.imu.read_reports()[0]
        self.assertLess(delayed.timestamp_ns, newest.timestamp_ns)
        self.assertEqual(delayed.values, (1, 0, -1))
        self.assertEqual(self.imu.magnetic, newest.values)
        self.assertEqual(self.imu.calibration_status, 3)

    def test_invalid_interrupt_sources_are_rejected(self):
        with self.assertRaises(TypeError):
            self.imu.enable_report_queue(interrupt_timestamp_ns=3)
        for value in (True, -1, 1.75):
            self.imu.enable_report_queue(interrupt_timestamp_ns=lambda *_, v=value: v)
            self.imu.packets.append(packet(base(0), vector(ACCEL, 1, 0)))
            with self.assertRaisesRegex(ValueError, "timestamp"):
                self.imu.read_reports()
