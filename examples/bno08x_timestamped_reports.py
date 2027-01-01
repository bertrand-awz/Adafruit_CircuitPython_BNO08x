# SPDX-FileCopyrightText: 2027 BNO08x contributors
#
# SPDX-License-Identifier: Unlicense

"""Stream individual calibrated readings over I2C using the host polling reference."""

import time

import board
import busio

from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_MAGNETOMETER,
)
from adafruit_bno08x.i2c import BNO08X_I2C

i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
imu = BNO08X_I2C(i2c)
imu.enable_report_queue(capacity=64)
imu.enable_feature(BNO_REPORT_ACCELEROMETER, 10000)  # 100 Hz, intervals in microseconds
imu.enable_feature(BNO_REPORT_GYROSCOPE, 10000)
imu.enable_feature(BNO_REPORT_MAGNETOMETER, 20000)  # 50 Hz

previous = {}
dropped = 0
while True:
    samples = imu.read_reports(max_packets=4)
    if imu.dropped_report_count != dropped:
        dropped = imu.dropped_report_count
        print("Queue evictions so far", dropped)
    for sample in samples:
        key = sample.report_id
        if key in previous and sample.sequence != (previous[key] + 1) % 256:
            print("Sequence discontinuity", key, previous[key], sample.sequence)
        previous[key] = sample.sequence
        print(key, sample.timestamp_ns, sample.timestamp_source, sample.values, sample.accuracy)
    if not samples:
        time.sleep(0.001)
