Timestamped sensor reports
==========================

Use the optional queue when your application integrates motion or matches
individual samples with another sensor. The normal properties return the latest
reading and can repeat that reading when polled faster than the sensor.

This API is specific to this fork. On a Raspberry Pi, install the checked-out
fork in your virtual environment with ``python -m pip install .``. On CircuitPython,
copy the entire ``adafruit_bno08x`` directory and install the usual dependencies.
The queue requires ``time.monotonic_ns()``. The property API works without it.

Reading a batch
---------------

Enable the queue before enabling features to include samples arriving during
setup. Calling ``enable_report_queue()`` alone does not turn on any sensors.

.. code-block:: python

    imu.enable_report_queue(capacity=64)
    imu.enable_feature(BNO_REPORT_GYROSCOPE, 10000)
    for sample in imu.read_reports(max_packets=4):
        print(sample.sequence, sample.timestamp_ns, sample.values)

``read_reports()`` polls up to one packet by default, then returns all pending
samples and empties the queue. The packet limit counts read attempts, including
transport errors. A packet can contain several reports. Bus operations may
block according to the transport. Pass ``max_packets=0`` to drain without bus I/O.
An empty list means there are no queued measurements.

Reading a property such as ``imu.gyro`` also processes incoming packets. The
property does not consume queued samples or enqueue another copy of a cached
value. Feature responses, calibration commands and other report types do not
produce queue entries.

.. py:class:: adafruit_bno08x.report_queue.SensorReport

   Each immutable record has the following fields.

   ====================  ================================================================
   Field                 Meaning
   ====================  ================================================================
   ``report_id``         Accelerometer (1), gyroscope (2) or magnetometer (3).
   ``sequence``          Eight-bit sensor report counter, independent of packet sequence.
   ``accuracy``          SH-2 status from 0 (unreliable) to 3 (high accuracy).
   ``values``            Calibrated XYZ tuple in m/s², rad/s or µT, respectively.
   ``timestamp_ns``      Sample time estimate on the host monotonic clock.
   ``timestamp_source``  Timing method described below.
   ====================  ================================================================

Timing and the interrupt pin
----------------------------

The BNO08x gives timing information relative to a transport reference. For
SHTP this is the assertion of the active-low host interrupt (HINT). The
driver uses one reference per input packet on channels 3 and 4. Check
``timestamp_source`` before combining observations.

* ``sh2_interrupt`` uses a captured HINT edge and a valid SH-2 timebase.
* ``sh2_poll`` uses the host time when the driver observed data ready and a
  valid SH-2 timebase. This default retains within-batch timing but includes
  variable latency between the interrupt and polling.
* ``host`` uses host time alone when the timebase is absent, overflowed or
  would yield a negative timestamp. Reports in that packet can share a time.
  Avoid differentiating samples across a zero or negative interval.

For interrupt-based timing, supply a callback that looks up a previously
captured edge for the matching packet. Use the same monotonic nanosecond
clock as the driver. The callback runs while decoding each input packet,
after the bus read. Reading a GPIO level or sampling the clock in the
callback cannot recover the earlier edge.

.. code-block:: python

    def interrupt_timestamp_ns(channel, packet_sequence):
        # The application associates captured edges with incoming packets.
        return captured_edges.pop((channel, packet_sequence), None)

    imu.enable_report_queue(capacity=64, interrupt_timestamp_ns=interrupt_timestamp_ns)

The application owns GPIO capture and packet matching. Packet sequences are
eight-bit counters per channel. Expire stale entries before a counter wraps,
and return ``None`` if uncertain to select the polling estimate.

The signed base delta (0xFB) starts a reference. Each signed rebase (0xFA)
adjusts it. The low two status bits encode accuracy. The remaining six bits
and the next byte encode the 14-bit sample delay. Each tick is 100 µs.

.. code-block:: text

    sample_ns = reference_ns + (-base_delta + sum(rebases) + delay) * 100000

A new base replaces the previous one. The reserved base 0x7FFFFFFF signals
overflow. No base carries into the next packet. In the
`BNO08x datasheet, section 1.3.5.3 <https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf#page=28>`_
example, a base of 120 ticks and delays of 0 and 17 give times 12.0 ms and
10.3 ms before HINT. See also the
`SH-2 Reference Manual, section 7.2 <https://www.ceva-ip.com/wp-content/uploads/SH-2-Reference-Manual.pdf#page=92>`_.

Ordering and loss
-----------------

* Pending reports are ordered by timestamp with wire order preserved for
  ties. A late packet can still contain an older sample than one returned by
  an earlier call. Such a sample is delivered without moving the cached
  property or its accuracy backwards.
* Compare ``sequence`` separately per report ID. The next expected value is
  ``(previous + 1) % 256``. A discontinuity can indicate loss, duplication,
  reset or reordering. A sequence gap alone cannot identify the cause.
* The default capacity is 32 samples shared by all three sensor types.
  Overflow discards the oldest timestamp and increments
  ``imu.dropped_report_count``. This counter covers local queue evictions only.
  Read often enough to cover bursts. Printing every sample can slow the
  consumer, especially on a microcontroller.
* Re-enabling the queue clears pending samples and counters. Call
  ``imu.disable_report_queue()`` to release the queue while keeping the
  enabled features and property access.

Testing without a board
-----------------------

From the repository root in a Python environment with the dependencies
installed, run ``python -m unittest discover -s tests -v``. The tests replay
binary sensor packets, including the timing examples in the manuals and I2C
header and payload reads. Physical bus latency and GPIO edge capture require
measurements on the target hardware.
