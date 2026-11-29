# STM32 communication mock

The Phase 5 host checkpoint exercises a request and acknowledgement over
in-memory and Linux serial transports. `robot_arm_control` builds the mock and
serial backend as static libraries used by host tests. The Fortress controller
and launch have no dependency on either. The probe has no motor command or
feedback fields.

The mock exchanges complete ten-byte packets. Bytes 0–1 contain `53 4d` in
hexadecimal, byte 2 is version `1`, and byte 3 is kind `1` for requests or `2`
for acknowledgements. Bytes 4–7 hold the little-endian sequence number and
bytes 8–9 hold the little-endian CRC-16/CCITT-FALSE of bytes 0–7. The packet
format is a test fixture. Physical framing and the STM32 wire protocol remain
design decisions for the hardware phase.

The transport interface is nonblocking and used from a single caller thread.
The probe allows one outstanding request. It accepts only a matching response
before the deadline, using caller-supplied steady-clock timestamps. Disconnect,
failed send, invalid reply, and timeout are explicit outcomes. Reconnection
requires a fresh probe, and the sequence persists across reconnects for the
life of the probe. The in-memory endpoint starts disconnected and clears its
queued acknowledgement on disconnect.

## Heartbeat supervision

Call `Heartbeat::update(now)` regularly with nondecreasing steady-clock times.
The first update sends a probe. The link is `awaiting_heartbeat` until a valid
acknowledgement arrives. It then stays `healthy` while the next probe is within
its reply window. The heartbeat period is measured from each send and must be
at least the positive reply timeout. A reply at its deadline, or an update
that misses a scheduled send by the full timeout, latches a timeout fault.

Disconnect, failed send, and invalid reply also latch `faulted` and retain the
first cause. A fault stops further probes. Once connected, an explicit
`reset_fault()` permits a new probe on the next update. A fresh matching
acknowledgement is required to restore health. The probe sequence persists
across resets so a stale reply cannot restore health. All supervision runs in
the caller's update loop.

## Buffered byte transport

`BufferedTransport` implements the same packet interface with one fixed-size
buffer per direction. `send()` queues a whole frame and `take_byte()` drains
it in order. `accept_byte()` accumulates incoming bytes until `receive()` can
return a complete frame. A full buffer refuses input without overwriting it.
Callers retain any byte refused by the receiver until space is available.
Disconnect flushes both directions, including partially transferred frames.

The host harness starts each connection at a frame boundary. CRC and sequence
validation remain in the probe. Byte insertion or loss can invalidate alignment,
so the harness reconnects both endpoints to clear buffers before recovery.

## Linux serial transport

`LinuxSerialTransport` starts closed and takes a device path and a termios
baud constant (default `B115200`). `connect()` opens the path with
`O_NONBLOCK` and configures raw 8N1 with flow control disabled. The backend
uses the Linux C library and needs no additional package dependency.

The transport holds one transmit frame and one receive frame in fixed-size
buffers. `send()` accepts a frame and attempts one write. It refuses a second
frame while a remainder is queued. Each `receive()` advances a pending write
and reads up to the remaining space in the receive frame. Short transfers,
`EAGAIN`, and `EINTR` preserve progress for the next call. A zero-time poll
detects hangup and descriptor errors. Read EOF and fatal I/O errors close the
port and clear both buffers.

Drive the link with regular `Heartbeat::update(now)` calls. The existing
reply deadline bounds the whole exchange, including transmit backpressure
and fragmented replies. Let the heartbeat observe a lost connection before
reopening the device. After a timeout or framing fault, call `disconnect()`
to discard any partial frame. Reestablish a frame boundary at both endpoints,
call `connect()` to reopen and flush the TTY, and then call
`Heartbeat::reset_fault()`. The next heartbeat uses a fresh sequence and
requires a matching acknowledgement. Reconnect attempts are caller-driven.
These settings and ten-byte frames are for the host fixture. The physical
framing, baud rate, and recovery protocol are still open.

## Focused verification

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select robot_arm_control --symlink-install
source install/setup.bash
colcon test --base-paths src --packages-select robot_arm_control --event-handlers console_direct+
colcon test-result --test-result-base build/robot_arm_control --verbose
python3 -m unittest discover -s tests -v
```

The mock test uses independent packet fixtures and a scripted transport to check
corruption, missing and late replies, send failure, disconnect, stale replies,
and recovery. The serial test exchanges binary frames through Linux PTYs.
A test-only linker wrapper forces short writes, `EAGAIN`, and `EINTR`.
The PTY peer fragments replies, simulates unplug and replacement, and sends
a bad CRC. The test checks watchdog expiry, buffer clearing, fault latching,
and recovery on a fresh sequence.

On Ubuntu 22.04.5 with ROS 2 Humble and Python 3.10.12, the focused colcon
build passed, both CTest cases passed, and all 14 Python workspace checks
passed. The focused run excluded Gazebo and joystick runtime tests and used
only PTYs for serial device access.
