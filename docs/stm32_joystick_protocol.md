# STM32 joystick protocol v1

The sender publishes complete joystick samples periodically, including when the
controls are stationary. The receiver gets a stream of bytes from its caller.
The codec uses C++17 and fixed-size buffers, with no ROS, OS, or board dependency.
The joystick sample carries input data only. The bridge shares Linux TTY setup and byte I/O with the separate ten-byte
heartbeat transport.

## Wire format

The unescaped payload is 14 bytes. All multibyte fields are little-endian.

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | Protocol version, `0x01` |
| 1 | 1 | Joystick sample kind, `0x01` |
| 2 | 4 | Unsigned sequence, incremented modulo 2³² per transmitted sample |
| 6 | 2 | X axis, signed two's complement, −1000 through +1000 |
| 8 | 2 | Y axis, signed two's complement, −1000 through +1000 |
| 10 | 2 | Button bitmask, bits 0–15 are 1 while the corresponding button is pressed |
| 12 | 2 | CRC-16/CCITT-FALSE over bytes 0–11 |

Axis zero denotes center and ±1000 denote full scale. The caller assigns button
functions and maps axis directions to its input convention. The CRC uses
polynomial `0x1021`, initial value `0xffff`, no reflection, and final XOR
`0x0000`. The check value for ASCII `123456789` is `0x29b1`.

Enclose the escaped payload in `7e` delimiters. Within the payload, encode
`7e` as `7d 5e` and `7d` as `7d 5d`, including when either occurs in the CRC.
A frame occupies at most 30 wire bytes. For sequence `0x12347e7d`, X = −1000,
Y = +1000 and buttons = `0x807e`, the complete wire frame is:

```text
7e 01 01 7d 5d 7d 5e 34 12 18 fc e8 03 7d 5e 80 e6 8f 7e
```

`Decoder::push` accepts one byte at a time and emits a sample on a closing
delimiter after checking length, escape syntax, version, kind, CRC, and both
axis ranges. A delimiter also starts the next candidate. Consecutive delimiters
are allowed. The decoder retains partial candidates across reads and uses the
next delimiter to regain alignment after errors. `Decoder::reset` discards
any partial candidate and waits for a new delimiter.

## Sequence and watchdog

Use `Receiver` to supervise joystick input. Feed bytes through `push` and call
`update` regularly even when idle, with nondecreasing steady-clock timestamps
and the current connection state. Select a positive timeout longer than the
expected interval between valid samples, including scheduling and transfer
latency. Read `sample()` after polling the receiver.

The first valid frame establishes the sequence. Subsequent frames must advance
by 1 through 2³¹−1 modulo 2³². Gaps and wraparound are allowed. Duplicates,
older frames, and ambiguous half-range jumps are ignored. Only a valid, advancing
sample refreshes the watchdog. The receiver exposes no sample at startup.
At the timeout boundary, measured from the first poll or last accepted sample,
or on disconnect, it clears the sample and partial frame and latches a fault.
Consumers must treat an empty sample as input disabled.

After reconnection, discard queued bytes before explicitly calling
`Receiver::reset()`. The receiver retains the last accepted sequence and
requires a fresh sample to become healthy. If the sender restarts its counter,
establish a new session by flushing the stream and constructing a new receiver.
Session establishment is caller-managed. CRC and sequence checks detect
accidental corruption and ordering errors.

The test target `stm32_joystick_protocol` uses independent wire vectors and an
injected clock. It runs alongside the heartbeat and Linux PTY regression tests.

The [STM32F103C8T6 firmware guide](stm32_joystick_firmware.md) covers building,
flashing and connecting a physical sender.

## ROS 2 bridge

Use a stable device path and launch the bridge with the Fortress teleop option.
For example, with X on Joy axis 0 and button 0 as the deadman:

```bash
ros2 launch robot_arm_bringup reference_arm_sim.launch.py \
  teleop:=true stm32_joy_port:=/dev/serial/by-id/DEVICE \
  stm32_joy_baud:=115200 stm32_joy_timeout_ms:=250
```

The bridge can also run with `ros2 run robot_arm_control stm32_joystick_bridge`
and startup ROS parameters. It publishes `sensor_msgs/msg/Joy` on relative
topic `joy` with best-effort QoS and depth one. The Fortress launch remaps both
the bridge and its teleop subscriber to `stm32_joy` when a port is specified.
With an empty serial port, Fortress teleop continues to subscribe to `joy`.

| Node parameter | Fortress launch argument | Default and meaning |
| --- | --- | --- |
| `port` | `stm32_joy_port` | Required device path for the bridge |
| `baud_rate` | `stm32_joy_baud` | 115200 baud, raw 8N1. Also supports 9600, 19200, 38400, 57600 and 230400 |
| `axis_0` | `stm32_joy_axis_0` | 1 for X. Use 2 for Y or a negative value to invert |
| `axis_1` | `stm32_joy_axis_1` | 2 for Y. Map a different source axis from `axis_0` |
| `timeout_ms` | `stm32_joy_timeout_ms` | 250 ms of steady time. Range 6–1000 ms |

The bridge divides axis values by 1000 and unpacks 16 buttons in bit order,
starting from bit 0. Only valid, advancing samples refresh its watchdog.
It emits two zero axes and 16 released buttons while waiting for input, during a
latched fault and while waiting for an all-buttons-released sample. A fault
closes the port and publishes neutral immediately. The neutral stream continues
at 20 Hz until input is enabled again.

Restore the serial connection and call:

```bash
ros2 service call /stm32_joystick_bridge/rearm std_srvs/srv/Trigger '{}'
```

A successful response means the port was opened and its queues flushed.
The bridge requires an advancing sample with all buttons released before it
passes through input. Release the buttons before pressing the configured
Fortress deadman again. Rearm retains the last accepted sequence. Restart the
bridge to establish a new session if an STM32 power cycle resets the counter.
At bridge startup, release all buttons to enable input. If startup times out,
call the same rearm service.

The bridge is an input source for simulation. It sends no serial commands and
launches no physical hardware backend. After input stops, the simulation may
finish the last bounded waypoint over its existing command horizon.

## Validation

Run the focused CTest targets after building and sourcing the Humble workspace:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select robot_arm_control robot_arm_bringup \
  --event-handlers console_direct+ --ctest-args -R stm32
colcon test-result --verbose
```

The PTY test drives the complete serial-to-Fortress path. It checks a fragmented
escaped frame, swapped and inverted axes, button mapping, simulated joint
motion, watchdog expiry under corrupt and duplicate traffic, a real PTY hangup,
and explicit rearming with a fresh release after both faults.

At startup and after each rearm, the test streams released frames until
`/sim_joystick/status` reports `awaiting_press` for a sample from that release.
The `joy_stamp_ns` diagnostic value identifies the last accepted Joy input by
its header timestamp. This lets the test exclude earlier releases and the
bridge's generated neutral frames. The joystick node still uses monotonic
receipt times for its watchdogs. If confirmation never arrives, the test
fails within four seconds and reports the last teleop state.

The Phase 5 checkpoint passed on Ubuntu 22.04 with ROS 2 Humble and Gazebo
Fortress. Colcon built the four packages through `robot_arm_bringup`, and all
14 structural checks and three focused STM32 C++ targets passed. The
PTY-to-Fortress test passed with simulated `joint_6` moving more than 0.025 rad
in the commanded direction, then verified recovery after a watchdog fault and a
PTY replacement. ROS and Gazebo endpoint cleanup passed. The simulation test
required loopback networking. Physical actuation stayed disabled.
