# STM32 joystick protocol v1

The sender publishes complete joystick samples periodically, including when the
controls are stationary. The receiver gets a stream of bytes from its caller.
The codec uses C++17 and fixed-size buffers, with no ROS, OS, or board dependency.
The joystick sample carries input data only. The Linux serial transport and
heartbeat continue to serve the separate ten-byte host fixture.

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
