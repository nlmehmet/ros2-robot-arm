# STM32F103C8T6 joystick firmware

The application sends joystick input over USB CDC ACM using the
[Phase 5 wire protocol](stm32_joystick_protocol.md). It drives no motors.
Keep motor power disconnected during board verification and use only the
Fortress launch path when testing motion.

## Board and wiring

This image starts at `0x08000000` and assumes an STM32F103C8T6 with an 8 MHz
HSE crystal. It uses a 72 MHz system clock, 36 MHz APB1, 12 MHz ADC clock and
48 MHz USB clock. Verify the crystal and the USB circuit on the actual board.
The Micro USB connector must route D− to PA11 and D+ to PA12. The design
assumes an external nominal 1.5 kΩ pull-up from D+ to 3.3 V. Use a data cable.
See [STM32F103C8 datasheet](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf)
and [ST USB hardware guidance](https://www.st.com/resource/en/application_note/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics.pdf).

| Joystick connection | STM32 board connection |
| --- | --- |
| Supply | 3.3 V |
| Ground | GND |
| X analog | PA0 / ADC1 channel 0 |
| Y analog | PA1 / ADC1 channel 1 |
| Switch | PB0, active low, internal pull-up |
| Other switch contact | GND |

Use a 3.3 V joystick supply and a common ground. Confirm the axis outputs
stay within the 0–3.3 V ADC range across the full stick travel.

Leave the stick centered during reset and for the first 200 ms. ADC1 first
runs its hardware calibration. Firmware then averages 128 samples per axis
at one sample per millisecond. Each center must be within 320 counts of the
configured nominal center and its samples must span at most 64 counts.
An invalid center or ADC timeout stops frames until reset, so the host
watchdog inhibits joystick input. The default endpoints are 0 and 4095.
If the installed stick has a shorter physical range, measure the axis
voltages at each stop and at center, estimate the counts as
`round(4095 * Vaxis / VDDA)`, and edit `x_axis` and `y_axis` in
[main.c](../firmware/stm32_joystick/main.c) before rebuilding. The measured
startup center divides each range into two independently scaled halves. An
±80-count dead zone maps to zero, with remaining travel scaled to ±1000 and
clamped at the configured endpoints.

CDC begins sending after enumeration and host DTR assertion, with neutral
output until the physical button is debounced released. An input transition
requires eight consecutive samples. The button maps to bit 0. In normal use
the device offers a complete frame every 20 ms. It skips a send if the USB
endpoint is busy and advances the sequence only when a frame is queued.
USB line coding is accepted for host compatibility. Baud rate does not set
the USB transfer speed.

The default development identifier `1209:0001` is for bench testing. Use an
assigned VID/PID for distribution. Overrides can be passed as `CPPFLAGS`
when building to a fresh output directory. [pid.codes test identifier](https://pid.codes/1209/0001/)

## Build on Oracle Ubuntu 22.04 ARM64

From the repository root, install the Ubuntu cross compiler, binutils, Newlib
and host build tools. The build uses the pinned libopencm3 STM32F1 target for
startup and USB. For distribution, include the applicable libopencm3 LGPL
notices and satisfy its source and relinking requirements. [libopencm3 upstream](https://github.com/libopencm3/libopencm3/tree/a3977e14519e4cff8d1feb96445655465797908b)

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends \
  gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev \
  make gcc g++ git python3
mkdir -p build/stm32_joystick
git clone https://github.com/libopencm3/libopencm3.git build/stm32_joystick/libopencm3
git -C build/stm32_joystick/libopencm3 checkout --detach a3977e14519e4cff8d1feb96445655465797908b
make -C firmware/stm32_joystick -j2 all test
sha256sum build/stm32_joystick/stm32_joystick.{elf,hex,bin}
```

The output directory contains the ELF, Intel HEX, raw BIN and linker map.
Use a fresh `BUILD` directory to reproduce the artifacts with the same
toolchain, source and build flags. When changing the toolchain, use a fresh
libopencm3 checkout as well. `make -C firmware/stm32_joystick test` by itself
runs the host check with no ARM or ROS installation. The test checks the
published wire vector, escaped CRC bytes, every normalized axis value
against the C++ host codec, unsigned sequence rollover and host timeout,
center calibration, dead zone and switch filtering.

## Flash and verify locally

Copy the HEX or BIN from the VM to the PC with SCP if the build ran remotely.
Compare its SHA-256 on Windows with `Get-FileHash` before flashing.

- **SWD**. Connect ST-LINK SWDIO to PA13, SWCLK to PA14, GND to GND and the
  probe's target voltage reference to board 3.3 V per the probe documentation.
  Connect NRST if available. Power the board from one source. Use
  STM32CubeProgrammer over SWD and enable verify. HEX carries its own address.
  For BIN, enter `0x08000000`. Reset with BOOT0 low.
- **USART1 ROM loader**. Use a 3.3 V logic USB-UART adapter with TX to PA10,
  RX to PA9 and common ground. Set BOOT0 high and BOOT1 low, then reset.
  Program and verify using the adapter's COM port in CubeProgrammer. Restore
  BOOT0 low and reset. The STM32F103C8 ROM loader uses USART1. The application
  USB CDC port is used for joystick input after boot.
  [ST boot mode reference](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-stmicroelectronics.pdf)
  · [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)

With the stick centered, reset the board and verify that Windows Device
Manager shows a USB serial COM port or a local Linux host shows
`/dev/ttyACM*`. Open the port with DTR asserted.
[Microsoft Usbser.sys class matching](https://learn.microsoft.com/en-us/windows-hardware/drivers/usbcon/usb-driver-installation-based-on-compatible-ids)

1. With the bridge running, echo its Joy topic. Expect approximately 50 Hz
   with the stick stationary, zero axes at center, smooth signed changes to
   the calibrated endpoints and only button bit 0 changing on a press.
2. Hold the switch during reset or COM open and check that the Joy output
   stays neutral until release. Reset with a clearly deflected stick and
   verify that the host stays neutral after timeout. Reset centered to recover.
3. Use the [Fortress launch and rearm commands](stm32_joystick_protocol.md#ros-2-bridge).
   Check that motion starts after a fresh release and press. Unplug the board
   during motion and confirm the bridge publishes neutral and stops issuing
   new simulation waypoints. A board reset restarts its sequence. Restart the
   bridge for a fresh sequence session after a power cycle.

## Windows USB to Oracle VM

The Oracle VM cannot open a USB device attached to the Windows PC. Windows
must own the COM port and forward the raw bytes to a TTY endpoint on the VM.
A local Linux machine attached to the board can instead use `/dev/ttyACM*`
directly. For a remote VM, the following is one way to route the bytes over
an existing SSH connection. Keep both TCP listeners on loopback.

1. On the VM, install `socat` and run
   `socat PTY,link="$XDG_RUNTIME_DIR/stm32-joy",rawer,echo=0 TCP-LISTEN:7000,bind=127.0.0.1,reuseaddr`.
   Use another private, user-owned directory for the link if
   `XDG_RUNTIME_DIR` is unset. Keep this single-session relay running.
2. From Windows, open the tunnel
   `ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:7000:127.0.0.1:7000 ubuntu@VM_HOST`.
   In another Windows terminal use pySerial's raw
   [tcp_serial_redirect.py example](https://github.com/pyserial/pyserial/blob/v3.5/examples/tcp_serial_redirect.py)
   with pySerial installed. Run
   `py tcp_serial_redirect.py --dtr 1 -c 127.0.0.1:7000 COM5 115200`,
   substituting the assigned COM port.
3. Pass the VM's PTY link as `stm32_joy_port` to the Fortress launch with
   `teleop:=true`. Restore the relay before rearming after a connection loss.
   Restart the relay and open a fresh PTY after a tunnel interruption so that
   pending bytes from the old connection are discarded. Verify that stopping
   the Windows relay or SSH tunnel causes neutral output before testing motion.

## Verified results

Ubuntu 22.04 ARM64 built the firmware with GCC 10.3.1, binutils 2.38 and
Newlib 3.3.0. Two builds in separate output directories produced byte-identical
ELF, HEX and BIN files. The linker reported 7,860 bytes of Flash and 448 bytes
of static SRAM. The linker also enforces a 2,048-byte stack reserve, bringing
the static-plus-reserved RAM budget to 2,496 of 20,480 bytes. Actual stack
high-water usage requires board measurement.

The deterministic firmware tests, 14 workspace structural checks and three
focused ROS-side STM32 regression targets passed. The Humble control package
built successfully.
Physical flashing, USB enumeration, ADC readings, USB timing and the
Windows-to-Oracle relay were not verified on hardware.

## Local WSL2 operator route

For the local demonstration keep the STM32 under Windows `usbser` ownership
and use its detected COM port. COM3 was the tested assignment. Do not attach
the device to WSL with USB/IP while using the Windows COM relay. The existing
PowerShell reader uses an exclusive COM handle with DTR asserted and passes
raw CDC bytes through WSL interop to a private Linux PTY. Frame CRC, sequence
and watchdog enforcement remain in the Linux receiver. Restoring transport
does not rearm movement. See [operator recovery](operator_tools.md#windows-com-input-on-the-same-wsl2-computer).
