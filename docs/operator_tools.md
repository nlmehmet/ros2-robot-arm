# Simulation operator tools and offline Windows input diagnosis

The operator tool runs the reference arm in simulation. A physical STM32 joystick can provide input to that simulated arm.

See the [Turkish six-joint operator guide](joystick_operator_tr.md) for the
three-terminal launcher, joint-pair modes and their neutral-release interlock.

## Linux / Oracle VM (also usable on a compatible local Ubuntu 22.04 installation)

From the project checkout, use Bash:

```bash
bash scripts/armctl.sh doctor
bash scripts/armctl.sh build
bash scripts/armctl.sh start
# In another terminal using the same ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY and IGN_PARTITION:
bash scripts/armctl.sh status
```

To use STM32 input, replace the start command with:

```bash
bash scripts/armctl.sh start /path/to/serial-device
```

Use an accessible Linux TTY. Prefer its persistent `/dev/serial/by-id/` link when available to avoid opening a different device after re-enumeration. The launch owns the bridge. Keep the joystick centered and all buttons released at startup. Ctrl+C stops the foreground session and its child processes.

Fortress runs headless. When a display and `rviz2` are available, the tool opens RViz with the saved camera and a 15 FPS render target. Append `--headless` to omit RViz. Starting with no TTY or COM port remains suitable for offline simulation and presentation.

The tool uses domain 42 by default, localhost ROS discovery and a per-user/domain startup lock. Choose an unused domain for concurrent sessions. Use the same `ROS_DOMAIN_ID` in a second terminal. Readiness checks for both active controllers and advancing `/clock` and `/joint_states`. Each session saves launch, ROS, relay and RViz output as applicable, plus recent matching kernel events, under `log/operator/domain-<id>/`. Use `status` to capture controller desired and measured state during a tracking fault. Build uses installed dependencies. Run `bash scripts/armctl.sh test` with the operator session stopped.

## Windows COM input on the same WSL2 computer

Keep the STM32 connected to Windows as COM3 and close other COM3 readers. If USB/IP currently owns the device, detach that device so Windows can expose COM3 again. Use the COM name shown by Windows on your machine.

Center the joystick and release the deadman before applying USB power.
Keep the stick still during startup calibration. If `relay.log` repeatedly
reports `after 0 received bytes` after opening COM3, reconnect USB with
the stick centered and the deadman released, then start a new session.

```bash
bash scripts/armctl.sh start --windows-com COM3
```

Windows PowerShell checks that the STM32 (VID:PID 1209:0001) is present on the requested COM port, then opens it exclusively at 115200 baud with DTR asserted. WSL interop forwards the raw bytes over stdout into a private PTY. A heartbeat on interop stdin expires the Windows reader if WSL goes away, even if Windows ignores the broken stdout pipe. The reader logs its first native COM read gap before the WSL forwarding
deadline when that gap is visible on Windows. This path needs WSL interop and a Windows COM driver. It uses no network port, extra serial package, firmware change or USB/IP attachment. `relay.log` distinguishes PnP discovery, COM open, COM read, interop heartbeat and pipe write errors.

Run `python3 scripts/create_windows_launcher.py --windows-com COM3` inside WSL to install the **ROS 2 Robot Arm** shortcut on the current Windows desktop. Double-click it to open one operator console and RViz. Press Ctrl+C in the operator console to stop. The installer keeps an existing shortcut if it matches and reports an error if it points elsewhere. Move or reinstall the shortcut if the checkout moves.

When the reader disconnects, the relay closes its PTY, then tries at most twice to reopen COM with delays of 1 and 2 seconds. Thirty seconds of continuous serial traffic restores the retry budget for a later interruption. Once `relay.log` reports a PTY again, release all buttons and use `bash scripts/armctl.sh rearm` from another WSL terminal. The bridge still requires a fresh valid release before a new press can command motion. If the STM32 rebooted and reset its sequence counter, stop and start the session with buttons released to establish a new sequence session. If consecutive failures exhaust the retry budget, restore the link, then stop and start the operator session.

For USB/IP input, restore the same device at its original TTY link and use the same rearm command. Check the saved kernel events first if the TTY disappeared. Watchdog messages distinguish loss of the serial descriptor from a period without a fresh accepted frame. A matching gap with bytes arriving can indicate corrupt or stale frames.

## Windows without Internet or Oracle VM

Download `tools/local-joystick.html` as a raw file once. Open it locally using a compatible Chrome/Edge browser. No external JavaScript, server or network service is needed. Web Serial requires a trusted context and explicit device selection; if unavailable, a local HTTP server on localhost can serve the same file, or use native Linux USB access. Close serial relay, CubeProgrammer and any other program using the COM port. Reset the STM32 with the joystick centered and button released; use a 3.3 V joystick supply per firmware wiring documentation. Select the STM32 USB serial port. Watch X/Y, button bit 0, valid/corrupt/old frame counts and sample age. Unplug and confirm stale data is not shown as live. Reconnect after a board reset to establish a new sequence session. The page only reads input (with DTR asserted); it does not send motion commands, flash firmware, modify ROS or emulate a robot.

Local native Ubuntu 22.04 and WSL2 can run an installed Humble/Fortress workspace offline. For direct USB/IP input, follow the [Microsoft WSL USB attachment guide](https://learn.microsoft.com/en-us/windows/wsl/connect-usb). The Windows browser diagnostic is also available offline when only the joystick needs checking.

## Acceptance

- Run the structural suite to exercise byte forwarding and PTY hangup without a device.
- Verify both active controllers, advancing simulation feedback and clean shutdown with `start --headless`.
- With RViz enabled, verify the model and orbit camera open on the local display.
- With a real COM device, record valid input cadence, axis and button response, simulated movement, and safe release/rearm after a link fault. Use a test long enough to cover the intermittent disconnects seen on the target machine.

On the Ubuntu 22.04 WSL2 host with Fortress 6.18.0, COM3 produced valid released
frames through this path. Two Windows serial I/O failures closed the PTY and
triggered bounded reconnect attempts. The bridge latched the loss until
explicit rearm and a fresh release. After rearm, the idle stream delivered
7,847 Joy samples in 150 seconds with a maximum observed gap of 29 ms.

A subsequent physical COM3 run verified both direction inputs, deadman
release, the 3.12159 rad software command limit and inward recovery. A
real COM read interruption and a deliberately interrupted WSL relay both
latched the bridge, and transport recovery required a separate explicit
rearm before a fresh release and press could command motion. The test did
not independently establish that the physical button stayed held through
rearm. The final repeat recorded right-axis input with the deadman released
and timed out. The STM32 PTY regression verifies held-button rearm with
controlled input. Longer-term USB stability remains open.

Historical USB/IP events show the device released on a Windows error 433
(device absent) and later after socket error 10053. Before using COM3, Windows
reported `Shared` with no attached client, detach reported already detached,
and the active Windows driver was `usbser`. WSL retained a stale ACM/VHCI
entry and socket after Windows had released the device. The earlier COM3
events used a generic Windows I/O-aborted message without the failing
operation. Later logs recorded a watchdog at the start of a Windows battery
sleep and a separate `COM read` failure with HRESULT `0x800703E3` after wake.
The inspected Windows event channels had no matching entry for the latter
read cancellation, so its initiator remains unknown.

For an established stream that drops, the relay records the nearest Windows
sleep/resume events and STM32 Plug and Play events. This read-only snapshot
runs outside the reconnect path and stops after six seconds. A matching power
event correlates an interruption with a power transition. A missing event
only means there was no match in the queried window. The receiver still
latches the fault and needs an explicit rearm. The retry budget resets
according to the observed byte stream duration.

A 110-second direct Windows `SerialPort` probe, with forwarding and simulation
off, read 88,111 bytes without reproducing the cancellation. The device
had no `IdleUsbSelectiveSuspendPolicy` override. The short successful probe
does not identify the cause of the intermittent awake read cancellations.

A short WSLg measurement counted approximately 15.6 completed GLX buffer
swaps per second on each active RViz drawable. It measures render submissions
from RViz, while display compositor timing can differ. In that eight-second
real-time run, Fortress used about 1.23 logical CPUs, RViz about 0.35, and
the operator child processes used about 2.96 combined. The GTX 1060 reported
49 °C during sampling and the Windows ACPI thermal zone reported about
67 °C during the session. The CPU package temperature was unavailable.

For guided physical acceptance, stop other operator sessions and run
`bash scripts/armctl.sh accept --windows-com COM3`. This mode uses Python Tk
and a desktop display for the prompts, with Fortress headless. Center the
joystick, release the deadman and click **Başla**. Follow the window through
three seconds of sustained movement in each direction, a bounded stop
and inward recovery. After the test interrupts its own relay, wait for the
window to request rearm. Release the deadman, center the stick and click
**Yeniden kur** to issue the explicit rearm request. The window then prompts
for a fresh press and motion. Closing the window or reaching a step deadline
ends the session. The session directory contains `acceptance.log`,
`relay.log` and `launch.log`.

The follow-up windowed run measured 7.82 seconds of sustained input in each
direction, a 3.12159 rad bounded command and inward recovery. A deliberate
relay interruption latched the link. Reopening the transport left the arm
stationary. After the operator released the deadman and clicked **Yeniden
kur**, a fresh press restored motion. The final release stopped new commands and the
session closed cleanly.
