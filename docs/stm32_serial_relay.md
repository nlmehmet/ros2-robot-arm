# Windows-to-Oracle STM32 serial relay

The Windows process opens the STM32 USB CDC COM port with pySerial. It runs a
Python receiver on the Oracle VM over the existing OpenSSH connection. SSH
standard input carries the binary stream, and the VM writes it into a raw TTY
for the existing ROS bridge. The VM sees a Linux pseudo-terminal, while
Windows owns the physical USB device.

The relay uses the VM's existing SSH service. It opens no additional listener,
requests no SSH forwarding, and requires host-key verification and noninteractive
SSH authentication. The VM receiver uses only Python's standard library.
The relay forwards the byte stream as-is, including sequence numbers, CRC,
escapes and frame delimiters. The ROS bridge still validates and gates input.

## Start from PowerShell

Use Python 3.10 or newer and the Windows OpenSSH client. Put
`tools/stm32_relay.py` on both machines. The default VM path is
`~/ros2-robot-arm/tools/stm32_relay.py`. Use `--remote-script` with an
absolute path or a path relative to the SSH login directory if yours differs.
Run the relay and ROS bridge as the same Linux user.

Check the board's COM number in Device Manager. Set up key authentication and
test SSH first. On the first connection, verify the host key fingerprint
against the VM before accepting it. Load a passphrase-protected key into the
SSH agent before starting the relay.

```powershell
ssh ubuntu@VM_HOST exit
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install pyserial
.\.venv\Scripts\python.exe .\tools\stm32_relay.py send COM5 ubuntu@VM_HOST
```

Replace `COM5` and `ubuntu@VM_HOST` as needed. An existing OpenSSH host
alias also works. The sender uses 115200 by default and asserts DTR when it
opens the port. Close other programs using the COM port. Wait for
`Joystick PTY ready` and `Relaying COM5 over SSH`. Use Ctrl+C to stop the
sender and remove its VM PTY.

## Connect the ROS bridge on the VM

In another SSH terminal, from the repository root with the ROS workspace built:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_arm_bringup reference_arm_sim.launch.py \
  teleop:=true stm32_joy_port:="$HOME/.stm32-joystick/joy"
```

For input-only inspection, run the bridge directly and echo `/joy` in another
terminal. The Fortress launch instead uses `/stm32_joy`.

```bash
ros2 run robot_arm_control stm32_joystick_bridge \
  --ros-args -p port:="$HOME/.stm32-joystick/joy"
```

The VM publishes the `joy` symlink in a private directory and replaces it with a
fresh PTY for each SSH session. If you supply `--remote-directory`, keep the
directory private and use the same path in the ROS launch.

## Recover from a disconnect

- The sender retries the same COM port and SSH destination every second after
  an attempt ends. If Windows assigns a new COM number, restart the sender with
  that number. The VM closes the PTY on EOF, stalled writes, or a one-second
  byte gap once streaming has started. This byte-idle cutoff cleans up the relay
  session. The ROS watchdog runs independently and uses validated joystick
  samples, with a 250 ms default timeout.
- Wait for the new PTY, release the joystick buttons, and call
  `ros2 service call /stm32_joystick_bridge/rearm std_srvs/srv/Trigger '{}'`.
  A fresh button-release sample enables input again. Press the configured
  deadman to resume simulated motion. The relay never calls rearm.
- A relay reconnect preserves the STM32's sequence bytes. If the STM32 loses
  power or reboots and resets its counter, restart the ROS bridge to establish
  a new sequence session as described in the [protocol guide](stm32_joystick_protocol.md#ros-2-bridge).

## Virtual verification

Run these commands on Linux with the Humble workspace built, pySerial available
to `python3`, and OpenSSH client and server executables installed. The
end-to-end test starts a temporary SSH server on loopback with temporary keys,
uses a PTY as the Windows COM substitute, and starts the built ROS bridge. It
uses loopback ROS discovery. No Gazebo or physical board is needed.

```bash
python3 -m unittest discover -s tests -p test_stm32_relay.py -v
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tests/stm32_relay_e2e.py
```

The virtual test passed on Ubuntu 22.04 ARM64 with ROS 2 Humble. It verified
binary delivery through SSH, CRC and sequence rejection at the ROS bridge,
neutral Joy and explicit rearm after timeout, reconnect after a virtual COM
unplug, and PTY cleanup on sender shutdown. Three focused relay checks also
passed, including a raw PTY byte test covering all 256 byte values. A physical
Windows COM port and a live Oracle VM connection were outside this test.
