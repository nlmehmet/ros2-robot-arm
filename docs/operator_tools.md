# Simulation operator tools and offline Windows input diagnosis

This checkpoint builds on the hosted Humble/Fortress validation commit 7c4e82c. The existing controller, firmware, limits and safety behavior are unchanged. No physical actuator backend is supported.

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

Use the actual accessible Linux TTY. A remote Windows USB device still needs the relay in the firmware guide. Do not separately launch the bridge when the simulation launch owns it. Keep joystick centered and buttons released at startup. Use Ctrl+C in the foreground launch terminal to stop; this helper never kills unrelated processes. It uses domain 42 by default, localhost ROS discovery, a stable Ignition partition, an advisory per-user/domain lock and a best-effort empty-graph check; these do not guarantee exclusivity against external launches or discovery races. Choose an unused domain if other nodes exist. The doctor and status commands are diagnostic, not an acceptance test; one clock sample does not prove advancing simulation time. Build does not download dependencies; follow the Ubuntu setup guide for one-time installation. Run `bash scripts/armctl.sh test` with simulation stopped in an isolated environment.

## Windows without Internet or Oracle VM

Download `tools/local-joystick.html` as a raw file once. Open it locally using a compatible Chrome/Edge browser. No external JavaScript, server or network service is needed. Web Serial requires a trusted context and explicit device selection; if unavailable, a local HTTP server on localhost can serve the same file, or use native Linux USB access. Close serial relay, CubeProgrammer and any other program using the COM port. Reset the STM32 with the joystick centered and button released; use a 3.3 V joystick supply per firmware wiring documentation. Select the STM32 USB serial port. Watch X/Y, button bit 0, valid/corrupt/old frame counts and sample age. Unplug and confirm stale data is not shown as live. Reconnect after a board reset to establish a new sequence session. The page only reads input (with DTR asserted); it does not send motion commands, flash firmware, modify ROS or emulate a robot.

For complete offline ROS/Gazebo, use a native Ubuntu 22.04 machine after installing dependencies, or evaluate WSL2 with usbipd-win USB attachment (Microsoft documentation: https://learn.microsoft.com/en-us/windows/wsl/connect-usb). Low RAM may make WSL2 plus Gazebo impractical; prefer headless tests first. Do not repartition or install an OS without owner approval and backup. An offline Windows diagnostic is not ROS/Gazebo acceptance. Tailscale or another tunnel still requires Internet to reach Oracle; it cannot eliminate WAN dependency.

## Acceptance

- Shell syntax/help and browser protocol self-test can be verified without ROS or a device.
- The new operator launch/diagnostics need separate ROS runtime checks.
- The new local page needs browser permission, actual STM32 USB data, button/axis and disconnect checks on Windows.
- The existing hosted headless run passed, but real device, ARM64 VM and interactive RViz evidence remain separate.
