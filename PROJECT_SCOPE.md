# Project scope

The demonstration targets ROS 2 Humble and Gazebo Fortress on Ubuntu 22.04 in
Windows WSL2. It uses a six-joint illustrative URDF/Xacro, a physical
STM32F103C8T6 USB joystick, and an offline Windows COM to WSL relay.
The simulator never actuates physical motors.

| Required behavior | Implementation |
| --- | --- |
| Independent and simultaneous X/Y | Three paired modes covering six joints; base and shoulder are the default |
| Operator access | Terminal 1–3, native RViz2 F6–F8 in the focused window, and three existing desktop shortcuts |
| Display | Headless Fortress, RViz2 Move Camera and Orbit with a 15 FPS target |
| Safety | Deadman, neutral release, deliberate press, input watchdog, guarded trajectories, and explicit rearm |
| Availability | Offline after installation; Windows-only input support remains separate from native Linux TTY and PTY tests |

The optional panel remains opt-in. Use the [operator guide](docs/joystick_operator_tr.md)
and [engineering audit](docs/engineering_audit.md) for evidence and remaining
acceptance gates. Hardware controllers, model redesign, new interfaces and
deployment services are outside this release.
