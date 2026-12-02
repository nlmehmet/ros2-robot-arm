# ROS 2 Robot Arm

[![ROS 2 Humble / Gazebo CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml)
[![STM32 firmware CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml)
[![Operator tools CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml)

**A six-axis robot arm simulation controlled through ROS 2 and STM32 joystick input.**  
The integrated workspace on `main` includes a URDF/Xacro model, Gazebo Fortress, guarded trajectories, virtual serial joystick input and automated regression tests.  
Hosted simulation and firmware builds have passed; real-device acceptance and physical motor control are not claimed.

**Stack:** ROS 2 Humble · Gazebo Fortress · Ubuntu 22.04 · C++17 · Python · STM32F103

## Demonstration and measured evidence

![Actual RViz reference model rendering](docs/media/rviz-reference.png)

**RViz reference pose:** actual 1280 × 800 capture from [hosted RViz visualization CI](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46492980382), generated from the repository Xacro model with live ROS joint-state feedback. Geometry is illustrative; the static reference pose is not a moving Gazebo GUI recording or physical hardware.

![Actual joint 6 telemetry animation](docs/media/stm32-joint-feedback.gif)

**Measured simulation telemetry animation:** reconstructed from timestamped Gazebo joint-state feedback during the successful [virtual STM32 joystick regression](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46489065781). This is a data-driven visualization, not GUI footage or physical hardware. [Raw trace](docs/media/stm32-joint-feedback.json) · [Capture method](docs/simulation_demo.md).

![Measured six-joint tracking errors from hosted simulation](docs/media/simulation-tracking-evidence.svg)

The chart is derived from the first nominal trajectory's actual endpoint errors in [integration CI #46478676562](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562), not a screenshot or physical measurement. Largest error in that goal: **0.004429 rad**. All five ROS packages built; the colcon result summary recorded **12 tests, zero errors, zero failures and zero skipped**. The independent root structural suite ran 14 tests.

| Verification | Result on integrated candidate |
| --- | --- |
| ROS Humble / Fortress full build and headless motion | [PASS](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562) |
| Virtual STM32 serial, joystick mapping, motion, timeout and reconnect | [PASS](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562) |
| Firmware host tests and ARM cross-build | [PASS](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676423) |
| Operator shell and browser codec checks | [PASS](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478675962) |
| Offline workspace structure | [PASS](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676351) |

The integrated candidate was merged in [PR #15](https://github.com/nlmehmet/ros2-robot-arm/pull/15). The workflow badges show current main-branch status, separately from the completed integration checks.

## Quick start (simulation only)

Follow the [Ubuntu setup guide](docs/ubuntu_setup.md) to install dependencies, then use the foreground operator helper from the repository root:

```bash
bash scripts/armctl.sh doctor
bash scripts/armctl.sh build
bash scripts/armctl.sh start
# Second terminal, with the same environment:
bash scripts/armctl.sh status
```

On WSL2, use `bash scripts/armctl.sh start --windows-com COM3` for a locally
attached STM32 joystick. Fortress runs headless and RViz opens at a 15 FPS
target when available. Append `--headless` to omit RViz. Stop with Ctrl+C.

See [operator tools and USB input diagnostics](docs/operator_tools.md), [firmware guide](docs/stm32_joystick_firmware.md) and [joystick protocol](docs/stm32_joystick_protocol.md). The Windows browser tool diagnoses input only; it does not command the simulated arm remotely by itself.

## Architecture

```mermaid
flowchart LR
  J["STM32 joystick / virtual PTY"] --> B["ROS 2 serial bridge"]
  B --> T["Simulation teleop"]
  T --> C["Guarded trajectory controller"]
  D["URDF / Xacro"] --> G["Gazebo Fortress"]
  C --> G
  G --> F["Joint state feedback"]
  F --> T
```

The deadman, timeout and rearm checks apply to simulation input. They are not a physical emergency stop or a safety-certified controller. Robot geometry is illustrative; physical motor actuation is out of scope.

## Workspace

The repository root is the colcon workspace. `src/` contains:

- `robot_arm_description` — ament_cmake package with the illustrative six-joint Xacro model and its RViz configuration. Measured geometry and meshes are planned.
- `robot_arm_bringup` — ament_cmake; reference arm launch composition and environment configuration.
- `robot_arm_control` — ament_cmake; simulation trajectory controller, input bridge and host transport tests; no physical actuator backend.
- `robot_arm_teleop` — ament_python; joystick command translation for the reference arm simulation.
- `robot_arm_interfaces` — ament_cmake; reserved message/service/action contracts, with no generated interfaces yet.

See [architecture](docs/architecture.md), [development phases](docs/development_plan.md), [reference model](docs/reference_robot_model.md), [Ubuntu installation and validation](docs/ubuntu_setup.md), and [engineering rules](AGENTS.md).

## Offline validation

From the repository root, with Python 3 installed:

```bash
python3 -m unittest discover -s tests -v
```

These tests validate package metadata, local dependency boundaries, install rules, Python packaging, and the reference model's structure. A Xacro expansion test runs only if xacro is available. They do not replace a ROS build.

## Target machine setup

Install ROS 2 Humble using the official Ubuntu deb instructions at <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>. Keep repository signatures and TLS verification enabled. Then install the workspace development tools:

```bash
sudo apt update
sudo apt install build-essential cmake python3-setuptools python3-colcon-common-extensions python3-rosdep ros-humble-ros-base
# Run once per machine, only if rosdep has not already been initialized:
sudo rosdep init
rosdep update
```

With this checkout as the current directory:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python -r -y
colcon list
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 pkg prefix robot_arm_description
ros2 pkg prefix robot_arm_bringup
ros2 pkg prefix robot_arm_control
ros2 pkg prefix robot_arm_teleop
ros2 pkg prefix robot_arm_interfaces
python3 -m unittest discover -s tests -v
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

All five packages must build and resolve from this workspace's install directory. Colcon exercises the installed headless TF and Fortress launches, including trajectory faults and synthetic joystick input. Run the root structural suite separately.

Install the simulator integration as documented in the Ubuntu guide (the hosted CI uses the current Humble-compatible packages):

```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2controlcli
```

See the [reference arm launch guide](src/robot_arm_bringup/launch/README.md) for Phase 1B bringup. Fortress is the Gazebo Sim generation paired with ROS 2 Humble; Humble-era integration packages and APIs may retain Ignition/`ign` names. See the Ubuntu guide for package availability checks before installing. Physical devices and GUI tools are not required for the headless simulation checks.

## Validation limitations

The hosted x86_64 Humble/Fortress integration passed. Hosted RViz reference-pose rendering passed; interactive operation on the current Oracle ARM64 runtime and real STM32 USB input through the Windows/Oracle relay remain separate verification gates. No physical motor controller is provided.

Package maintainer metadata and licensing should be reviewed before distribution; no contact details have been invented.

## Automated firmware and workspace checks

The GitHub-hosted validation workflow runs structural Python checks with the package parser and Xacro available, and the C/C++ host firmware test. A separate job cross-compiles the firmware against the pinned libopencm3 revision and prints artifact hashes. No physical board or motor actuation is involved. Physical USB enumeration and hardware acceptance remain separate checks.
