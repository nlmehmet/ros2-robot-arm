# ROS 2 Robot Arm

[![ROS 2 Humble / Gazebo CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml)
[![STM32 firmware CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml)
[![Operator tools CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml)

**A six-axis Gazebo robot arm demonstration operated with a physical STM32 joystick.**
The target is Ubuntu 22.04 in Windows 11 WSL2 with ROS 2 Humble and Gazebo Fortress.
Gazebo runs headless and RViz2 provides the live 3D view. The arm has six simulated
joints. The badges point to main-branch history. The firmware provides input only and there is no physical motor backend.

## Set up and start

Install the Humble, Fortress, ros2_control and RViz2 packages listed in the
[Ubuntu setup guide](docs/ubuntu_setup.md). For physical input use an STM32F103C8T6,
a 3.3 V two-axis joystick with a normally open switch, and a USB data cable.
See the [wiring and firmware guide](docs/stm32_joystick_firmware.md) and
[serial protocol](docs/stm32_joystick_protocol.md). Keep the STM32 owned by
Windows while using its COM port. The tested port was COM3.

From the WSL checkout:

```bash
bash scripts/armctl.sh doctor
bash scripts/armctl.sh build
bash scripts/armctl.sh console --windows-com COM3 --modes
```

Use `bash scripts/armctl.sh start --windows-com COM3` for one terminal with
base and shoulder control. Use `bash scripts/armctl.sh start --headless`
for simulation without a device or display. Once installed, the model,
serial relay and operator tools work offline. Stop with **Q** in the
three-terminal console or **Ctrl+C** in the foreground terminal.

### Windows desktop shortcuts

Run the desired commands from WSL. Each manages one named shortcut.

| Shortcut | Setup command | Opens |
| --- | --- | --- |
| ROS 2 Robot Arm | `python3 scripts/create_windows_launcher.py` | One terminal, headless Gazebo and RViz2 |
| ROS 2 Robot Arm - 3 Terminals | `python3 scripts/create_windows_launcher.py --three-terminals` | COM3, simulation and operator terminals plus RViz2 |
| ROS 2 Robot Arm - Kaynak Dosyalar | `python3 scripts/create_windows_launcher.py --source-files` | The current WSL checkout in Windows File Explorer |

### Joystick modes

| Mode | Operator terminal | Windows shortcut | X axis | Y axis |
| --- | --- | --- | --- | --- |
| 1 (default) | **1** | **F6** | `joint_1` base yaw | `joint_2` shoulder pitch |
| 2 | **2** | **F7** | `joint_3` elbow pitch | `joint_4` roll |
| 3 | **3** | **F8** | `joint_5` wrist pitch | `joint_6` tool roll |

F6–F8 work while WSLg RViz2 has focus. Center the joystick, release the
deadman switch, then press the switch with the stick still centered before
moving. Each mode change requires a fresh release and press. On a loss of
communication the bridge locks. After the link returns, use **R** or
`bash scripts/armctl.sh rearm` and wait for a fresh released sample. The
watchdog, trajectory guard and model limits are simulation safeguards.
See the [Turkish operator and presentation guide](docs/joystick_operator_tr.md).

## Architecture

```mermaid
flowchart LR
  J["STM32 + physical X/Y + deadman"] -->|"USB CDC, Windows COM3"| W["PowerShell reader"]
  W -->|"WSL interop, local PTY"| B["ROS 2 STM32 bridge"]
  B -->|"Joy + fault state"| T["Simulation joystick teleop"]
  K["Terminal 1–3 or Windows F6–F8"] --> O["Operator supervisor"]
  O -->|"Validated mode parameters"| T
  T -->|"Bounded JointTrajectory"| C["Guarded ros2_control controller"]
  U["URDF/Xacro"] --> G["Gazebo Fortress server"]
  C --> G
  G -->|"Joint states and clock"| T
  G -->|"Joint states"| V["RViz2 Orbit view, 15 FPS target"]
  G --> O
  B --> O
```

## Demonstration and evidence

![Actual RViz reference model rendering](docs/media/rviz-reference.png)

![Local WSL2 RViz2 capture with Move Camera active and live Gazebo joint feedback](docs/media/rviz-wsl2-operator.png)

The local screenshot shows Move Camera selected and RViz2 displaying 15 fps
while rendering the live WSL2 simulation. The preceding image is an
actual 1280 × 800 static reference-pose screenshot from
[hosted visualization CI](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46492980382).
The [simulation telemetry GIF](docs/media/stm32-joint-feedback.gif) uses
[measured Gazebo feedback](docs/media/stm32-joint-feedback.json) from a
[virtual STM32 serial test](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46489065781).
The [tracking chart](docs/media/simulation-tracking-evidence.svg) summarizes a
[hosted ROS integration run](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562).
These visuals retain their original capture conditions.

On the WSL2 host, the real STM32 joystick drove Gazebo in all four directions
and diagonally. In one paired-mode test the elbow traversed −39.83° to
+62.53°. The real laptop shortcuts selected all three modes with RViz2 focused.
The subsequent physical joystick movements measured J1 +29.39°, J3 +31.89°
and J6 +8.24°. COM3 interrupted once in that test. The safety lock stayed
engaged until an explicit rearm and fresh release and press. See the
[engineering audit](docs/engineering_audit.md) for physical and PTY checks,
stability results and gaps.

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

## Known limitations

- COM3 has intermittent gaps on the tested Windows/WSL2 host. A finite
  supervised run cannot establish long-term reliability.
- A later WSLg session missed several physical F8 taps despite earlier
  successful F6–F8 verification. Operator terminal keys remain available.
- The illustrative geometry and quarter-mass simulation are unsuitable for
  selecting real motors or qualifying a physical arm. Physical actuation
  is outside scope.
- Static screenshots and telemetry are available. A recorded live
  classroom presentation is still pending.
- Review provisional maintainer metadata, licensing and the development
  USB VID/PID before redistribution.

## Automated firmware and workspace checks

The GitHub-hosted validation workflow runs structural Python checks with the package parser and Xacro available, and the C/C++ host firmware test. A separate job cross-compiles the firmware against the pinned libopencm3 revision and prints artifact hashes. No physical board or motor actuation is involved. Physical USB enumeration and hardware acceptance remain separate checks.
