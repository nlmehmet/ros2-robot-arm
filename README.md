# ROS 2 Robot Arm

An incremental robotics engineering project for a six-degree-of-freedom reference arm, targeting **Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Python 3.10 and C++17**.

The project separates robot description, simulation bringup, control, joystick teleoperation and STM32 transport experiments. This default branch is the Phase 0 workspace scaffold; subsequent implementations are available in the development branches below. They have not been merged into this branch.

## Development highlights

| Area | Implementation / evidence |
| --- | --- |
| Robot model | [Six-joint reference Xacro and RViz configuration](https://github.com/nlmehmet/ros2-robot-arm/tree/feat/reference-6dof-description) |
| Simulation | [Headless Fortress and controller integration](https://github.com/nlmehmet/ros2-robot-arm/tree/feat/phase2b-gazebo-control) |
| Motion validation | [Trajectory, rejection, cancellation and recovery checks](https://github.com/nlmehmet/ros2-robot-arm/blob/feat/phase3-motion-fault-tests/docs/phase3_motion_tests.md) |
| Joystick | [Simulation-only teleoperation with deadman and timeout handling](https://github.com/nlmehmet/ros2-robot-arm/blob/feat/phase4-sim-joystick/docs/phase4_sim_joystick.md) |
| Embedded transport | [STM32 host-side mock, heartbeat supervision and buffered transport](https://github.com/nlmehmet/ros2-robot-arm/blob/feat/phase5-stm32-buffered-transport/docs/stm32_mock.md) |

For the most advanced inspected development snapshot, see [Phase 5 buffered transport](https://github.com/nlmehmet/ros2-robot-arm/tree/feat/phase5-stm32-buffered-transport). Its transport harness uses fixed-size buffers and host-side packet fixtures, not a validated physical motor-control link.

## Architecture at a glance

```mermaid
flowchart LR
    J["Joy input"] --> T["Simulation teleop"]
    T --> C["ROS 2 trajectory controller"]
    D["URDF / Xacro"] --> G["Gazebo Fortress"]
    C --> G
    G --> F["Joint feedback"]
    F --> T
    subgraph H["Separate Phase 5 host experiment"]
      P["Probe / heartbeat"] --> B["Buffered transport"]
    end
```

The diagram describes development-branch components, not executable functionality on this scaffold branch. The reference geometry is illustrative; measured geometry, physical actuation and end-to-end hardware validation are not established by the published evidence.

## Default branch: Phase 0 scaffold

The following instructions apply to this branch. For simulation and joystick launch commands, consult the linked development-branch guides.

## Workspace

The repository root is the colcon workspace. `src/` contains:

- `robot_arm_description` — ament_cmake; future URDF/Xacro, meshes, and RViz assets.
- `robot_arm_bringup` — ament_cmake; future launch composition and environment configuration.
- `robot_arm_control` — ament_cmake; future controller configuration and C++ hardware plugin.
- `robot_arm_teleop` — ament_python; future joystick command translation.
- `robot_arm_interfaces` — ament_cmake; reserved message/service/action contracts, with no generated interfaces yet.

See [architecture](docs/architecture.md), [development phases](docs/development_plan.md), [Ubuntu installation and validation](docs/ubuntu_setup.md), and [engineering rules](AGENTS.md).

## Offline validation

From the repository root, with Python 3 installed:

```bash
python3 -m unittest discover -s tests -v
```

These tests validate package metadata, local dependency boundaries, install rules, and Python packaging without downloading dependencies. They do not replace a ROS build.

## Target machine setup

Install ROS 2 Humble using the official Ubuntu deb instructions at <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>. Keep repository signatures and TLS verification enabled. Then install the scaffold development tools:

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
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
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

All five packages must build and resolve from this workspace's install directory. The scaffold has no ROS runtime tests yet; `colcon test` may report zero tests. The root structural suite is run separately and must execute nonzero tests.

For phase 2, install the simulator integration separately:

```bash
sudo apt install ros-humble-ros-gz ros-humble-ign-ros2-control
```

There is no launch command at this stage. Fortress is the Gazebo Sim generation paired with ROS 2 Humble; Humble-era integration packages and APIs may retain Ignition/`ign` names. See the Ubuntu guide for package availability checks before installing. Joystick drivers, STM32 toolchains, physical devices, and GUI tools are not required for phase 0.

## Validation limitations

The initial scaffold was checked offline in a Debian environment without ROS 2 or colcon. A Humble build, Gazebo startup, and controller behavior have not been validated there. Run the target-machine checks above before treating the ROS workspace as build-verified.

Package maintainer contact is provisional. Confirm contact details and the proposed Apache-2.0 license metadata before distribution.
