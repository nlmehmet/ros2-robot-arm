# Development plan

Each phase depends on completion of the previous phase unless noted. Run structural tests throughout; add behavior tests alongside each implementation.

| Phase | Scope and dependencies | Acceptance criteria |
| --- | --- | --- |
| 0 — Scaffold | Five ament packages; Python standard library for offline checks; Humble and colcon for build checks | Structural tests pass; on the target host all five packages build and are discoverable. No robot runtime is claimed. |
| 1 — Robot description | Phase 1A illustrative six-joint Xacro reference; Phase 1B headless bringup with Xacro, robot_state_publisher, and joint_state_publisher; optional RViz | Phase 1A: static structure test and Xacro expansion on target Ubuntu VM. Phase 1B: headless launch and connected TF from `base_link` to `link_6`, with every joint transform checked at zero and with nonzero angles using synthetic joint states. Full phase 1: validated URDF, six independently movable joints, connected TF tree, hardware-reviewed dimensions/limits/inertias, and RViz inspection. |
| 2A — Headless smoke test | Phase 1B; Gazebo Fortress, ros_gz_sim, ros_gz_bridge | Server-only world starts; measured cube poses show descent and ground contact; exactly one reference arm spawns with six named joints; two ROS clock timestamps increase; scoped transport and clean shutdown are checked on two runs. |
| 2B — Simulation and control | Phase 2A; Gazebo Fortress (Gazebo Sim 6), ros_gz_sim, ros_gz_bridge, ign_ros2_control, controller_manager, joint_state_broadcaster, joint_trajectory_controller | Headless world starts; robot spawns once; controllers activate; six joint states publish; a single-joint FollowJointTrajectory goal succeeds before a six-joint goal, and both meet measured tolerances; invalid action goals are rejected; an out-of-range topic command leaves the arm in place and a valid topic command moves it; valid commands near either stop of joint_6 can return it to zero. |
| 3 — Repeatable motion tests | Phase 2B; existing Fortress launch, `control_msgs` action client, and `ament_cmake_pytest` | Automated startup, six-joint motion, out-of-range rejection, controller goal timeout, and client deadline and cancellation pass. Motion recovers after faults, and a fresh simulation can move after clean shutdown. Results include joint errors and controller state. |
| 4 — Joystick control | Phase 3; Fortress launch, standard Joy and JointTrajectory messages, optional joy driver | Opt-in, configurable joint, axis, deadman, scaling, and timeout. Synthetic Joy tests verify bounded simulated motion, release, disconnect, and rearming. |
| 5 — STM32 integration | Reviewed electrical/safety design and protocol; C++17 ros2_control hardware plugin; selected serial or CAN transport | Mock transport passes framing, checksum, timeout, reconnect, and error tests; simulation still passes; supervised bench test verifies limits, watchdog, stop path, and feedback before powered motion. |

See the [reference model guide](reference_robot_model.md) for Phase 1B launch and validation commands. The full Phase 1 gate also requires hardware-reviewed specifications and visual inspection.

See the [Phase 3 motion and fault checks](phase3_motion_tests.md) for test commands and expected results.

See the [Phase 4 joystick guide](phase4_sim_joystick.md) for the mapping and validation commands.

The Phase 5 Linux serial checkpoint requires PTY coverage of fragmented reads
and writes, backpressure, heartbeat timeout, CRC rejection, hangup, and reconnect
with explicit heartbeat reset. The mock frames remain a host test fixture.
See the [STM32 host communication design](stm32_mock.md).

The Phase 5 joystick protocol checkpoint requires deterministic coverage of wire
encoding, fragmented and corrupt frames, resynchronization, sequence ordering
and wraparound, and latched watchdog and disconnect recovery. See the
[STM32 joystick protocol](stm32_joystick_protocol.md).

The Phase 5 joystick bridge checkpoint requires PTY-backed verification of Joy
mapping, simulated joint motion, neutral output on timeout and disconnect, and
explicit rearming after both faults. The test must run through the existing
Fortress teleop node and simulation controller with physical actuation disabled.

The STM32F103C8T6 firmware checkpoint requires reproducible ELF, HEX and BIN
artifacts within the device memory limits and deterministic compatibility with
the ROS-side receiver. Bench acceptance requires local flashing, USB CDC
enumeration, joystick calibration and timeout/rearm checks through simulation.
See the [firmware guide](stm32_joystick_firmware.md).

The Windows relay checkpoint requires byte-transparent forwarding over SSH
to a VM PTY, recovery after virtual COM disconnect, and no automatic reset
of the ROS bridge watchdog or rearm latch. See the
[serial relay guide](stm32_serial_relay.md).


## Decisions before implementation

- Confirm robot geometry, actuator limits, payload, and joint naming before phase 1.
- Pin compatible Humble package versions in deployment/CI once a target machine is available. Use Fortress-compatible Humble binaries and Ignition-era plugin APIs; do not substitute packages for another ROS distribution or Gazebo generation.
- Choose STM32 transport and protocol during phase 5.
- Use standard trajectory actions first. Add custom interfaces only with documented consumers and compatibility requirements.
- Confirm maintainer contact and licensing before release.

## Validation gates

Offline structural tests do not exercise ROS dependency resolution, ament configuration, generated interfaces, controllers, physics, or device access. Required phase-0 target checks are `colcon build`, package discovery, and `colcon test` with results inspected. Later phases must supply runtime tests; an empty colcon test run cannot validate simulation behavior. Hardware acceptance always requires separate supervised testing.
