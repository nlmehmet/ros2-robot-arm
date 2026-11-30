# Oracle ARM64 simulation

Build the existing workspace following the [Ubuntu setup guide](ubuntu_setup.md).
From the repository root, start Fortress in one terminal and inspect it in
another.

```bash
bash tools/oracle_sim.sh start
bash tools/oracle_sim.sh status
```

For STM32 simulation, start the [existing serial relay](stm32_serial_relay.md)
on the sender and run `bash tools/oracle_sim.sh stm32` in place of `start`.
The launcher defaults to `~/.stm32-joystick/joy`. Set `STM32_JOY_PORT` for a
different receiver path. Set `ROS_DOMAIN_ID` consistently in both terminals
to override domain 91. The launcher uses local DDS and a separate Fortress
partition. It accepts the existing simulation launch arguments after the mode.

Use a single launcher for a given domain. The wrapper rejects a second
wrapper launch by the same user in that domain. The Linux serial reader also
takes a nonblocking advisory lock on the opened device before configuring
or reading it, so project readers targeting the same device cannot split the
byte stream. A standalone bridge and a launch-managed bridge still have
separate ROS identities at the DDS participant level and can appear with the
same node name. Start only the launch-managed bridge for Fortress STM32 input.

`status` checks the active controllers and samples both feedback topics
through one ROS participant. Expect one controller manager, one publisher
each for `/clock` and `/joint_states`, and increasing timestamps on both. In
STM32 mode, expect one bridge publishing `/stm32_joy`, a `sim_joystick`
subscriber, and the arm controller subscribing to
`/arm_trajectory_controller/joint_trajectory`. A neutral Joy stream can
come from the watchdog. The relay and integration tests use non-neutral
frames to establish that input actually reached the bridge.

## Oracle validation on 2026-11-30

- Ubuntu 22.04.5 aarch64, Python 3.10.12, ROS 2 Humble and Fortress 6.18.0.
  Humble's controller manager and Fortress plugin were already installed.
  Installing `ros-humble-ros2controlcli` 2.54.4 restored `ros2 control -h`
  and `ros2 control list_controllers`. The workspace dependency check passed
  with the documented `ament_python` rosdep exception.
- PR #12 (`7c4e82c`) configures hosted Humble/Fortress CI and explicitly
  installs the control CLI. PR #14 (`f1ca218`) adds graph and feedback
  assertions, but its focused workflow command contains an unterminated
  quotation. The Oracle test incorporates the graph assertions directly.
  [PR #12](https://github.com/nlmehmet/ros2-robot-arm/pull/12) ·
  [PR #14](https://github.com/nlmehmet/ros2-robot-arm/pull/14)
- The pre-existing domain-0 Gazebo process had both controllers active
  and advancing Gazebo world time. A short ROS CLI discovery reported
  `/joint_states` as unknown. A persistent diagnostic later confirmed one
  broadcaster and increasing joint-state timestamps from 47,662.950 to
  47,664.440 seconds. The domain-0 graph had no ROS clock publisher or
  STM32 bridge. The existing process and Guardian service were left running.
- The isolated domain-92 launcher refused a missing relay PTY and rejected a
  second launch. With a virtual PTY, both controllers were active. The ROS
  clock advanced from 2.946 to 6.533 seconds and joint-state timestamps from
  5.270 to 6.530 seconds. The graph showed one STM32 bridge, one teleop
  consumer and the expected trajectory route.
- Five packages built. The structural Python suite passed 20 tests. Colcon
  reported 12 results with zero errors, failures or skips, including
  headless launch, motion fault handling, simulation joystick, virtual
  STM32 motion and serial reader exclusivity. The STM32 simulation test
  checked non-neutral Joy mapping, watchdog latching, hangup, and explicit
  rearm.
- The separate relay test used a virtual COM port and real loopback SSH.
  It verified frame delivery to ROS, CRC and sequence checks, neutral
  watchdog output, reconnect, explicit rearm after a counter reset and PTY
  cleanup after sender shutdown. The test runs used the existing checkout,
  including its local relay and bridge edits.
- Physical STM32 validation was unavailable during this run. The receiver
  symlink and local USB serial devices were absent. The above results use
  simulated input and simulated joint motion.
