# Phase 3 motion and fault checks

Use Ubuntu 22.04, ROS 2 Humble, and Gazebo Fortress with the dependencies
listed in the [Phase 2B guide](phase2b_control.md). Run from the checkout root.

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
colcon test --packages-select robot_arm_bringup --event-handlers console_direct+
colcon test-result --verbose
```

The colcon test picks a ROS domain from 20–89 and checks that it is empty.
Set `ROBOT_ARM_PHASE3_DOMAIN` to a known unused domain if needed. The runner
uses localhost ROS discovery and a fresh Ignition partition for each launch.
For an isolated run with a specific unused domain, use:

```bash
python3 src/robot_arm_bringup/test/test_phase3_motion.py --domain 92
```

The test runs the installed headless Fortress launch and checks:

- Exactly one reference arm spawns, both controllers activate, and fresh joint
  states describe all six joints at the initial pose.
- A six-joint action succeeds and each measured joint reaches its target within
  0.02 rad. The runner prints controller states and per-joint errors.
- An out-of-range action is rejected and all six joints hold their prior
  positions within 0.02 rad for 0.5 simulated seconds.
- An accepted in-range goal with tight position and time tolerances terminates
  as `ABORTED` with `GOAL_TOLERANCE_VIOLATED`.
- A separate slow goal starts moving. The test client waits 0.35 wall-clock
  seconds for a result, then cancels the still-active goal. The action reports
  `CANCELED` and all six joints hold within 0.02 rad for 0.5 simulated seconds.
- A fresh six-joint command succeeds after the faults. A two-joint reversal and
  a shoulder goal at 1.549 rad followed by a return exercise gravity-loaded
  tracking and recovery near the 1.57 rad physical stop. Both runs shut down
  cleanly and clear ROS nodes and Ignition endpoints. The second run confirms the
  initial pose and repeats nominal motion in a fresh world.

The timeout and cancellation logic belongs to the test client. The test prints
each launch log directory. Hardware and GUI checks are outside its scope.

With the original illustrative masses, the shoulder can see up to 14.74 Nm
of static gravity torque against its 5 Nm effort limit. On Fortress 6.18,
the baseline reversal from `joint_1=-0.6`, `joint_2=-0.4` toward zero
aborted after the position deadline, with the shoulder at approximately
−1.57 rad. The Fortress launch uses one quarter of the illustrative masses and
inertias, reducing peak shoulder gravity torque to about 3.68 Nm. The physical
joint limits, command clearances, gravity, collisions and trajectory tolerances
retain their original values.

The Fortress Xacro treats each visible link as a lighter uniform solid
cylinder of the same dimensions. Scaling mass and all principal moments by
the same factor preserves the center of mass and radius of gyration of each
link. The shoulder torque estimate sums each downstream mass times gravity
and its maximum lever arm. It is a static upper bound and leaves about
1.32 Nm of the model's 5 Nm shoulder limit. The estimate excludes transient
acceleration and contact loads. Link masses, motor dynamics and inertias are
illustrative and have not been identified from the physical arm.
