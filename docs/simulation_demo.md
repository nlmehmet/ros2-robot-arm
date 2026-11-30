# Simulation telemetry demonstration

The existing virtual STM32 joystick integration test drives the real Gazebo Fortress simulation via the ROS serial bridge, guarded controller and simulated joint feedback. The optional `ROBOT_ARM_CAPTURE_TRACE=1` mode records a bounded series of timestamped joint state values, sampled from actual `/joint_states` data. The full CI suite also checks unique ROS graph nodes, publisher routing and advancing simulation time.

The test writes a compact `DEMO_TRACE_JSON` record only after the simulation regression has passed its motion, timeout and reconnect assertions. Trace samples are in seconds and radians; no artificial interpolation or physical hardware claims are made. The record can be used for a telemetry-based animated visualization. A telemetry animation is not a Gazebo GUI recording or RViz screenshot.

The existing controller and firmware code are unchanged. The new graph regression and trace capture require their own CI pass before integration.
