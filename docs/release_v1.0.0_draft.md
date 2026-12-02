# v1.0.0 university demonstration

Prepared release notes. Publication and tagging await maintainer approval.

## Highlights

- Six-joint ROS 2 Humble and Gazebo Fortress simulation for Ubuntu 22.04 on
  Windows WSL2. The STM32F103C8T6 joystick controls the simulated arm through
  the local Windows COM3 relay. Physical actuation remains outside scope.
- Three joint pairs with independent and simultaneous X/Y input. Select a
  pair with **1–3** in the operator terminal or native **F6–F8** in the
  focused RViz2 window. Both paths use the same ROS mode service. The
  Windows global hotkey helper was removed.
- Three desktop shortcuts for fixed-pair operation, the selectable
  three-terminal session, and the WSL source directory. RViz2 retains its
  Orbit view, Move Camera tool and 15 FPS target. The installed workspace
  runs locally offline.
- Centered deadman release and fresh press, the input watchdog, trajectory
  limits and explicit rearm stay in force after a COM3 interruption.

## Verification

- The native RViz2 implementation accepted 14 physical F6/F7/F8 presses
  across three starts of the same launcher, including focus changes.
  Operator snapshots captured 13 resulting modes. One intermediate change
  occurred between samples. The operator subsequently confirmed the
  shortcuts during actual use.
- A held deadman blocked movement across native mode selection. After
  release and a fresh centered press, physical joystick input moved
  simulated J5 +22.79°.
- Physical joystick acceptance covered all six joints and independent and
  diagonal base/shoulder input. The synthetic PTY regression provides the
  separate all-joint bidirectional tests. A supervised COM3 session ran
  621.4 seconds without a logged interruption.

## Before publication

- Review [PR #18](https://github.com/nlmehmet/ros2-robot-arm/pull/18) and its
  GitHub Actions results. Obtain approval before merge and release.
- Rehearse the classroom and offline backup demonstrations and record the
  full presentation. Intermittent COM3 faults remain documented. Use
  explicit rearm after recovery.
- Review license notices, provisional maintainer metadata and the development
  USB VID/PID before distribution. See the [engineering audit](engineering_audit.md)
  for evidence and the remaining limitations.
