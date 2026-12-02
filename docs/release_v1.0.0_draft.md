# v1.0.0 university demonstration · draft

## Demonstration

Start from the three-terminal Windows shortcut with the STM32 attached over
USB. Show the joystick axes and deadman, select the three joint pairs with
F6–F8 while RViz2 is focused, and demonstrate independent and simultaneous X/Y.
Use Move Camera to orbit the live six-axis model. The shorter desktop launcher
provides base and shoulder control. The source-files launcher opens the
checkout for the firmware and model walkthrough.

## Included

ROS 2 Humble packages, a six-joint teaching model, Gazebo Fortress launch,
STM32F103C8T6 input firmware sources, Windows/WLS operator scripts and
a Turkish walkthrough. An existing static RViz screenshot and measured
simulation telemetry accompany the project.

## Release gates

- Review the stabilization pull request and CI. Merge only after maintainer approval.
- Rehearse COM3 recovery on the classroom machine. The local 10-minute
  supervised window passed, and intermittent faults remain documented.
- Record a presentation video and verify the classroom machine and backup
  offline demonstration. Recheck optional paths only if presented.
- Review license notices, provisional package contact metadata, and the
  development USB VID/PID before distribution. A physical robot and
  safety certification are outside the release.

See the [engineering audit](engineering_audit.md) for measured results and
remaining checks. This is a draft without a Git tag or published release.
