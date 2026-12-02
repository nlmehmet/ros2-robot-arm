# Stabilization engineering audit

## Scope and implementation

The candidate targets Windows 11 WSL2, Ubuntu 22.04, ROS 2 Humble and
Gazebo Fortress 6.18.0. It actuates a simulation only. The operator
supervisor owns one Fortress server and its controller manager, an
optional COM3 relay and RViz2. The two monitoring terminals read the
same supervisor's snapshot. Terminal 1–3 and RViz2 F6–F8 select
the same ROS mode parameters. The default pair is J1/J2.

| Subsystem | Audit finding |
| --- | --- |
| Firmware | PA0/PA1 read X/Y, PB0 is active low, CDC sends signed axes, button bits, sequence and CRC at a nominal 20 ms frame interval. Firmware source is unchanged and the physical board was not reflashed. |
| Transport | Windows owns COM3 through `usbser`. The exclusive reader forwards bytes through local WSL interop into a private PTY. A bounded retry does not clear the ROS fault latch. |
| Teleop and controller | Physical input requires centered release and fresh press. A mode change holds until the previous bounded waypoint expires. The input watchdog uses steady time. The trajectory controller validates partial and full requests against the URDF bounds with 0.02 rad interior clearance. |
| Model | Links are uniform cylinders with center-of-mass frames at half-length. Simulation multiplies each mass and inertia component by 0.25 at fixed geometry and gravity −9.81 m/s². Collision cylinders match the visuals, with an anchored base. There is no calibrated joint friction, load, actuator torque-speed curve or hardware collision qualification. |
| J3 and tolerances | J3 rotates around local Y with model limits ±2 rad, 1 rad/s and 4 N·m. Its interior bounds are ±1.98 rad. Controller goal tolerance is 0.02 rad per joint and goal time is 1.0 s. The audit preserves these values. |
| View and operator | Orbit uses the existing saved distance, focal point, pitch and yaw with a 15 FPS target. Move Camera is listed first. The source-files shortcut resolves the checkout through `wslpath`. |
| Repository | Reviewed scope since `932a574`. No tracked build/install directories, session logs, desktop link binaries, private keys or matching token patterns were found in the scanned tree. The published media are deliberate proof artifacts. Runtime paths are computed locally. |

See the [model drawing](reference_robot_model.md#technical-reference-drawing),
[wiring](stm32_joystick_firmware.md) and [operator instructions](joystick_operator_tr.md).

## Observed defects and corrections

- The simple and three-terminal launch paths previously selected different
  X/Y behavior. Both start on J1/J2. The three-terminal shortcut enables
  the other two pairs and keeps the simple shortcut available.
- The guided audit captured physical F8 presses in RViz2 without a mode
  change. Terminal key 3 still worked. A follow-up Windows trace captured
  actual `WM_HOTKEY` notifications for all three keys with the RViz2
  RemoteApp focused. The helper discarded those notifications whenever a
  WSLg window had focus and depended on sampled key state. A historical
  revision processed the queued notifications regardless of focus. The
  native RViz2 integration below removes that whole Windows input path.
- The reported near-zero elbow angle was captured with Mod 3 selected.
  Sustained physical Mod 2 input subsequently crossed that angle in both
  directions without a stall or tolerance abort. No model or control
  limit was changed.
- The Windows serial read timeout was 500 ms, longer than the 250 ms WSL
  forwarding deadline. A silent COM read could therefore appear only
  as a WSL timeout. The reader now reports the first short native
  read gap, keeps its 500 ms failure budget, and checks its interop
  heartbeat between read attempts. The WSL deadline, ROS watchdog,
  retries and explicit rearm policy are preserved.

## Physical-device evidence

| Test | Evidence |
| --- | --- |
| Independent directions and diagonal | Four physical STM32 stick directions moved the selected base or shoulder. A diagonal sent both names in one trajectory and measured J1 +3.02° and J2 −3.56°. |
| Elbow | Physical X input in Mod 2 measured −2.40° to +62.53°, then returned through −2.40° and reached −39.83°. |
| RViz-focused hotkeys | Physical laptop F6, F7 and F8 selected modes 1, 2 and 3. Post-selection physical joystick samples measured J1 +29.39°, J3 +31.89° and J6 +8.24°. |
| Deadman and COM fault | Release stopped new trajectories. A COM3 loss latched the link. Transport reopen did not resume motion. With operator authorization, one explicit rearm awaited a fresh released sample before a deliberate press restored control. |
| Six-joint final acceptance | The final guided session measured independent single-axis commands and matching Gazebo motion on all six joints. See the measurements below. |
| COM3 supervised window | 621.4 seconds with 3,099 current healthy samples. No relay gap, retry or ROS watchdog latch was logged in this window. Long-term reliability remains unresolved. |

The final guided physical run recorded the following representative intervals.
Each interval contained a pressed deadman, the other axis inside the 0.10
dead zone, and a one-joint trajectory. The positions are sampled Gazebo
feedback during the interval, in degrees.

| Joint | Mode and axis | Start | End | Change |
| --- | --- | ---: | ---: | ---: |
| J1 | 1 X+ | +57.51° | +82.30° | +24.78° |
| J2 | 1 Y+ | −56.61° | −43.97° | +12.64° |
| J3 | 2 X+ | +0.69° | +33.96° | +33.27° |
| J4 | 2 Y− | 0.00° | −19.99° | −19.99° |
| J5 | 3 X+ | +0.01° | +36.19° | +36.18° |
| J6 | 3 Y− | −0.20° | −28.85° | −28.66° |

This table verifies each physical input path. Full bidirectional coverage
for all six joints is from the synthetic PTY regression. The separate
physical J1/J2 and J3 evidence above covers both directions.

The recorded angles are Gazebo feedback driven by a real STM32 joystick.
The earlier static RViz screenshot and the PTY GIF retain their original
capture methods. The screenshot and GIF are linked in the [README](../README.md).

### Historical Windows hotkey recurrence check

The same Windows desktop shortcut started three independent sessions. The
operator used the physical laptop keyboard. Windows notifications, foreground
window and observed ROS mode were matched in all 18 presses:

| Cycle | RViz2-focused presses | Verification |
| --- | ---: | --- |
| 1 | 6/6 | Startup sequence and another sequence after leaving and returning to RViz2 |
| 2 | 6/6 | Three presses before and three after a controlled Windows COM3 reader interruption and explicit operator rearm |
| 3 | 6/6 | Startup sequence and another sequence after more than six minutes of uptime and a focus change |

Terminal keys 1–3 selected all three pairs before the correction. During
cycle 2 the physical joystick remained blocked while the fault was latched.
The port reopened and the operator used R with the deadman released. After
the hotkey check and a deliberate fresh press, physical X input moved the
simulated base +34.39°. Keystrokes alone issued no trajectory waypoints. All
three sessions shut down cleanly, and Windows allowed all three registrations
again after the final shutdown. A subsequent operator report found another
miss. These historical checks apply to the retired Windows helper.

### Native RViz2 mode shortcuts

The latest reported interruption was not captured live. The saved session
showed a ready Windows helper, accepted mode changes and healthy COM3
feedback before its last snapshot. A new legacy session passed the short
reproduction. When the Windows registration helper was stopped for a
diagnostic, X11 captured physical KeyPress events for all three keys in
the RViz2 window. This directly verified the input route used by the new
Qt window shortcuts. The RViz plugin sends only the existing atomic
mode and individual-selection parameters. The teleop node still owns all
movement interlocks. The paired operator launch creates its RViz config
from the existing reference view; reference and fixed-pair launches keep
using the unchanged static configuration.

The physical laptop keyboard and RViz service log matched 14 accepted
F6/F7/F8 presses over three starts using the same desktop shortcut. The
operator snapshots also captured the resulting mode in 13 cases. One
rapid intermediate change was between snapshot samples. Focus changes
and a physical F7 press in Chrome were also checked; the latter issued
no robot mode request. Terminal keys 1–3 still selected their pairs.
With the deadman held across an RViz mode change, full physical X
deflection issued no trajectory command. A fresh centered press after
release then moved simulated J5 +22.79°. The sessions shut down cleanly.
The operator subsequently confirmed the native shortcuts during actual use.
That confirmation is reported separately from the measured 14-press run.

## Desktop and camera acceptance

The existing three-terminal shortcut started COM3, headless Fortress and
RViz2 and was closed cleanly after supervision. The original single-terminal
shortcut started the fixed J1/J2 mode. Windows Explorer opened the exact
local WSL checkout through the existing source-files shortcut. The
[local RViz screenshot](media/rviz-wsl2-operator.png) shows the selected
Move Camera tool, the live arm at a nonzero pose and the displayed 15 fps.

## Automated and offline evidence

- Five ROS packages built during the WSL2 stabilization audit. For the
  native RViz2 change, `robot_arm_bringup` built, 19 structural checks
  passed, and the focused `reference_arm_launch` test passed.
- The synthetic PTY regression exercised all six joints bidirectionally,
  paired simultaneous input, software-limit recovery, fault latching,
  explicit rearm and held-button protection. These checks are distinct
  from physical keyboard and device evidence.
- Loopback-only WSL allowed headless startup and shutdown with built
  packages. RViz2 mode selection uses the existing local ROS service.
- Existing hosted firmware validation checked the wire codec and built ARM
  binaries. No firmware was flashed during this audit.

## COM3 reliability and rclpy report

Historical native Windows logs captured `0x800703E3` on COM read, with
some faults near sleep or resume and other faults without a matching
power event in the queried interval. This Windows code identifies
cancelled I/O and does not identify the initiator. The later physical
hotkey test also recorded a WSL serial stream timeout with no matched
power event. A native timing marker can now separate a silent COM read
from a gap observed only at WSL. The available evidence does not
identify a hardware, driver or sleep root cause for every failure.
The supervised 621.4-second window on the updated reader included the
physical six-joint sequence and subsequent idle time with the switch
released. All 3,099 sampled operator snapshots reported healthy reception.
The relay and bridge logs did not record a read gap, reconnect attempt
or fault latch in that session. This measurement demonstrates a bounded
session and does not reproduce or resolve the intermittent Windows fault.

The reported subscription `RuntimeError` has no matching traceback
in the retained normal-session logs. The distinct local diagnostic
observer traceback captured during a manual SIGINT ends in
`KeyboardInterrupt` inside `rclpy.spin_once`. That observer is a
temporary test process outside the operator stack. The production
supervisor owns ROS nodes in a single thread, destroys them after
leaving the spin loop, then shuts down its ROS context. Active
controller and joint feedback during the physical tests give no
evidence of a normal-operation subscription failure. The exact
reported exception remains unclassified pending its full traceback
and whether it occurred during operation or shutdown.

### COM3 startup bench check

On the local WSL2 machine, eight independent starts of the production COM3
relay passed. Each private PTY delivered at least ten CRC-valid STM32 frames
with advancing sequence numbers and a released switch. Process start to
first valid frame ranged from 1.27 to 1.34 seconds, including Windows
device lookup and PowerShell startup. ROS, Gazebo and RViz were stopped.

In a direct Windows serial read, both control lines low and RTS alone
produced zero bytes. DTR with RTS low produced bytes within 16 ms. Dropping
DTR stopped the stream and reasserting it restored bytes within 19 ms.
The production reader already asserts DTR and leaves RTS disabled, matching
the CDC implementation, which gates on DTR and ignores RTS.

Powering the same board with the stick held to the right reproduced the
zero-byte startup symptom. Windows exposed COM3 and opened it with DTR,
but three consecutive attempts received zero bytes. Returning the stick to
center after startup, reopening COM3, and changing DTR/RTS in a direct
Windows reader all left the stream silent. The firmware averages its
startup center before sending frames. A rejected center latches its input
fault until reset while the USB device can still enumerate. This explains
the controlled reproduction. The original startup event had the same
Windows timeout signature and no matching Windows sleep/resume event.
Its stick position was not recorded. The separate in-session
`0x800703E3` interruptions remain unresolved.

Powering the board again with the stick centered restored traffic. Five
more independent relay starts delivered valid advancing idle frames.
The first observed sequence after the power cycle was 2. Two additional
headless launches through `armctl.sh start --windows-com COM3 --headless`
reached ROS readiness with both controllers active and shut down cleanly.

For startup, center the stick and release the deadman before applying USB
power. If an already silent port exhausts the retry budget, power-cycle the
board with the stick centered and launch a new operator session. The
firmware calibration, DTR/RTS setup, relay deadlines and ROS rearm behavior
were left unchanged.

## Publication review

Keep the default branch and the remote branches with unique work.
The refreshed remote inventory contains 22 branch heads, including the
active `stabilize/wsl2-operator` branch for PR #18. Seventeen other non-main
branches are ancestors of main. Before removing one in a separate review,
check its PR, tags, links and workflows. The merged cleanup candidates are:

- CI: `ci/ros-humble-simulation-validation`, `ci/stm32-offline-validation`.
- Documentation: `docs/portfolio-readiness`, `docs/rviz-visual-evidence`.
- Implementation history: `feat/headless-gazebo-smoke`,
  `feat/phase2b-gazebo-control`, `feat/phase3-motion-fault-tests`,
  `feat/phase4-sim-joystick`, `feat/phase5-stm32-buffered-transport`,
  `feat/phase5-stm32-host-mock`, `feat/phase5-stm32-serial-transport`,
  `feat/phase5-stm32-watchdog`, `feat/reference-6dof-description`,
  `feat/ros2-humble-scaffold` and `feat/simulation-operator-tools`.
- Integration and test history: `integration/portfolio-simulation` and
  `test/portfolio-demo-evidence`.

Keep these three branch heads because their commits are absent from main:

| Branch | Unique commits relative to main | Disposition |
| --- | ---: | --- |
| `evidence/rviz-46492980382` | 1 | Preserve the original reviewed screenshot evidence commit |
| `review/oracle-arm64-readiness` | 2 | Preserve Oracle runtime evidence and the remote relay work |
| `test/oracle-runtime-readiness` | 2 | Preserve separate Oracle readiness checks |

Check references again after any future merges. No branch deletion is part of this audit.

The [prepared v1.0.0 release notes](release_v1.0.0_draft.md) list classroom
presentation and distribution gates. Release and tag publication await approval.
