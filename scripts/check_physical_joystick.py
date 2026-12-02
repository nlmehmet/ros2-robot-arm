"""Guided COM3 acceptance for the default simulated joint, with an explicit rearm step."""

import argparse
import os
from pathlib import Path
import signal
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import Joy, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('session', type=Path)
parser.add_argument('relay_pid', type=int)
parser.add_argument('--step-timeout', type=int, default=75)
args = parser.parse_args()
if args.step_timeout < 1:
    parser.error('step timeout must be positive')
args.session = args.session.resolve(strict=True)
relay = Path(__file__).with_name('wsl_serial_relay.py').resolve()
relay_fd = os.pidfd_open(args.relay_pid)
relay_args = Path(f'/proc/{args.relay_pid}/cmdline').read_bytes().rstrip(b'\0').split(b'\0')
if len(relay_args) != 4 or relay_args[1] != os.fsencode(relay) or relay_args[-1] != os.fsencode(args.session / 'joystick.tty'):
    parser.error('relay PID must be the serial relay for the selected operator session')
rclpy.init()
node = rclpy.create_node('wsl_physical_acceptance')
q = axis = None
held = False
commands = 0
last_target = None
bound = 3.12159

def joy(msg):
    global held, axis
    held = bool(msg.buttons[0])
    axis = msg.axes[0]

def pose(msg):
    global q
    q = msg.position[msg.name.index('joint_1')]

def waypoint(msg):
    global commands, last_target
    if msg.joint_names == ['joint_1']:
        commands += 1
        last_target = msg.points[0].positions[0]
        assert -bound <= last_target <= bound

def tick():
    rclpy.spin_once(node, timeout_sec=0.05)

def wait(predicate, timeout=args.step_timeout):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise RuntimeError(f'condition timed out q={q} axis={axis} held={held} commands={commands}')
        tick()

def settle(seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        tick()

def press(direction=None, distance=0.13):
    started = q

    def moved():
        if not held or abs(axis) <= 0.3:
            return False
        sign = 1 if axis > 0 else -1
        return (direction is None or direction == sign) and (q - started) * sign > distance

    wait(moved)
    sign = 1 if axis > 0 else -1
    print(f'PASS motion direction={sign:+d}: {started:.5f} -> {q:.5f} rad, axis={axis:.3f}', flush=True)
    return sign

def released():
    wait(lambda: not held)
    settle(0.35)
    count = commands
    before = q
    settle(0.60)
    assert commands == count and abs(q - before) < 0.01, (count, commands, before, q)
    print(f'PASS released deadman: no further waypoints, hold at {q:.5f} rad', flush=True)

def wait_result(future, timeout):
    wait(future.done, timeout)
    return future.result()

def prompt(text):
    print('GUIDE ' + text, flush=True)

node.create_subscription(Joy, '/stm32_joy', joy, qos_profile_sensor_data)
node.create_subscription(JointState, '/joint_states', pose, qos_profile_sensor_data)
node.create_subscription(JointTrajectory, '/arm_trajectory_controller/joint_trajectory', waypoint, 20)
action = ActionClient(node, FollowJointTrajectory, '/arm_trajectory_controller/follow_joint_trajectory')
try:
    wait(lambda: q is not None and axis is not None and not held, 8)
    prompt('1: deadman basılı, kolu sağa ve sonraki bildirim gelene kadar sabit tutun.')
    right_sign = press()
    outward = 'sağa' if right_sign == 1 else 'sola'
    inward = 'sola' if right_sign == 1 else 'sağa'
    prompt('2: deadman ve joysticki bırakıp ortalayın.')
    released()
    prompt('3: deadman basılı, kolu sola ve sonraki bildirim gelene kadar sabit tutun.')
    press(-right_sign)
    prompt('4: deadman ve joysticki bırakıp ortalayın. Bir sonraki bildirim gelene kadar dokunmayın.')
    released()

    assert action.wait_for_server(timeout_sec=5)
    goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(
        joint_names=['joint_1'],
        points=[JointTrajectoryPoint(positions=[3.09], time_from_start=Duration(sec=7))],
    ))
    handle = wait_result(action.send_goal_async(goal), 8)
    assert handle.accepted
    result = wait_result(handle.get_result_async(), 15)
    assert result.status == GoalStatus.STATUS_SUCCEEDED, result
    wait(lambda: abs(q - 3.09) < 0.005, 5)
    prompt(f'5: deadman basılı, joysticki {outward} tam itin ve geri dönme bildirimi gelene kadar tutun.')
    wait(lambda: held and axis > 0.5 and last_target is not None and abs(last_target - bound) < 1e-5
         and q > bound - 0.02)
    print(f'PASS software stop: measured {q:.5f}, waypoint {last_target:.5f} rad', flush=True)
    prompt(f'6: deadman basılı kalabilir. Şimdi joysticki {inward} tam itin ve sonraki bildirim gelene kadar tutun.')
    press(-1)
    prompt('7: deadman ve joysticki bırakıp ortalayın.')
    released()

    prompt(f'8: deadman basılı, joysticki {inward} itin ve sonraki bildirime kadar, hareket dursa bile, basılı tutun.')
    press(-1)
    fault_before = (args.session / 'launch.log').read_text().count('Joystick link fault latched')
    relay_before = (args.session / 'relay.log').read_text().count('Serial relay available')
    # Deliberate short loss of the private relay without resetting the STM32.
    try:
        signal.pidfd_send_signal(relay_fd, signal.SIGSTOP)
        settle(0.60)
    finally:
        signal.pidfd_send_signal(relay_fd, signal.SIGCONT)
    wait(lambda: (args.session / 'launch.log').read_text().count('Joystick link fault latched') > fault_before, 5)
    wait(lambda: (args.session / 'relay.log').read_text().count('Serial relay available') > relay_before, 10)
    count = commands
    before = q
    settle(0.6)
    assert not held and commands == count and abs(q - before) < 0.01
    print('PASS transport loss, neutral Joy, transport auto-reopen with motion latched', flush=True)

    launch_log = args.session / 'launch.log'
    rearms = launch_log.read_text().count('Serial port reopened')
    releases = launch_log.read_text().count('Fresh released sample received')
    prompt('9: Deadman ve joystick aynı konumda kalsın. Test operatörü ikinci terminalden armctl.sh rearm komutunu bir kez çalıştırmalı.')
    wait(lambda: launch_log.read_text().count('Serial port reopened') > rearms)
    settle(1.0)
    assert not held and commands == count and abs(q - before) < 0.01
    assert launch_log.read_text().count('Fresh released sample received') == releases, (
        'Deadman was released before the held-rearm check completed'
    )
    print('PASS rearm did not admit held deadman', flush=True)
    # Watch the receiver accept the real release instead of counting synthetic neutral Joy.
    prompt('10: şimdi deadman ve joysticki bırakıp ortalayın.')
    wait(lambda: launch_log.read_text().count('Fresh released sample received') > releases)
    prompt(f'11: deadman basılı, joysticki {outward} itin ve sonraki bildirime kadar tutun.')
    press(+1)
    prompt('12: deadman ve joysticki bırakıp ortalayın.')
    released()
    print('PASS physical COM3 acceptance completed', flush=True)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
    os.close(relay_fd)
