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
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class AcceptanceWindow:
    def __init__(self):
        import tkinter as tk

        self.root = tk.Tk()
        self.root.title('Robot kolu · Joystick kabul testi')
        self.root.attributes('-topmost', True)
        self.root.configure(bg='#172233', padx=24, pady=20)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.closed = False
        self.clicked = False
        self.label = tk.Label(self.root, text='', font=('Sans', 15), fg='white',
                              bg='#172233', justify='left', wraplength=490,
                              anchor='w', width=45, height=5)
        self.label.pack(fill='x')
        self.button = tk.Button(self.root, command=self.click, state='disabled', padx=12, pady=5)
        self.button.pack(anchor='e')

    def close(self):
        self.closed = True

    def click(self):
        self.clicked = True
        self.button.configure(state='disabled')

    def show(self, text, button=None):
        self.clicked = False
        self.label.configure(text=text)
        self.button.configure(text=button or 'Ölçüm sürüyor', state='normal' if button else 'disabled')
        self.root.bell()
        self.root.update()

    def update(self):
        self.root.update()
        if self.closed:
            raise KeyboardInterrupt


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('session', type=Path)
parser.add_argument('relay_pid', type=int)
parser.add_argument('--step-timeout', type=int, default=75)
parser.add_argument('--gui', action='store_true')
args = parser.parse_args()
if args.step_timeout < 1:
    parser.error('step timeout must be positive')
args.session = args.session.resolve(strict=True)
relay = Path(__file__).with_name('wsl_serial_relay.py').resolve()
relay_fd = os.pidfd_open(args.relay_pid)
relay_args = Path(f'/proc/{args.relay_pid}/cmdline').read_bytes().rstrip(b'\0').split(b'\0')
if len(relay_args) != 4 or relay_args[1] != os.fsencode(relay) or relay_args[-1] != os.fsencode(args.session / 'joystick.tty'):
    parser.error('relay PID must be the serial relay for the selected operator session')
window = AcceptanceWindow() if args.gui else None
rclpy.init()
node = rclpy.create_node('wsl_physical_acceptance')
q = axis = None
held = False
joy_at = -float('inf')
commands = 0
last_target = None
bound = 3.12159
launch_log = args.session / 'launch.log'
relay_log = args.session / 'relay.log'
last_fault = 0
next_link_check = 0


class LinkInterrupted(RuntimeError):
    pass

def joy(msg):
    global held, axis, joy_at
    held = bool(msg.buttons[0])
    axis = msg.axes[0]
    joy_at = time.monotonic()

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
    if window:
        window.update()

def wait(predicate, timeout=args.step_timeout, check_link=False):
    deadline = time.monotonic() + timeout
    while not predicate():
        if check_link:
            check_serial()
        if time.monotonic() >= deadline:
            raise RuntimeError(f'condition timed out q={q} axis={axis} held={held} commands={commands}')
        tick()

def settle(seconds, check_link=False):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if check_link:
            check_serial()
        tick()

def press(direction=None, distance=0.13, seconds=1.0):
    started_at = started_position = direction_seen = None

    def moved():
        nonlocal started_at, started_position, direction_seen
        now = time.monotonic()
        if not held or abs(axis) <= 0.3 or now - joy_at > 0.15:
            started_at = None
            return False
        sign = 1 if axis > 0 else -1
        if direction is not None and direction != sign:
            started_at = None
            return False
        if started_at is None or direction_seen != sign:
            started_at, started_position, direction_seen = now, q, sign
        return now - started_at >= seconds and (q - started_position) * sign >= distance

    wait(moved, check_link=True)
    print(f'PASS motion direction={direction_seen:+d}: {started_position:.5f} -> {q:.5f} rad, '
          f'sustained={time.monotonic() - started_at:.2f}s', flush=True)
    return direction_seen

def released():
    wait(lambda: not held, check_link=True)
    settle(0.35, check_link=True)
    count = commands
    before = q
    settle(0.60, check_link=True)
    assert commands == count and abs(q - before) < 0.01, (count, commands, before, q)
    print(f'PASS released deadman: no further waypoints, hold at {q:.5f} rad', flush=True)

def wait_result(future, timeout):
    wait(future.done, timeout)
    return future.result()

def prompt(text, button=None):
    print('GUIDE ' + text, flush=True)
    if window:
        window.show(text, button)


def check_serial():
    global last_fault, next_link_check
    now = time.monotonic()
    if now < next_link_check:
        return
    next_link_check = now + 0.2
    faults = launch_log.read_text().count('Joystick link fault latched')
    if faults != last_fault:
        last_fault = faults
        raise LinkInterrupted('Joystick link fault during acceptance')


def operator_step(text, measure):
    for attempt in range(2):
        prompt(text)
        try:
            return measure()
        except LinkInterrupted:
            if attempt or not window:
                raise
            prompt('Seri bağlantı kesildi. Deadman düğmesini bırakın ve joysticki ortalayın.')
            wait(lambda: (args.session / 'joystick.tty').exists(), 15)
            rearm_explicitly()


def rearm_explicitly():
    rearms = launch_log.read_text().count('Serial port reopened')
    releases = launch_log.read_text().count('Fresh released sample received')
    if window:
        prompt('Deadman düğmesini bırakıp joysticki ortalayın. Sonra Yeniden kur düğmesine tıklayın.',
               button='Yeniden kur')
        wait(lambda: window.clicked)
        client = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        try:
            wait(client.service_is_ready, 3)
            response = wait_result(client.call_async(Trigger.Request()), 3)
            if not response.success:
                raise RuntimeError(response.message)
        finally:
            node.destroy_client(client)
    else:
        prompt('Deadman düğmesini bırakıp joysticki ortalayın. İkinci terminalde armctl.sh rearm çalıştırın.')
    wait(lambda: launch_log.read_text().count('Serial port reopened') > rearms)
    wait(lambda: launch_log.read_text().count('Fresh released sample received') > releases)
    print('PASS explicit rearm and fresh physical release', flush=True)

node.create_subscription(Joy, '/stm32_joy', joy, qos_profile_sensor_data)
node.create_subscription(JointState, '/joint_states', pose, qos_profile_sensor_data)
node.create_subscription(JointTrajectory, '/arm_trajectory_controller/joint_trajectory', waypoint, 20)
action = ActionClient(node, FollowJointTrajectory, '/arm_trajectory_controller/follow_joint_trajectory')
try:
    wait(lambda: q is not None and axis is not None and not held, 8)
    if window:
        prompt('Joystick ortada ve deadman bırakılmışken Başla düğmesine tıklayın.', button='Başla')
        wait(lambda: window.clicked)
    right_sign = operator_step('1: Deadman basılıyken joysticki SAĞA itin. Bırakma işaretine kadar tutun.',
                               lambda: press(distance=0.55, seconds=3))
    outward = 'sağa' if right_sign == 1 else 'sola'
    inward = 'sola' if right_sign == 1 else 'sağa'
    operator_step('2: Deadman düğmesini bırakıp joysticki ortalayın.', released)
    operator_step('3: Deadman basılıyken joysticki SOLA itin. Bırakma işaretine kadar tutun.',
                  lambda: press(-right_sign, distance=0.55, seconds=3))
    operator_step('4: Deadman düğmesini bırakıp joysticki ortalayın. Sınır testi hazırlanıyor.', released)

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
    operator_step(f'5: Deadman basılıyken joysticki {outward} tam itin. Yön değiştirme işaretini bekleyin.',
                  lambda: wait(lambda: held and axis > 0.5 and last_target is not None
                               and abs(last_target - bound) < 1e-5 and q > bound - 0.02,
                               check_link=True))
    print(f'PASS software stop: measured {q:.5f}, waypoint {last_target:.5f} rad', flush=True)
    operator_step(f'6: Deadman basılıyken joysticki {inward} tam itin. Bırakma işaretini bekleyin.',
                  lambda: press(-1))
    operator_step('7: Deadman düğmesini bırakıp joysticki ortalayın.', released)

    operator_step(f'8: Deadman basılıyken joysticki {inward} itin. Hareket dursa bile işarete kadar tutun.',
                  lambda: press(-1))
    fault_before = launch_log.read_text().count('Joystick link fault latched')
    relay_before = relay_log.read_text().count('Serial relay available')
    # Deliberate short loss of the private relay without resetting the STM32.
    try:
        signal.pidfd_send_signal(relay_fd, signal.SIGSTOP)
        settle(0.60)
    finally:
        signal.pidfd_send_signal(relay_fd, signal.SIGCONT)
    wait(lambda: launch_log.read_text().count('Joystick link fault latched') > fault_before, 5)
    wait(lambda: relay_log.read_text().count('Serial relay available') > relay_before, 10)
    count = commands
    before = q
    settle(0.6)
    assert not held and commands == count and abs(q - before) < 0.01
    print('PASS transport loss, neutral Joy, transport auto-reopen with motion latched', flush=True)

    last_fault = launch_log.read_text().count('Joystick link fault latched')
    rearm_explicitly()
    released()
    operator_step(f'10: Deadman düğmesine yeniden basıp joysticki {outward} itin. Bırakma işaretini bekleyin.',
                  lambda: press(+1))
    operator_step('11: Deadman düğmesini bırakıp joysticki ortalayın.', released)
    print('PASS physical COM3 acceptance completed', flush=True)
    if window:
        prompt('Fiziksel kabul testi geçti. Simülasyon kapanıyor.')
        settle(2)
except (RuntimeError, AssertionError) as error:
    if window and not window.closed:
        prompt('Ölçüm tamamlanamadı. Joysticki ve deadman düğmesini bırakın.')
        settle(2)
    raise SystemExit(str(error) or 'Acceptance condition failed')
except KeyboardInterrupt:
    raise SystemExit('Acceptance cancelled')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
    os.close(relay_fd)
    if window:
        window.root.destroy()
