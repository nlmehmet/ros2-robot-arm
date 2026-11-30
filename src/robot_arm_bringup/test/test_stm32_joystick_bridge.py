"""Drive the Fortress joystick path through the STM32 wire protocol on a PTY."""

from binascii import crc_hqx
from contextlib import ExitStack, contextmanager
import os
from pathlib import Path
import pty
import secrets
import signal
import struct
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from phase2a_smoke import require, terminate
from phase2b_trajectory import run_simulation, trajectory_session, wait_for_state, wait_future


@contextmanager
def serial_device(path):
    master, slave = pty.openpty()
    try:
        path.symlink_to(os.ttyname(slave))
        try:
            yield master
        finally:
            path.unlink()
    finally:
        os.close(slave)
        os.close(master)


def frame(sequence, buttons=0, corrupt=False):
    # Use an escaped axis byte and an independent CRC implementation.
    payload = struct.pack('<BBIhhH', 1, 1, sequence, 126, -750, buttons)
    crc = crc_hqx(payload, 0xffff) ^ int(corrupt)
    escaped = (payload + struct.pack('<H', crc)).replace(b'\x7d', b'\x7d\x5d')
    return b'\x7e' + escaped.replace(b'\x7e', b'\x7d\x5e') + b'\x7e'


def validate(path, first_master, unplug):
    with trajectory_session() as (node, _, read_state):
        joys = []
        commands = []
        node.create_subscription(Joy, '/stm32_joy', joys.append, qos_profile_sensor_data)
        node.create_subscription(JointTrajectory, '/arm_trajectory_controller/joint_trajectory',
                                 commands.append, 10)
        rearm = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        require(rearm.wait_for_service(timeout_sec=5), 'Rearm service unavailable')

        def request_rearm():
            return wait_future(node, rearm.call_async(Trigger.Request()), 3).success

        def position():
            state = read_state()
            return state.position[state.name.index('joint_6')]

        def observe(seconds, send=None):
            deadline = time.monotonic() + seconds
            next_send = 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if send is not None and now >= next_send:
                    send()
                    next_send = now + 0.025
                rclpy.spin_once(node, timeout_sec=0.005)

        sequence = 0x7e7d

        def send_sample(master, buttons=0):
            nonlocal sequence
            sequence += 1
            os.write(master, frame(sequence, buttons))

        def require_neutral(message):
            require(list(message.axes) == [0.0, 0.0] and list(message.buttons) == [0] * 16,
                    f'Expected neutral Joy, got {message}')

        def quiet_neutral(seconds, send=None):
            count = len(joys)
            observe(seconds, send)
            require(len(joys) > count, 'Neutral Joy was not published')
            for message in joys[count:]:
                require_neutral(message)

        # Startup can time out while Fortress initializes.
        wait_for_state(node, lambda: bool(joys))
        require_neutral(joys[-1])
        require(request_rearm(), 'Initial timeout could not be rearmed')
        quiet_neutral(0.15, lambda: send_sample(first_master, 2))
        require(not commands, 'Held startup deadman commanded motion')

        release = frame(sequence + 1)
        sequence += 1
        split = release.index(b'\x7d') + 1
        os.write(first_master, release[:split])
        observe(0.03)
        require_neutral(joys[-1])
        os.write(first_master, release[split:])
        wait_for_state(node, lambda: abs(joys[-1].axes[0] - 0.75) < 1e-6)
        require(abs(joys[-1].axes[1] - 0.126) < 1e-6, 'Axis swap or inversion failed')
        require(list(joys[-1].buttons) == [0] * 16, 'Release was not published')

        start = position()
        observe(1.05, lambda: send_sample(first_master, 0x8002))
        require(joys[-1].buttons[1] == joys[-1].buttons[15] == 1, 'Button mapping failed')
        require(commands and commands[-1].joint_names == ['joint_6'],
                'Serial joystick did not command the selected simulated joint')
        require(position() > start + 0.025,
                f'Simulated joint did not follow joystick command: {start} -> {position()}')

        duplicate = frame(sequence, 0x8002)
        invalid = frame(sequence + 1, 0x8002, corrupt=True)
        observe(0.28, lambda: os.write(first_master, duplicate + invalid))
        require_neutral(joys[-1])
        count = len(commands)
        quiet_neutral(0.22, lambda: send_sample(first_master, 2))
        require(len(commands) == count, 'Fresh bytes cleared a latched watchdog fault')

        # Keep the opened PTY alive while rearming, then exercise a real hangup.
        require(request_rearm(), 'Watchdog fault could not be rearmed')
        quiet_neutral(0.12, lambda: send_sample(first_master, 2))
        observe(0.08, lambda: send_sample(first_master))
        observe(0.22, lambda: send_sample(first_master, 2))
        require(len(commands) > count, 'Fresh release and press did not resume motion')

        unplug()
        observe(0.10)
        require_neutral(joys[-1])
        require(not request_rearm(), 'Rearm succeeded with the device absent')
        with serial_device(path) as second_master:
            count = len(commands)
            quiet_neutral(0.12)
            require(len(commands) == count, 'Reconnect cleared a latched hangup')
            require(request_rearm(), 'Replacement PTY could not be opened')
            quiet_neutral(0.08, lambda: os.write(second_master, frame(sequence - 1)))
            quiet_neutral(0.10, lambda: send_sample(second_master, 2))
            require(len(commands) == count, 'Stale release or held deadman resumed motion')
            observe(0.10, lambda: send_sample(second_master))
            observe(0.30, lambda: send_sample(second_master, 2))
            require(len(commands) > count, 'Rearmed replacement PTY did not resume motion')
        print('PASS fragmented STM32 frames, Joy mapping, simulation motion, timeout and hangup rearm',
              flush=True)


def test_stm32_joystick_bridge(capsys):
    previous_handler = signal.signal(signal.SIGTERM, terminate)
    try:
        with tempfile.TemporaryDirectory() as directory, capsys.disabled():
            path = Path(directory) / 'joystick'
            # ExitStack allows a mid-test unplug and still cleans up on a failed assertion.
            with ExitStack() as stack:
                master = stack.enter_context(serial_device(path))
                run_simulation(
                    int(os.environ.get('ROBOT_ARM_STM32_JOY_DOMAIN', 20 + secrets.randbelow(70))),
                    lambda: validate(path, master, stack.close),
                    'phase5-stm32-joystick',
                    ('teleop:=true', 'joy_joint:=joint_6', 'joy_deadman_button:=1', 'joy_scale:=0.5',
                     f'stm32_joy_port:={path}', 'stm32_joy_baud:=57600',
                     'stm32_joy_axis_0:=-2', 'stm32_joy_axis_1:=1', 'stm32_joy_timeout_ms:=200'),
                )
    finally:
        signal.signal(signal.SIGTERM, previous_handler)
