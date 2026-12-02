"""Verify the paired joystick path end to end through STM32 frames and Fortress."""

from contextlib import ExitStack
from pathlib import Path
import os
import secrets
import signal
import tempfile
from time import monotonic

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from phase2a_smoke import require, terminate
from phase2b_trajectory import run_simulation, trajectory_session, wait_for_state, wait_future
from test_phase3_motion import goal_for
from test_stm32_joystick_bridge import frame, serial_device


def validate(path, initial_master, unplug):
    with trajectory_session() as (node, trajectory, read_state):
        bridge = []
        motion = []
        waypoints = []
        node.create_subscription(DiagnosticArray, '/stm32_joystick_bridge/status',
                                 lambda msg: bridge.append(msg.status[0].message), 1)
        node.create_subscription(DiagnosticArray, '/sim_joystick/status',
                                 lambda msg: motion.extend(v.value for v in msg.status[0].values
                                                           if v.key == 'motion'), 1)
        node.create_subscription(JointTrajectory, '/arm_trajectory_controller/joint_trajectory',
                                 waypoints.append, 10)
        rearm = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        mode = node.create_client(SetParametersAtomically, '/sim_joystick/set_parameters_atomically')
        require(rearm.wait_for_service(timeout_sec=4) and mode.wait_for_service(timeout_sec=4),
                'Paired joystick services unavailable')
        wait_for_state(node, lambda: bridge and bridge[-1] == 'fault_latched')

        def rearm_link():
            return wait_future(node, rearm.call_async(Trigger.Request()), 3).success

        def select_mode(number, individual=0):
            request = SetParametersAtomically.Request(parameters=[
                Parameter('mode', value=number).to_parameter_msg(),
                Parameter('individual_joint', value=individual).to_parameter_msg(),
            ])
            return wait_future(node, mode.call_async(request), 3).result.successful

        require(not select_mode(4), 'Invalid mode was accepted')
        require(rearm_link(), 'Initial serial fault could not be rearmed')
        sequence = 0
        master = initial_master
        neutral = (0, 0, 0)
        press = (0, 0, 1)
        forward = (1000, -1000, 1)
        reverse = (-1000, 1000, 1)

        def observe(seconds, sample=None, until=None):
            nonlocal sequence
            deadline = monotonic() + seconds
            next_send = 0.0
            while monotonic() < deadline:
                now = monotonic()
                if sample is not None and now >= next_send:
                    x, y, buttons = sample
                    sequence += 1
                    os.write(master, frame(sequence, buttons, x=x, y=y))
                    next_send = now + 0.025
                rclpy.spin_once(node, timeout_sec=0.005)
                if until is not None and until():
                    return True
            return False

        def position():
            state = read_state()
            return dict(zip(state.name, state.position))

        def quiet(label, sample):
            count = len(waypoints)
            observe(0.38, sample)
            require(len(waypoints) == count, label)

        def drive(pair, sample):
            before = position()
            count = len(waypoints)
            signs = [1 if axis > 0 else -1 for axis in sample[:2]]

            def moved():
                current = position()
                return all((current[joint] - before[joint]) * sign > 0.045
                           for joint, sign in zip(pair, signs))

            require(observe(3, sample, moved), f'Both joints must move together: {pair}, {before} -> {position()}')
            require(any(msg.joint_names == pair for msg in waypoints[count:]),
                    'Both axes must share one trajectory')
            require(all(set(msg.joint_names) <= set(pair) for msg in waypoints[count:]), 'Wrong pair commanded')
            require(all(abs(value - before[name]) < 0.025
                        for name, value in position().items() if name not in pair),
                    'Unselected joint moved')
            print(f'PASS measured {pair} with signs {signs}: {position()}', flush=True)

        quiet('Generated or held input armed on startup', forward)
        for number in range(1, 4):
            pair = [f'joint_{2 * number - 1}', f'joint_{2 * number}']
            require(select_mode(number), f'Could not select mode {number}')
            quiet('Holding deadman through mode selection resumed motion', forward)
            quiet('Deflected release qualified as centered', (1000, 0, 0))
            quiet('Press after deflected release resumed motion', press)
            observe(0.30, neutral)
            quiet('Off-center first press resumed motion', forward)
            quiet('Centering while held armed without a fresh release', press)
            observe(0.15, neutral)
            observe(0.13, press)
            drive(pair, forward)
            drive(pair, reverse)
        observe(0.4, neutral)

        handle = wait_future(node, trajectory.send_goal_async(goal_for({'joint_6': 3.06}, 5)), 5)
        require(handle.accepted, 'Near-limit setup rejected')
        result_future = handle.get_result_async()
        require(observe(12, neutral, result_future.done), 'Near-limit setup timed out')
        require(result_future.result().status == GoalStatus.STATUS_SUCCEEDED, 'Near-limit setup failed')
        observe(0.15, press)
        count = len(waypoints)
        require(observe(3, (0, 1000, 1), lambda: position()['joint_6'] > 3.10),
                'Joint 6 failed to approach its software limit')
        require(any(msg.joint_names == ['joint_6'] and abs(msg.points[0].positions[0] - 3.12) < 1e-6
                    for msg in waypoints[count:]), 'Outward command failed to clamp at the software stop')
        require(observe(3, (0, -1000, 1), lambda: position()['joint_6'] < 3.04),
                'Joystick did not recover inward from the software limit')
        print('PASS positive software stop and inward recovery', flush=True)

        unplug()
        wait_for_state(node, lambda: bridge[-1] == 'fault_latched')
        observe(0.35)
        count = len(waypoints)
        with serial_device(path) as master:
            quiet('Replacement transport automatically resumed movement', reverse)
            require(bridge[-1] == 'fault_latched', 'Reconnect automatically cleared the serial latch')
            require(rearm_link(), 'Explicit rearm did not open the replacement TTY')
            quiet('Generated neutral or held input resumed after rearm', reverse)
            quiet('Centered but still-held deadman resumed after rearm', press)
            require(len(waypoints) == count, 'Commands appeared before real rearm sequence')
            observe(0.15, neutral)
            observe(0.13, press)
            drive(['joint_5', 'joint_6'], forward)
            observe(0.4, neutral)
            require(select_mode(3, individual=4), 'Could not select individual joint 4')
            observe(0.4, neutral)
            step = node.create_client(Trigger, '/sim_joystick/step_positive')
            home = node.create_client(Trigger, '/sim_joystick/home')
            require(step.wait_for_service(timeout_sec=3) and home.wait_for_service(timeout_sec=3),
                    'Manual operator services unavailable')

            def request(client):
                return wait_future(node, client.call_async(Trigger.Request()), 3).success

            require(not request(step) and not request(home), 'Manual motion started without deadman')
            observe(0.20, press)
            quiet('Y input should not move an individual selection', (0, 1000, 1))
            drive(['joint_4'], (1000, 1000, 1))
            observe(0.40, neutral)
            observe(0.20, press)
            before = position()
            count = len(waypoints)
            require(request(step), 'Centered and armed step rejected')
            require(observe(4, press, lambda: motion and motion[-1] == 'succeeded'),
                    'Manual step failed')
            after = position()
            require(abs(after['joint_4'] - before['joint_4'] - 0.08727) <= 0.02, 'Wrong manual step')
            require(all(abs(after[name] - value) < 0.02 for name, value in before.items()
                        if name != 'joint_4'), 'Manual step moved another joint')
            require(len(waypoints) == count, 'Manual action overlapped teleop waypoints')

            observe(0.25, neutral)
            observe(0.18, press)
            require(request(home), 'Centered and armed home rejected')
            require(observe(3, press, lambda: motion[-1] == 'home'
                            and position()['joint_6'] < after['joint_6'] - 0.07),
                    'Home never started moving')
            require(observe(4, neutral, lambda: motion[-1] == 'canceled'),
                    'Deadman release did not cancel home')
            quiet('Holding or deflecting the joystick bypassed home cancellation', forward)
            observe(0.25, neutral)
            observe(0.20, press)
            require(request(home), 'Second explicit home rejected')
            require(observe(20, press, lambda: motion[-1] == 'succeeded'), 'Home did not complete')
            require(all(abs(value) < 0.02 for value in position().values()),
                    'Measured home differs from commanded zero')
            print('PASS single-joint selection, centered nudge, deadman-canceled home and measured zero', flush=True)
        print('PASS COM replacement requires explicit rearm, centered release and new press', flush=True)


def test_joystick_pairs(capsys):
    previous = signal.signal(signal.SIGTERM, terminate)
    try:
        with tempfile.TemporaryDirectory() as directory, ExitStack() as devices, capsys.disabled():
            path = Path(directory) / 'joystick'
            master = devices.enter_context(serial_device(path))
            domain = int(os.environ.get('ROBOT_ARM_PAIRS_DOMAIN', 20 + secrets.randbelow(70)))
            run_simulation(domain, lambda: validate(path, master, devices.close), 'joystick-pairs',
                           ('teleop:=true', 'joy_pairs:=true', f'stm32_joy_port:={path}'))
    finally:
        signal.signal(signal.SIGTERM, previous)
