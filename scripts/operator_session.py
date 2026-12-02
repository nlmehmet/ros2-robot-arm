"""Run and diagnose one foreground Fortress operator session."""

import argparse
from contextlib import nullcontext
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from create_windows_launcher import open_monitor_windows
from operator_display import Screen, keyboard, screen_lines
from operator_hotkeys import WindowsModeHotkeys
from operator_monitor import OperatorMonitor, write_snapshot
from operator_panel import OperatorPanel


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        try:
            if sig == signal.SIGINT:
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def kernel_snapshot(path):
    if not shutil.which('journalctl'):
        return
    with path.open('w') as output:
        try:
            subprocess.run(
                ['journalctl', '-k', '-b', '--no-pager', '-n', '60', '-g',
                 'usbip|vhci_hcd.*(connection|socket|device)|cdc_acm|usb .*disconnect'],
                stdout=output, stderr=subprocess.STDOUT, timeout=3, check=False,
            )
        except subprocess.TimeoutExpired:
            output.write('Kernel journal query timed out\n')


def wait_for_graph(node, launch, stopping, serial_input):
    stamps = {}
    positions = {}
    advanced = set()

    def note(stream, stamp):
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns > stamps.get(stream, stamp_ns):
            advanced.add(stream)
        stamps[stream] = stamp_ns

    def joint_state(message):
        if (len(message.name) == len(message.position) == 6
                and set(message.name) == {f'joint_{n}' for n in range(1, 7)}
                and all(map(math.isfinite, message.position))):
            positions.update(zip(message.name, message.position))
            note('joint_states', message.header.stamp)

    node.create_subscription(Clock, '/clock', lambda msg: note('clock', msg.clock), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', joint_state, qos_profile_sensor_data)
    manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
    expected = {'joint_state_broadcaster': 'active', 'arm_trajectory_controller': 'active'}
    future = None
    controllers = {}
    endpoints = {}
    deadline = time.monotonic() + 25
    while not stopping() and launch.poll() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.10)
        if future is not None and future.done():
            controllers = {c.name: c.state for c in future.result().controller}
            future = None
        if controllers != expected and future is None and manager.service_is_ready():
            future = manager.call_async(ListControllers.Request())
        names = node.get_node_names_and_namespaces()
        endpoints = {
            'manager': names.count(('controller_manager', '/')),
            'joint_states': node.count_publishers('/joint_states'),
            'clock': node.count_publishers('/clock'),
        }
        if serial_input:
            endpoints['stm32_bridge'] = names.count(('stm32_joystick_bridge', '/'))
            endpoints['sim_joystick'] = names.count(('sim_joystick', '/'))
            endpoints['stm32_joy'] = node.count_publishers('/stm32_joy')
        if (controllers == expected and all(count == 1 for count in endpoints.values())
                and advanced == {'clock', 'joint_states'}):
            return f'Ready. Controllers={controllers}, sources={endpoints}, positions={positions}'
    if not stopping():
        raise RuntimeError(f'Simulation readiness failed. Controllers={controllers}, '
                           f'sources={endpoints}, advancing={sorted(advanced)}')
    return ''


def run_session(args):
    stopping = False

    def request_stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    relay = launch = rviz = acceptance = monitor_node = panel = hotkeys = None
    hotkey_status = None
    directory = args.directory.resolve()
    print(f'Session logs: {directory}', flush=True)
    kernel_snapshot(directory / 'kernel-start.log')
    with (directory / 'session.log').open('w') as events:
        def report(message):
            print(message, flush=True)
            print(f'{time.strftime("%Y-%m-%d %H:%M:%S")} {message}', file=events, flush=True)

        def spawn(command, log):
            launcher = Path(__file__).with_name('operator_child.py')
            guarded = [sys.executable, str(launcher), str(os.getpid()), *command]
            with (directory / log).open('w') as output:
                return subprocess.Popen(guarded, stdin=subprocess.DEVNULL, stdout=output,
                                        stderr=subprocess.STDOUT, start_new_session=True)

        try:
            if args.console:
                write_snapshot(directory, {'phase': 'starting'})
                open_monitor_windows(directory, os.getpid())
            port = args.port
            if args.windows_port:
                link = directory / 'joystick.tty'
                relay = spawn([sys.executable, str(Path(__file__).with_name('wsl_serial_relay.py')),
                               args.windows_port, str(link)], 'relay.log')
                deadline = time.monotonic() + 35
                while not link.exists() and not stopping and relay.poll() is None:
                    if time.monotonic() >= deadline:
                        break
                    time.sleep(0.1)
                if stopping:
                    return 0
                if not link.exists():
                    raise RuntimeError('Windows COM relay failed to start. See relay.log.')
                port = str(link)

            command = ['ros2', 'launch', 'robot_arm_bringup', 'reference_arm_sim.launch.py', 'teleop:=true']
            if args.paired:
                command.append('joy_pairs:=true')
            elif not args.acceptance:
                command.append('joy_base_pair:=true')
            if port:
                command.append(f'stm32_joy_port:={port}')
            launch = spawn(command, 'launch.log')
            node = rclpy.create_node('armctl_readiness')
            try:
                ready = wait_for_graph(node, launch, lambda: stopping, bool(port))
            finally:
                node.destroy_node()
            if stopping:
                return 0
            report(ready)
            if not args.headless and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
                if shutil.which('rviz2'):
                    config = Path(get_package_share_directory('robot_arm_description')) / 'rviz/reference_arm.rviz'
                    rviz = spawn(['rviz2', '-d', str(config), '--ros-args', '-p', 'use_sim_time:=true'], 'rviz.log')
                else:
                    report('RViz is unavailable. Fortress is running headless.')
            report('Simulation running. Press Ctrl+C to shut it down.')

            if args.acceptance:
                children = Path(f'/proc/{relay.pid}/task/{relay.pid}/children').read_text().split()
                if len(children) != 1:
                    raise RuntimeError('Cannot identify the owned serial relay for acceptance.')
                checker = Path(__file__).with_name('check_physical_joystick.py')
                acceptance = spawn([sys.executable, str(checker), str(directory),
                                    children[0], '--gui'], 'acceptance.log')

            monitor = None
            if args.console:
                monitor_node = rclpy.create_node('armctl_operator')
                monitor = OperatorMonitor(monitor_node, directory, bool(port), selectable_modes=args.paired)
                screen = Screen()
                if args.panel:
                    try:
                        panel = OperatorPanel(monitor)
                    except (ImportError, RuntimeError, OSError) as error:
                        monitor.response = f'Operatör paneli açılamadı · {error}'
                monitor.panel = panel is not None
                if args.paired and shutil.which('powershell.exe'):
                    try:
                        hotkeys = WindowsModeHotkeys(directory / 'hotkeys.log')
                        hotkey_status = 'starting'
                    except OSError as error:
                        hotkey_status = 'unavailable'
                        report(f'Windows mode hotkeys unavailable: {error}')
            next_display = 0
            with keyboard() if monitor else nullcontext() as read_key:
                while not stopping and launch.poll() is None:
                    if acceptance is not None and acceptance.poll() is not None:
                        report(f'Joystick acceptance finished with status {acceptance.returncode}. See acceptance.log.')
                        return acceptance.returncode
                    if rviz is not None and rviz.poll() is not None:
                        report(f'RViz exited with status {rviz.returncode}. See rviz.log.')
                        rviz = None
                    if relay is not None and relay.poll() is not None:
                        report(f'COM relay exited with status {relay.returncode}. Joystick fault remains latched.')
                        relay = None
                    if monitor:
                        monitor.tick()
                        key = read_key().lower()
                        if hotkeys is not None:
                            try:
                                windows_key = hotkeys.read_key()
                                if hotkeys.ready and hotkey_status != 'ready':
                                    hotkey_status = 'ready'
                                    report('Windows F6–F8 registered.')
                                key = key or windows_key
                            except (OSError, RuntimeError) as error:
                                hotkeys.close()
                                hotkeys = None
                                hotkey_status = 'unavailable'
                                report(f'Windows mode hotkeys unavailable: {error}. See hotkeys.log.')
                        if key == 'q':
                            stopping = True
                            continue
                        if key == 'g' and panel is not None:
                            panel.reveal()
                        elif not (key in ('1', '2', '3') and panel is not None and panel.guide is not None):
                            monitor.key(key)
                        if time.monotonic() >= next_display:
                            data = monitor.snapshot(bool(rviz))
                            data['hotkeys'] = hotkey_status
                            write_snapshot(directory, data)
                            screen.show(screen_lines(directory, 'operator', data, monitor.details))
                            if panel is not None:
                                panel.show(data)
                            next_display = time.monotonic() + 0.25
                    time.sleep(0.05 if monitor else 0.25)
            if not stopping:
                raise RuntimeError(f'Fortress launch exited unexpectedly (status {launch.returncode}). See launch.log.')
            return 0
        except (OSError, RuntimeError, subprocess.SubprocessError) as error:
            report(str(error))
            return 1
        finally:
            if hotkeys is not None:
                hotkeys.close()
            if panel is not None:
                panel.close()
            if monitor_node is not None:
                monitor_node.destroy_node()
            stop_process(acceptance)
            stop_process(rviz)
            stop_process(launch)
            stop_process(relay)
            kernel_snapshot(directory / 'kernel-stop.log')
            if args.console:
                write_snapshot(directory, {'phase': 'ended'})
            report('Session ended.')


def rearm():
    node = rclpy.create_node('armctl_rearm')
    try:
        client = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        if client.wait_for_service(timeout_sec=3):
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            if future.done():
                response = future.result()
                print(response.message)
                return 0 if response.success else 1
        print('Joystick rearm service unavailable or timed out.', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='command', required=True)
    start = subcommands.add_parser('start')
    start.add_argument('directory', type=Path)
    start.add_argument('--port')
    start.add_argument('--windows-port')
    start.add_argument('--headless', action='store_true')
    start.add_argument('--acceptance', action='store_true')
    start.add_argument('--paired', action='store_true')
    start.add_argument('--panel', action='store_true')
    start.add_argument('--console', action='store_true')
    subcommands.add_parser('rearm')
    args = parser.parse_args()
    if args.command == 'start':
        if args.acceptance and not args.windows_port:
            parser.error('acceptance requires a Windows COM relay')
        os.environ['ROS_LOG_DIR'] = str(args.directory.resolve() / 'ros')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        return run_session(args) if args.command == 'start' else rearm()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
