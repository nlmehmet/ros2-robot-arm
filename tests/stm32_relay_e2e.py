#!/usr/bin/env python3
"""Exercise a simulated COM port, real loopback SSH, and the built ROS bridge."""

from binascii import crc_hqx
from contextlib import contextmanager, ExitStack
import getpass
import os
from pathlib import Path
import pty
import secrets
import shlex
import signal
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import tty

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger


SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'stm32_relay.py'


@contextmanager
def managed(command, log, env=None):
    with log.open('wb') as output, subprocess.Popen(command, stdout=output, stderr=output, env=env) as process:
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def wait_for(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('Timed out waiting for a test endpoint')


@contextmanager
def ssh_loopback(directory):
    host_key, client_key = directory / 'host', directory / 'client'
    for key in (host_key, client_key):
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', str(key)], check=True)
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    config = directory / 'sshd_config'
    config.write_text(
        f'ListenAddress 127.0.0.1\nPort {port}\nHostKey {host_key}\n'
        f'AuthorizedKeysFile {client_key}.pub\nPidFile {directory / "sshd.pid"}\n'
        'StrictModes no\nUsePAM no\nPasswordAuthentication no\nKbdInteractiveAuthentication no\n'
    )
    known_hosts = directory / 'known_hosts'
    known_hosts.write_text(f'[127.0.0.1]:{port} ' + host_key.with_suffix('.pub').read_text())
    client_config = directory / 'ssh_config'
    client_config.write_text(
        f'Host relay-test\n HostName 127.0.0.1\n Port {port}\n User {getpass.getuser()}\n'
        f' IdentityFile {client_key}\n UserKnownHostsFile {known_hosts}\n'
        ' IdentitiesOnly yes\n GlobalKnownHostsFile /dev/null\n'
    )
    ssh = shutil.which('ssh')
    shim = directory / 'ssh'
    shim.write_text(f'#!/bin/sh\nexec {shlex.quote(ssh)} -F {shlex.quote(str(client_config))} "$@"\n')
    shim.chmod(0o700)
    env = {**os.environ, 'PATH': f'{directory}:{os.environ["PATH"]}'}

    def listening():
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.1):
                return True
        except OSError:
            return False

    sshd = shutil.which('sshd') or '/usr/sbin/sshd'
    with managed([sshd, '-D', '-e', '-f', str(config)], directory / 'sshd.log'):
        wait_for(listening)
        yield env


@contextmanager
def virtual_com(path):
    master, slave = pty.openpty()
    try:
        tty.setraw(slave)
        path.symlink_to(os.ttyname(slave))
        try:
            yield master
        finally:
            path.unlink()
    finally:
        os.close(slave)
        os.close(master)


def frame(sequence, buttons, corrupt=False):
    data = struct.pack('<BBIhhH', 1, 1, sequence, -750, 126, buttons)
    data += struct.pack('<H', crc_hqx(data, 0xffff) ^ int(corrupt))
    return b'\x7e' + data.replace(b'\x7d', b'\x7d\x5d').replace(b'\x7e', b'\x7d\x5e') + b'\x7e'


def verify(node, link, com, master, unplug, sender):
    messages = []
    node.create_subscription(Joy, '/joy', messages.append, qos_profile_sensor_data)
    rearm = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
    assert rearm.wait_for_service(timeout_sec=5), 'Rearm service unavailable'

    def rearm_link():
        future = rearm.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success, 'Rearm service did not succeed'

    initial_sequence = 0x7e7d
    sequence = initial_sequence

    def sample(buttons):
        nonlocal sequence
        sequence += 1
        return frame(sequence, buttons)

    def observe(seconds, master=None, packet=None):
        deadline = time.monotonic() + seconds
        next_send = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if packet is not None and now >= next_send:
                os.write(master, packet())
                next_send = now + 0.025
            rclpy.spin_once(node, timeout_sec=0.005)

    def neutral(message):
        return list(message.axes) == [0.0, 0.0] and list(message.buttons) == [0] * 16

    def only_neutral(seconds, target, packet):
        start = len(messages)
        observe(seconds, target, packet)
        assert messages[start:] and all(map(neutral, messages[start:])), (
            f'Expected only neutral Joy, received {len(messages) - start} messages, latest {messages[-1]}'
        )

    observe(0.35)
    assert messages and neutral(messages[-1]), 'Startup timeout did not publish neutral Joy'
    rearm_link()
    observe(0.65, master, lambda: sample(0))
    assert messages and abs(messages[-1].axes[0] + 0.75) < 1e-6, 'Valid release did not arrive'
    observe(0.25, master, lambda: sample(0x8001))
    joy = messages[-1]
    assert abs(joy.axes[1] - 0.126) < 1e-6 and joy.buttons[0] == joy.buttons[15] == 1, 'Payload changed'
    print('PASS binary STM32 frames reached the ROS bridge through real SSH', flush=True)

    traffic = frame(sequence, 1) + frame(sequence + 1, 1, corrupt=True)
    observe(0.36, master, lambda: traffic)
    assert neutral(messages[-1]), 'Corrupt or duplicate frames refreshed the watchdog'
    only_neutral(0.25, master, lambda: sample(1))
    rearm_link()
    only_neutral(0.20, master, lambda: sample(1))
    observe(0.15, master, lambda: sample(0))
    observe(0.15, master, lambda: sample(1))
    assert messages[-1].buttons[0] == 1, 'Release and press did not recover the link'
    print('PASS CRC and sequence checks, watchdog neutral, and explicit rearm', flush=True)

    unplug()
    wait_for(lambda: not link.is_symlink())
    observe(0.2)
    assert neutral(messages[-1]), 'COM unplug did not neutralize Joy'
    with virtual_com(com) as replacement:
        wait_for(link.is_symlink)
        only_neutral(0.25, replacement, lambda: sample(0))
        rearm_link()
        only_neutral(0.12, replacement, lambda: frame(initial_sequence, 0))
        only_neutral(0.20, replacement, lambda: sample(1))
        observe(0.15, replacement, lambda: sample(0))
        observe(0.15, replacement, lambda: sample(1))
        assert messages[-1].buttons[0] == 1, 'Replacement COM port did not recover'
        print('PASS COM reconnect kept the fault latched and preserved sequence continuity', flush=True)
        sender.send_signal(signal.SIGINT)
        assert sender.wait(timeout=5) == 130, 'Sender did not exit cleanly on Ctrl+C'
        wait_for(lambda: not link.is_symlink())
        print('PASS sender shutdown removed the remote PTY', flush=True)


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', str(20 + secrets.randbelow(65)))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    with tempfile.TemporaryDirectory(prefix='stm32-relay-e2e-') as tmp:
        directory = Path(tmp)
        try:
            link = directory / 'vm' / 'joy'
            com = directory / 'COM-test'
            with ssh_loopback(directory) as env, ExitStack() as serial:
                master = serial.enter_context(virtual_com(com))
                command = [
                    sys.executable, str(SCRIPT), 'send', str(com), 'relay-test',
                    '--remote-script', str(SCRIPT), '--remote-directory', str(link.parent),
                ]
                with managed(command, directory / 'sender.log', env) as sender:
                    wait_for(link.is_symlink)
                    bridge = Path(get_package_prefix('robot_arm_control')) / 'lib/robot_arm_control/stm32_joystick_bridge'
                    command = [str(bridge), '--ros-args', '-p', f'port:={link}', '-p', 'timeout_ms:=200']
                    with managed(command, directory / 'bridge.log'):
                        rclpy.init()
                        node = rclpy.create_node('stm32_relay_test')
                        try:
                            verify(node, link, com, master, serial.close, sender)
                        finally:
                            node.destroy_node()
                            rclpy.try_shutdown()
        except Exception:
            for log in sorted(directory.glob('*.log')):
                print(f'{log.name}\n{log.read_text()}', file=sys.stderr)
            raise


if __name__ == '__main__':
    main()
