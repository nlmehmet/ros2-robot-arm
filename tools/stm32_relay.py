#!/usr/bin/env python3
"""Relay STM32 joystick bytes over an SSH session to a Linux PTY."""

import argparse
import contextlib
import os
from pathlib import Path
import queue
import shlex
import signal
import stat
import subprocess
import sys
import threading
import time


CHUNK_SIZE = 512
READY = b'R'
RETRY_SECONDS = 1
DEFAULT_DIRECTORY = '~/.stm32-joystick'


def log(message):
    print(message, file=sys.stderr, flush=True)


def ssh_command(destination, script, directory):
    command = shlex.join(['python3', '--', script, 'receive', '--directory', directory])
    return [
        'ssh', '-T', '-S', 'none', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
        '-o', 'ClearAllForwardings=yes', '-o', 'ConnectTimeout=8',
        '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2',
        '--', destination, command,
    ]


def write_all(write, data):
    pending = memoryview(data)
    while pending:
        count = write(pending)
        if not count:
            raise OSError('stream write made no progress')
        pending = pending[count:]


def upload(process, ready, stopping, outgoing):
    try:
        if process.stdout.read(1) != READY:
            log('VM did not announce a ready PTY')
            return
        ready.set()
        while not stopping.is_set():
            try:
                data = outgoing.get(timeout=0.1)
            except queue.Empty:
                continue
            write_all(process.stdin.write, data)
    except OSError as error:
        if not stopping.is_set():
            log(f'SSH stream closed: {error}')


def close_ssh(process, stopping, worker):
    stopping.set()
    # Close the child's end first to release a worker blocked in a pipe read or write.
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    worker.join()
    process.stdin.close()
    process.stdout.close()


def sender_session(command, port_name, baud, serial):
    process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    ready = threading.Event()
    stopping = threading.Event()
    outgoing = queue.Queue(maxsize=1)
    worker = threading.Thread(target=upload, args=(process, ready, stopping, outgoing))
    worker.start()
    try:
        deadline = time.monotonic() + 12
        while not ready.wait(0.1):
            if not worker.is_alive() or process.poll() is not None or time.monotonic() >= deadline:
                raise OSError('SSH receiver did not start')
        # pySerial asserts DTR on open with its default modem-control settings.
        with serial.Serial(port_name, baud, timeout=0.1) as port:
            port.reset_input_buffer()
            log(f'Relaying {port_name} over SSH')
            while worker.is_alive() and process.poll() is None:
                first = port.read(1)
                if first:
                    data = first + port.read(min(port.in_waiting, CHUNK_SIZE - 1))
                    try:
                        outgoing.put(data, timeout=0.2)
                    except queue.Full as error:
                        raise OSError('SSH stream stalled') from error
        raise OSError('SSH session ended')
    finally:
        close_ssh(process, stopping, worker)


def send(args):
    try:
        import serial
    except ImportError:
        log('Install pyserial with python -m pip install pyserial')
        return 1
    command = ssh_command(args.destination, args.remote_script, args.remote_directory)
    while True:
        try:
            sender_session(command, args.port, args.baud, serial)
        except OSError as error:
            log(f'{error}. Reconnecting in {RETRY_SECONDS} s.')
            time.sleep(RETRY_SECONDS)


@contextlib.contextmanager
def receiver_pty(directory):
    import fcntl
    import pty
    import tty

    directory.mkdir(mode=0o700, exist_ok=True)
    info = directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise OSError(f'PTY directory must be owned by this user with mode 0700: {directory}')
    lock = os.open(directory / 'lock', os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise OSError(f'Another relay owns {directory}') from error
        link = directory / 'joy'
        if link.is_symlink():
            target = os.readlink(link)
            if Path(target).parent != Path('/dev/pts') or not Path(target).name.isdecimal():
                raise OSError(f'Refusing to replace unmanaged PTY link: {link}')
            link.unlink()
        master, slave = pty.openpty()
        try:
            try:
                tty.setraw(slave)
                target = os.ttyname(slave)
            finally:
                os.close(slave)
            os.set_blocking(master, False)
            link.symlink_to(target)
            try:
                yield master, link
            finally:
                link.unlink(missing_ok=True)
        finally:
            os.close(master)
    finally:
        os.close(lock)


def receive(args):
    import select

    try:
        with receiver_pty(Path(args.directory).expanduser()) as (master, link):
            reader = select.poll()
            reader.register(master, 0)  # Only check for a closed slave (POLLHUP) or I/O error.
            log(f'Joystick PTY ready at {link}')
            os.write(sys.stdout.fileno(), READY)
            stream = sys.stdin.fileno()
            timeout = 5  # Allow time to open the COM port after the readiness byte.
            while select.select([stream], [], [], timeout)[0]:
                data = os.read(stream, CHUNK_SIZE)
                if not data:
                    return 0
                timeout = 1
                if not reader.poll(0):
                    # Abandon this session on backpressure instead of buffering old input.
                    write_all(lambda chunk: os.write(master, chunk), data)
            log('SSH joystick stream timed out')
            return 1
    except OSError as error:
        log(f'PTY receiver stopped: {error}')
        return 1


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    sender = commands.add_parser('send', help='Read a serial port and run the remote PTY receiver')
    sender.add_argument('port', help='Serial port name, for example COM5')
    sender.add_argument('destination', help='OpenSSH destination, for example ubuntu@vm')
    sender.add_argument('--baud', type=int, default=115200)
    sender.add_argument('--remote-script', default='ros2-robot-arm/tools/stm32_relay.py',
                        help='Path on the VM, relative to the SSH login directory or absolute')
    sender.add_argument('--remote-directory', default=DEFAULT_DIRECTORY,
                        help='Private directory on the VM for the joy PTY link')
    receiver = commands.add_parser('receive', help='Serve one SSH byte stream on a Linux PTY')
    receiver.add_argument('--directory', default=DEFAULT_DIRECTORY)
    args = parser.parse_args()
    if args.command == 'send' and args.baud <= 0:
        parser.error('--baud must be positive')
    if args.command == 'receive' and sys.platform != 'linux':
        parser.error('receive requires Linux')
    signal.signal(signal.SIGTERM, interrupt)
    if sys.platform == 'linux':
        signal.signal(signal.SIGHUP, interrupt)
    try:
        return send(args) if args.command == 'send' else receive(args)
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    sys.exit(main())
