"""Forward Windows COM input to a private WSL PTY over the interop pipe."""

import argparse
import base64
import logging
from pathlib import Path
import os
import re
import select
import signal
import subprocess
import time
import tty


START_TIMEOUT_S = 8
STREAM_TIMEOUT_S = 0.25
HEARTBEAT_S = 0.25
RETRY_DELAYS_S = (1, 2)
STABLE_STREAM_S = 30


def windows_command(script_name, arguments):
    # Pass the script through interop, independent of Windows path mappings.
    script = Path(__file__).with_name(script_name).read_text()
    command = f"& {{\n{script}\n}} {arguments}"
    encoded = base64.b64encode(command.encode('utf-16le')).decode('ascii')
    return ['powershell.exe', '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded]


def wait_for_data(fd, deadline):
    remaining = deadline - time.monotonic()
    if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
        raise TimeoutError('Windows serial stream timed out')
    if time.monotonic() >= deadline:
        raise TimeoutError('Windows serial stream exceeded its forwarding deadline')
    data = os.read(fd, 256)
    if not data:
        raise EOFError('Windows serial stream closed')
    return data


def stop_reader(reader):
    # Console stdout can silently drop a broken Windows pipe. Closing stdin
    # lets the native COM reader detect shutdown even without a Unix signal.
    reader.stdin.close()
    reader.stdout.close()
    try:
        reader.wait(timeout=2)
    except subprocess.TimeoutExpired:
        reader.kill()
        reader.wait()


def forward(command, link, mark_data=None):
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as reader:
        try:
            fd = reader.stdout.fileno()
            heartbeat = reader.stdin.fileno()
            os.set_blocking(heartbeat, False)
            os.write(heartbeat, b'\0')
            next_heartbeat = time.monotonic() + HEARTBEAT_S
            data = wait_for_data(fd, time.monotonic() + START_TIMEOUT_S)
            master, slave = os.openpty()
            target = None
            try:
                try:
                    tty.setraw(slave)
                    target = os.ttyname(slave)
                finally:
                    os.close(slave)
                os.set_blocking(master, False)
                link.symlink_to(target)
                logging.info('Serial relay available at %s', link)
                clients = select.poll()
                clients.register(master, 0)
                while True:
                    if mark_data is not None:
                        mark_data()
                    # POLLHUP means no slave descriptor is open. Discard bytes
                    # until the bridge opens the new session and flushes its TTY.
                    if not clients.poll(0) and os.write(master, data) != len(data):
                        raise OSError('PTY forwarding queue overflow')
                    now = time.monotonic()
                    if now >= next_heartbeat:
                        os.write(heartbeat, b'\0')
                        next_heartbeat = now + HEARTBEAT_S
                    data = wait_for_data(fd, time.monotonic() + STREAM_TIMEOUT_S)
            finally:
                os.close(master)
                if link.is_symlink() and os.readlink(link) == target:
                    link.unlink()
        finally:
            stop_reader(reader)


def recover(command, link, diagnose=None):
    retries = iter(RETRY_DELAYS_S)
    first_byte = last_byte = last_wall = None
    snapshot = None

    def mark_data():
        nonlocal first_byte, last_byte, last_wall
        last_byte = time.monotonic()
        last_wall = time.time()
        if first_byte is None:
            first_byte = last_byte

    while True:
        first_byte = None
        try:
            forward(command, link, mark_data)
        except (EOFError, OSError) as error:
            logging.warning('Serial relay interrupted: %s', error)
            if first_byte is not None:
                if last_byte - first_byte >= STABLE_STREAM_S:
                    retries = iter(RETRY_DELAYS_S)
                if diagnose is not None and (snapshot is None or snapshot.poll() is not None):
                    snapshot = diagnose(last_wall, time.time())
            delay = next(retries, None)
            if delay is None:
                logging.error('Serial relay retry budget exhausted')
                return 1
            logging.info('Retrying serial transport in %ss', delay)
            time.sleep(delay)


def log_power_events(last_byte, failure):
    # Do not delay PTY hangup or a serial retry while reading Windows logs.
    # Bound the lookup after clock jumps or long sleeps.
    end = int(failure)
    start = max(end - 3600, min(int(last_byte), end))
    command = windows_command('windows_serial_events.ps1', f'{start} {end}')
    try:
        return subprocess.Popen(['timeout', '--kill-after=1s', '5s', *command],
                                stdin=subprocess.DEVNULL)
    except OSError as error:
        logging.warning('Could not start Windows power correlation: %s', error)
        return None


def stop(_signum, _frame):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('link', type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r'COM[1-9][0-9]{0,2}', args.port):
        parser.error('expected a Windows serial port such as COM3')

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    try:
        reader = windows_command('read_windows_joystick.ps1', f"-Port '{args.port}'")
        return recover(reader, args.link, log_power_events)
    except KeyboardInterrupt:
        return 0


if __name__ == '__main__':
    raise SystemExit(main())
