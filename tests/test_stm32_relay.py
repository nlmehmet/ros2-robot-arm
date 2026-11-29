"""Focused tests for the relay's binary stream and PTY lifecycle."""

from contextlib import contextmanager
import os
from pathlib import Path
import select
import shlex
import subprocess
import sys
import tempfile
import unittest

from tools import stm32_relay as relay


SCRIPT = Path(relay.__file__).resolve()


@contextmanager
def receiver(directory):
    with subprocess.Popen(
        [sys.executable, str(SCRIPT), 'receive', '--directory', str(directory)],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0,
    ) as process:
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=3)


class RelayTests(unittest.TestCase):
    def test_partial_writes_and_no_progress(self):
        received = bytearray()

        def short_write(data):
            received.extend(data[:3])
            return min(len(data), 3)

        data = b'\x00\x0a\x0d\xff\x7d\x7e\x11\x13'
        relay.write_all(short_write, data)
        self.assertEqual(data, received)
        with self.assertRaises(OSError):
            relay.write_all(lambda data: 0, data)

    def test_ssh_runs_a_quoted_remote_command_without_forwarding(self):
        path = "workspace with spaces/joystick's relay.py"
        command = relay.ssh_command('ubuntu@vm', path, relay.DEFAULT_DIRECTORY)
        self.assertIn('-T', command)
        self.assertIn('StrictHostKeyChecking=yes', command)
        self.assertIn('ClearAllForwardings=yes', command)
        self.assertEqual(
            ['python3', '--', path, 'receive', '--directory', '~/.stm32-joystick'],
            shlex.split(command[-1]),
        )

    @unittest.skipUnless(sys.platform == 'linux', 'Linux PTY required')
    def test_pty_preserves_bytes_and_exits_on_idle(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp) / 'relay'
            link = directory / 'joy'
            with receiver(directory) as process:
                self.assertTrue(select.select([process.stdout], [], [], 3)[0])
                self.assertEqual(relay.READY, process.stdout.read(1))
                with receiver(directory) as competing:
                    self.assertEqual(1, competing.wait(timeout=3))
                    self.assertIn(b'Another relay owns', competing.stderr.read())
                fd = os.open(link, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
                try:
                    data = bytes(range(256))
                    relay.write_all(process.stdin.write, data)
                    received = bytearray()
                    while len(received) < len(data):
                        self.assertTrue(select.select([fd], [], [], 2)[0])
                        part = os.read(fd, len(data) - len(received))
                        self.assertTrue(part)
                        received.extend(part)
                    self.assertEqual(data, received)
                    self.assertEqual(1, process.wait(timeout=3))
                    self.assertIn(b'stream timed out', process.stderr.read())
                    self.assertFalse(link.is_symlink())
                    self.assertEqual(b'', os.read(fd, 1))
                finally:
                    os.close(fd)
