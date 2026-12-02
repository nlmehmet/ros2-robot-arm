import errno
from pathlib import Path
import os
import select
import sys
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock, patch

from scripts.wsl_serial_relay import forward, recover


class SerialRelayTests(unittest.TestCase):
    def test_collects_one_snapshot_for_stream_loss_not_failed_reopens(self):
        snapshot = Mock()
        diagnose = Mock(return_value=snapshot)
        attempts = iter([True, False, False])

        def fail(_command, _link, mark_data):
            if next(attempts):
                mark_data()
            raise EOFError('test interruption')

        with (patch('scripts.wsl_serial_relay.forward', side_effect=fail),
              patch('scripts.wsl_serial_relay.time.sleep'), self.assertLogs()):
            self.assertEqual(recover([], Path('unused'), diagnose), 1)
        diagnose.assert_called_once()
        last_byte, failure = diagnose.call_args.args
        self.assertLessEqual(last_byte, failure)

    def test_stable_stream_restores_retry_budget_but_flapping_does_not(self):
        now = 0
        attempts = iter([None, 0.1, 30.5, 0.1, None])

        def fail(_command, _link, mark_data):
            nonlocal now
            duration = next(attempts)
            if duration is not None:
                mark_data()
                now += duration
                mark_data()
            raise EOFError('test interruption')

        with (patch('scripts.wsl_serial_relay.forward', side_effect=fail),
              patch('scripts.wsl_serial_relay.time.monotonic', side_effect=lambda: now),
              patch('scripts.wsl_serial_relay.time.sleep') as sleep, self.assertLogs()):
            self.assertEqual(recover([], Path('unused')), 1)
        self.assertEqual([call.args[0] for call in sleep.call_args_list], [1, 2, 1, 2])

    def test_reader_exit_hangs_up_existing_pty_and_removes_link(self):
        with (tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor(1) as pool,
              patch('scripts.wsl_serial_relay.STREAM_TIMEOUT_S', 3)):
            link = Path(directory) / 'serial'
            ready = Path(directory) / 'write'
            command = [sys.executable, '-u', '-c', r"""import os, sys, time
os.write(1, b'initial')
deadline = time.monotonic() + 2
while time.monotonic() < deadline:
    if os.path.exists(sys.argv[1]):
        os.write(1, b'\x00\x7e\xff')
        break
    time.sleep(0.01)
while os.path.exists(sys.argv[1]) and time.monotonic() < deadline:
    time.sleep(0.01)
""", str(ready)]
            result = pool.submit(forward, command, link)
            deadline = time.monotonic() + 2
            while not link.exists() and not result.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(link.is_symlink())
            fd = os.open(link, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                # Keep the producer alive until the PTY has consumed the bytes.
                ready.touch()
                self.assertTrue(select.select([fd], [], [], 1)[0])
                self.assertEqual(os.read(fd, 256), b'\x00\x7e\xff')
                ready.unlink()
                with self.assertRaises(EOFError):
                    result.result(timeout=2)
                self.assertFalse(link.is_symlink())
                try:
                    self.assertEqual(os.read(fd, 256), b'')
                except OSError as error:
                    self.assertEqual(error.errno, errno.EIO)
            finally:
                os.close(fd)
