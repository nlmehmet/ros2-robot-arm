import os
from pathlib import Path
import select
import subprocess
import sys
import unittest


class OperatorChildTests(unittest.TestCase):
    def test_child_stops_when_supervisor_dies(self):
        launcher = Path(__file__).resolve().parents[1] / 'scripts/operator_child.py'
        worker = """import signal
signal.signal(signal.SIGINT, lambda *_: exit(0))
print('ready', flush=True)
signal.pause()
"""
        supervisor = """import os, subprocess, sys
subprocess.Popen([sys.executable, sys.argv[1], str(os.getpid()),
                  sys.executable, '-c', sys.argv[2]], start_new_session=True)
os.read(0, 1)
"""
        with subprocess.Popen(
            [sys.executable, '-c', supervisor, str(launcher), worker],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        ) as process:
            try:
                self.assertTrue(select.select([process.stdout], [], [], 3)[0])
                self.assertEqual(process.stdout.readline(), b'ready\n')
            finally:
                process.kill()
                process.wait(timeout=3)
            self.assertTrue(select.select([process.stdout], [], [], 3)[0])
            self.assertEqual(os.read(process.stdout.fileno(), 1), b'')
