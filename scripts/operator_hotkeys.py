"""Receive mode keys from the session-owned Windows hotkey registration."""

import os
import subprocess
from time import monotonic

from wsl_serial_relay import windows_command


class WindowsModeHotkeys:
    def __init__(self, log):
        with log.open('w') as diagnostics:
            self.process = subprocess.Popen(windows_command('windows_mode_hotkeys.ps1', ''),
                                            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=diagnostics)
        os.set_blocking(self.process.stdout.fileno(), False)
        os.set_blocking(self.process.stdin.fileno(), False)
        self.ready = False
        self.pending = b''
        self.next_heartbeat = monotonic()
        self.start_deadline = self.next_heartbeat + 8

    def read_key(self):
        now = monotonic()
        if now >= self.next_heartbeat:
            os.write(self.process.stdin.fileno(), b'\0')
            self.next_heartbeat = now + 0.5
        try:
            data = os.read(self.process.stdout.fileno(), 1024)
        except BlockingIOError:
            data = None
        if data == b'':
            raise RuntimeError('Windows hotkey registration ended')
        key = ''
        if data:
            *lines, self.pending = (self.pending + data).split(b'\n')
            for line in lines:
                event = line.rstrip(b'\r')
                if event == b'ready':
                    self.ready = True
                elif self.ready and event in (b'1', b'2', b'3'):
                    key = event.decode('ascii')
        if not self.ready and now >= self.start_deadline:
            raise RuntimeError('Windows hotkey registration timed out')
        return key

    def close(self):
        # EOF releases Windows registrations, including after supervisor death.
        self.process.stdin.close()
        self.process.stdout.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                # Continue stopping the ROS session. Windows also expires the lease.
                pass
