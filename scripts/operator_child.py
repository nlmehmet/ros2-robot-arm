"""Start an operator child that also stops if its WSL supervisor disappears."""

import os
import signal
import subprocess
import sys


def main():
    parent = int(sys.argv[1])
    stopping = False

    def stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if os.getppid() != parent:
        return 1
    child = subprocess.Popen(sys.argv[2:])
    # WSL can reparent processes to its init rather than sending a reliable
    # parent-death signal through exec. Keep watching the original parent.
    while not stopping and os.getppid() == parent:
        try:
            return child.wait(timeout=0.25)
        except subprocess.TimeoutExpired:
            pass
    for sig, timeout in ((signal.SIGINT, 7), (signal.SIGTERM, 1)):
        child.send_signal(sig)
        try:
            return child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass
    os.killpg(os.getpgrp(), signal.SIGKILL)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
