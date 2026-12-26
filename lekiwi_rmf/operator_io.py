"""Console input, serial ownership and reply waits used by operator tools."""

import glob
import os
import select
import subprocess
import sys
import time


def read_key(timeout):
    """Read one keypress without letting Python buffer the tail of an escape sequence."""
    if not select.select([sys.stdin], [], [], timeout)[0]:
        return None
    key = os.read(sys.stdin.fileno(), 3).decode(errors='ignore')
    if key.startswith('\x1bO'):
        key = '\x1b[' + key[2:]
    return key


def motor_serial_port():
    ports = sorted(glob.glob('/dev/serial/by-id/*USB_Single_Serial*'))
    if len(ports) != 1:
        raise RuntimeError('expected exactly one motor serial device; pass --port explicitly '
                           f'(found: {", ".join(ports) or "none"})')
    return ports[0]


def require_unowned(port, operation):
    result = subprocess.run(['fuser', '-s', port], check=False)
    if result.returncode == 0:
        raise RuntimeError(f'refusing to {operation} {port}: another process owns the motor bus')
    if result.returncode != 1:
        raise RuntimeError(f'could not determine whether {port} is in use (fuser={result.returncode})')


def wait_for_reply(future, timeout, what):
    """Wait for a reply while the caller's executor handles its callbacks."""
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > deadline:
            raise RuntimeError(f'{what} did not answer within {timeout:.0f} s')
        time.sleep(.02)
    return future.result()
