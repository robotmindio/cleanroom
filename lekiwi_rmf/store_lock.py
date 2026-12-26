"""Process ownership of robot-local databases, shared with offline maintenance."""

import fcntl
import os
import sys
from pathlib import Path


def restore_fence(path):
    return Path(f'{path}.restore-pending')


def lock_store(path, *, recovering=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = Path(f'{path}.lock').open('a')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not recovering and restore_fence(path).exists():
            raise RuntimeError(f'{path.name} has an interrupted restore; run robot-data.py recover')
        return stream
    except BaseException:
        stream.close()
        raise


def main():
    database, separator, *command = sys.argv[1:]
    if separator != '--' or not command:
        raise SystemExit('usage: python -m lekiwi_rmf.store_lock DATABASE -- COMMAND [ARG ...]')
    with lock_store(database) as owner:
        os.set_inheritable(owner.fileno(), True)
        os.execvp(command[0], command)


if __name__ == '__main__':
    main()
