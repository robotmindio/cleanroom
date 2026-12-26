"""Process ownership of robot-local databases, shared with offline maintenance."""

import fcntl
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
