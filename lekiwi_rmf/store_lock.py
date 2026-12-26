"""Process ownership of robot-local databases, shared with offline maintenance."""

import argparse
import fcntl
import hashlib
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
    try:
        separator = sys.argv.index('--')
    except ValueError:
        raise SystemExit('usage: python -m lekiwi_rmf.store_lock DATABASE [--sha256 DIGEST] -- COMMAND') from None
    parser = argparse.ArgumentParser()
    parser.add_argument('database', type=Path)
    parser.add_argument('--sha256')
    options = parser.parse_args(sys.argv[1:separator])
    command = sys.argv[separator + 1:]
    if not command:
        parser.error('expected a database owner command')
    with lock_store(options.database) as owner:
        if options.sha256:
            if options.database.is_symlink() or Path(f'{options.database}-wal').exists():
                raise SystemExit('surveyed RTAB-Map localization requires a sealed graph')
            with options.database.open('rb') as graph:
                if hashlib.file_digest(graph, 'sha256').hexdigest() != options.sha256:
                    raise SystemExit('RTAB-Map graph differs from the surveyed map bundle')
        os.set_inheritable(owner.fileno(), True)
        os.execvp(command[0], command)


if __name__ == '__main__':
    main()
