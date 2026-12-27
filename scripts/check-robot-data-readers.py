#!/usr/bin/env python3
"""Qualify disposable robot-data copies using the selected release's owning readers."""

import argparse
from contextlib import ExitStack, closing
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
import sys
from tempfile import TemporaryDirectory


def check(source, stores):
    sys.path.insert(0, str(source))
    import yaml
    from lekiwi_rmf.arm_trajectory import load_calibration
    from lekiwi_rmf.object_observations import ObservationStore
    from lekiwi_rmf.spatial_anchors import SpatialStore
    from lekiwi_rmf.task_journal import TaskJournal

    with TemporaryDirectory(prefix='lekiwi-rollback-readers-') as directory, ExitStack() as owners:
        paths = {}
        for name, candidate in stores.items():
            paths[name] = Path(directory) / name
            shutil.copyfile(candidate, paths[name])
        if path := paths.get('task_journal'):
            journal = owners.enter_context(closing(TaskJournal(path)))
            if journal.active():
                raise ValueError('the opening task journal is not settled')
            journal.events_since(0, limit=1)
        if path := paths.get('spatial_memory'):
            config = yaml.safe_load((source / 'config/spatial_memory.yaml').read_text())
            parameters = config['spatial_memory']['ros__parameters']
            memory = owners.enter_context(closing(SpatialStore(
                path, site_ref=parameters['site_ref'], observer_ref=parameters['observer_ref'],
            )))
            memory.maps()
            latest = memory.latest()
            if latest is not None:
                memory.anchors(latest, limit=1)
        if path := paths.get('observations'):
            observations = owners.enter_context(closing(ObservationStore(path)))
            with closing(sqlite3.connect(f'{path.as_uri()}?mode=ro', uri=True)) as database:
                for sequence, raw, image in database.execute(
                    'SELECT sequence, document, evidence FROM observations ORDER BY sequence'
                ):
                    metadata = json.loads(raw)['evidence']
                    if (not isinstance(image, bytes) or len(image) != metadata['size']
                            or hashlib.sha256(image).hexdigest() != metadata['sha256']):
                        raise ValueError(f'archived observation {sequence} has invalid evidence')
            observations.query('{"limit": 1}')
        if path := paths.get('arm_calibration'):
            load_calibration(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('store', nargs='+', help='Store name and disposable input path separated by =')
    options = parser.parse_args()
    try:
        stores = dict(argument.split('=', 1) for argument in options.store)
        check(options.source.resolve(strict=True), stores)
    except Exception as error:
        parser.exit(1, f'Selected release rejected staged robot data: {error}\n')


if __name__ == '__main__':
    main()
