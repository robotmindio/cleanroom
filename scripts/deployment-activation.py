#!/usr/bin/env python3
"""Record a split deployment's opening generation and durable cutover checkpoints."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lekiwi_rmf.robot_data import _sync, _write_record, digest  # noqa: E402

SCHEMA = 'lekiwi.deployment_activation/1'
PHASES = ('opening', 'backed_up', 'data_ready', 'compute_selected', 'device_selected', 'verified')


def read(path):
    value = json.loads(path.read_text())
    if (not isinstance(value, dict) or value.get('schema') != SCHEMA or value.get('phase') not in PHASES
            or not re.fullmatch(r'[0-9]{8}T[0-9]{12}Z', value.get('started_at', ''))):
        raise ValueError('unrecognized split activation record')
    return value


def begin(path, args):
    if path.exists():
        previous = read(path)
        history = path.parent / 'deployment-history'
        history.mkdir(mode=0o700, exist_ok=True)
        archived = history / f'{previous["started_at"]}.json'
        if not archived.exists():
            os.link(path, archived)
            _sync(history)
    launch = {}
    if args.contract:
        candidate = json.loads(args.contract.read_text())
        if candidate.get('pid') == args.launcher_pid and candidate.get('domain') == args.domain:
            launch = {key: candidate[key] for key in ('rtabmap_database', 'map_bundle') if candidate.get(key)}
    if launch.get('map_bundle'):
        launch['map_bundle_sha256'] = digest(Path(launch['map_bundle']))
    _write_record(path, {
        'schema': SCHEMA, 'phase': 'opening', 'target': args.target, 'domain': args.domain,
        'started_at': datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'),
        'compute': {'workspace': args.compute, 'opening': args.opening_compute},
        'device': {'host': args.host, 'workspace': args.device, 'opening': args.opening_device},
        'mapping': launch,
    })


def checkpoint(path, args):
    value = read(path)
    if value['target'] != args.target or PHASES.index(args.phase) < PHASES.index(value['phase']):
        raise ValueError('activation checkpoint disagrees with the existing attempt')
    if args.phase == 'backed_up':
        backup = args.backup.resolve(strict=True)
        value['backup'] = {'path': str(backup), 'manifest_sha256': digest(backup / 'manifest.json')}
        graph = backup / 'rtabmap/manifest.json'
        if graph.is_file():
            value['backup']['rtabmap_manifest_sha256'] = digest(graph)
    value['phase'] = args.phase
    _write_record(path, value)


def target_pair(value):
    return tuple(str(Path(value[role]['workspace']) / 'releases' / value['target'])
                 for role in ('compute', 'device'))


def guard(path, args):
    if not path.exists():
        return
    value = read(path)
    if value['phase'] == 'verified':
        return
    selected = args.active_compute, args.active_device
    if args.target == value['target'] and selected == target_pair(value):
        return
    opening = value['compute']['opening'], value['device']['opening']
    if selected == opening and (args.running or value['phase'] == 'opening'):
        return
    raise RuntimeError(f'interrupted activation in {path}; review the recorded releases and opening data '
                       'before starting either stack')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record', type=Path)
    commands = parser.add_subparsers(dest='command', required=True)
    start = commands.add_parser('begin')
    for name in ('target', 'compute', 'device', 'host', 'opening-compute', 'opening-device'):
        start.add_argument(f'--{name}', required=True)
    start.add_argument('--domain', type=int, required=True)
    start.add_argument('--contract', type=Path)
    start.add_argument('--launcher-pid', type=int)
    update = commands.add_parser('checkpoint')
    update.add_argument('target')
    update.add_argument('phase', choices=PHASES[1:])
    update.add_argument('--backup', type=Path)
    finalize = commands.add_parser('finalize')
    finalize.add_argument('target')
    finalize.add_argument('active_compute')
    finalize.add_argument('active_device')
    gate = commands.add_parser('guard')
    gate.add_argument('target')
    gate.add_argument('active_compute')
    gate.add_argument('active_device')
    gate.add_argument('--running', action='store_true')
    item = commands.add_parser('mapping')
    item.add_argument('field', choices=('rtabmap_database', 'map_bundle'))
    commands.add_parser('show')
    args = parser.parse_args()
    try:
        if args.command == 'begin':
            begin(args.record, args)
        elif args.command == 'checkpoint':
            if (args.phase == 'backed_up') != bool(args.backup):
                parser.error('the backed_up checkpoint requires the opening backup path')
            checkpoint(args.record, args)
        elif args.command == 'guard':
            guard(args.record, args)
        elif args.command == 'finalize':
            if args.record.is_file():
                value = read(args.record)
                if value['target'] == args.target and value['phase'] != 'verified':
                    if (args.active_compute, args.active_device) != target_pair(value):
                        raise ValueError('the verified host pair does not match the activation')
                    args.phase = 'verified'
                    checkpoint(args.record, args)
        elif args.command == 'mapping':
            print(read(args.record)['mapping'].get(args.field, ''))
        else:
            print(json.dumps(read(args.record), indent=2, sort_keys=True))
    except (OSError, TypeError, ValueError, KeyError, RuntimeError) as error:
        parser.exit(1, f'split deployment activation: {error}\n')


if __name__ == '__main__':
    main()
