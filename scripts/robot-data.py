#!/usr/bin/env python3
"""Audit, back up, restore and verify the robot's local data (config/data_retention.yaml).

  audit              report files whose permissions exceed their data class's mode
  backup DEST        snapshot the stopped owners' journals and records together
  restore BACKUP     verify the backup, keep the replaced files, restore, rebuild indexes and verify
  recover            complete or undo an interrupted restore
  rehearse BACKUP    exercise opening, candidate and rollback readers on disposable copies
  require-settled    refuse release cutover while queued or executing tasks remain
  verify             check the required stores, schema, integrity, cursors and evidence

Back up and restore with the compute stack stopped under the supported-arm runbook.
This command checks local stores and does not contact the robot.
"""

import argparse
import json
import os
from pathlib import Path
import sqlite3
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lekiwi_rmf.robot_data import audit, backup, recover, rehearse, require_settled, restore, verify  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('audit', 'backup', 'restore', 'recover', 'rehearse', 'require-settled', 'verify'))
    parser.add_argument('path', nargs='?', type=Path, help='backup destination (backup) or backup directory (restore)')
    parser.add_argument('--home', type=Path, default=Path.home())
    parser.add_argument('--domain', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', '0') or 0))
    parser.add_argument('--sim', action='store_true', help='the simulation stores of that domain')
    parser.add_argument('--quick', action='store_true', help='check the installed layout and cursors without scanning records')
    parser.add_argument('--present', action='store_true', help='check installed stores before starting their owners')
    parser.add_argument('--revision', help='selected source revision associated with an opening backup')
    parser.add_argument('--release', help='restore the layout from this exact backup revision for paired rollback')
    parser.add_argument('--sealed-release', type=Path, help='sealed compute release that will open the rollback data')
    parser.add_argument('--rtabmap', type=Path, help='managed graph path for coordinated backup, restore, recovery and verification')
    args = parser.parse_args(argv)
    if (args.path is None) == (args.command in ('backup', 'restore', 'rehearse')):
        parser.error(f'{args.command} {"needs" if args.path is None else "takes no"} path')
    if not 0 <= args.domain <= 232:
        parser.error('--domain must be within 0..232')
    if (args.quick or args.present) and args.command != 'verify':
        parser.error('--quick and --present apply only to verify')
    if args.revision and (args.command != 'backup' or len(args.revision) != 40
                          or any(c not in '0123456789abcdef' for c in args.revision)):
        parser.error('--revision requires backup and a full 40-character Git SHA')
    if (args.release or args.sealed_release) and args.command not in ('restore', 'rehearse'):
        parser.error('--release and --sealed-release apply to restore and rehearse')
    if bool(args.release) != bool(args.sealed_release) or args.command == 'rehearse' and not args.release:
        parser.error('paired rollback and rehearsal need both --release and --sealed-release')
    if args.rtabmap is not None and args.command not in ('backup', 'restore', 'recover', 'verify'):
        parser.error('--rtabmap applies to backup, restore, recover and verify')
    failed = False
    try:
        if args.command == 'audit':
            result = audit(args.home, domain=args.domain, sim=args.sim)
            failed = bool(result)
        elif args.command == 'backup':
            result = backup(args.home, args.path, domain=args.domain, sim=args.sim, revision=args.revision, rtabmap=args.rtabmap)
        elif args.command == 'restore':
            result = restore(args.path, args.home, release=args.release, release_path=args.sealed_release, rtabmap=args.rtabmap)
            failed = not result['verification']['healthy']
        elif args.command == 'recover':
            result = recover(args.home, rtabmap=args.rtabmap)
        elif args.command == 'rehearse':
            result = rehearse(args.path, args.sealed_release, args.release)
        elif args.command == 'require-settled':
            require_settled(args.home, domain=args.domain, sim=args.sim)
            result = {'settled': True}
        else:
            result = verify(args.home, domain=args.domain, sim=args.sim,
                            required=() if args.present else None, thorough=not args.quick, rtabmap=args.rtabmap)
            failed = not result['healthy']
    except (OSError, RuntimeError, ValueError, sqlite3.DatabaseError) as error:
        print(f'{parser.prog}: {error}', file=sys.stderr)
        return 1
    print(json.dumps(result, indent=2, sort_keys=True))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
