"""Robot-local data classes, backup, restore and post-restore verification (config/data_retention.yaml).

A backup holds the robot's journals and records (task journal, observation store with its evidence,
spatial memory, arm calibration) and manifests of the artifacts it runs. Restoring checks every file
against the backup manifest, keeps what it replaces, rebuilds SQLite indexes and reconciles each
observation record with its evidence bytes: a store whose records restored without matching images
recovers its history but is reported as visual evidence unverified, never as intact memory.
"""

import datetime
from contextlib import ExitStack, closing
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
from tempfile import NamedTemporaryFile, TemporaryDirectory
from uuid import uuid4

import yaml

from lekiwi_rmf.arm_trajectory import load_calibration
from lekiwi_rmf.object_cameras import config_directory
from lekiwi_rmf.object_observations import OBSERVATION_SCHEMA, initialize_observations, observation_epoch, valid_id
from lekiwi_rmf.perception_query import observation_query_labels
from lekiwi_rmf.spatial_anchors import SCHEMA_VERSION as SPATIAL_VERSION, initialize_spatial, prepare_revision_anchors
from lekiwi_rmf.store_lock import lock_store, restore_fence
from lekiwi_rmf.task_journal import CAPABILITY_RESOURCES
from lekiwi_rmf.task_journal import SCHEMA as JOURNAL_SCHEMA
from lekiwi_rmf.task_journal import current_journal_id, empty_journal, initialize_journal, seal_journal_layout

SCHEMA = 'lekiwi.robot_data_backup/1'
CLASSES = ('transient_buffer', 'pinned_evidence', 'training_samples', 'model_artifacts')
KINDS = ('sqlite', 'file')
# Installed schemas the owners accept after offline restore.
SUPPORTED_VERSIONS = {
    'task_journal': (JOURNAL_SCHEMA,), 'observations': (OBSERVATION_SCHEMA,), 'spatial_memory': (SPATIAL_VERSION,),
}


def _relative(text):
    path = Path(str(text))
    if path.is_absolute() or '..' in path.parts:
        raise ValueError(f'{text} must be relative to the robot home')
    return path


def load_policy(path=None):
    """Validate the tracked policy and resolve every retention reference to its enforcing parameter."""
    path = Path(path) if path else config_directory() / 'data_retention.yaml'
    document = yaml.safe_load(path.read_text())
    if not isinstance(document, dict) or set(document) != {'classes', 'stores', 'artifact_manifests'}:
        raise ValueError('data retention must define classes, stores and artifact_manifests')
    classes, stores = document['classes'], document['stores']
    if not isinstance(classes, dict) or set(classes) != set(CLASSES):
        raise ValueError(f'data retention must define exactly the classes {CLASSES}')
    if not isinstance(stores, dict) or not stores:
        raise ValueError('data retention needs at least one store')
    for name, store in stores.items():
        if (not isinstance(store, dict) or set(store) != {'path', 'kind', 'lock'} or store['kind'] not in KINDS
                or type(store['lock']) is not bool):
            raise ValueError(f'store {name} needs path, kind {KINDS} and a boolean lock')
        if store['kind'] == 'sqlite' and not store['lock']:
            raise ValueError(f'SQLite store {name} requires an owner lock')
        _relative(store['path'])
    resolved = {}
    for name, value in classes.items():
        if (not isinstance(value, dict) or len(set(value) & {'store', 'locations'}) != 1
                or set(value) - {'store', 'locations'} != {'holds', 'retention', 'expiry', 'mode'}):
            raise ValueError(f'class {name} needs holds, retention, expiry, mode and one store or locations')
        if 'store' in value and value['store'] not in stores:
            raise ValueError(f'class {name} names an unknown store')
        if 'locations' in value:
            if not isinstance(value['locations'], list) or not value['locations']:
                raise ValueError(f'class {name} locations must be a non-empty list')
            for location in value['locations']:
                _relative(location)
        # Recorded images and journals are owner-only; no class may be writable by other accounts.
        if value['mode'] not in ('0600', '0700', '0775'):
            raise ValueError(f'class {name} mode must be 0600, 0700 or 0775')
        retention = value['retention']
        if retention is not None:
            if not isinstance(retention, dict) or set(retention) != {'file', 'node', 'parameter'}:
                raise ValueError(f'class {name} retention must name file, node and parameter')
            owner = yaml.safe_load((config_directory() / retention['file']).read_text())
            seconds = owner.get(retention['node'], {}).get('ros__parameters', {}).get(retention['parameter'])
            if type(seconds) not in (int, float) or seconds <= 0:
                raise ValueError(f'class {name} retention does not resolve to a positive tracked parameter')
            retention = float(seconds)
        resolved[name] = {**value, 'retention_sec': retention}
    manifests = document['artifact_manifests']
    if not isinstance(manifests, dict):
        raise ValueError('artifact_manifests must map names to directories')
    for directory in manifests.values():
        _relative(directory)
    return {'classes': resolved, 'stores': stores, 'artifact_manifests': manifests}


def store_paths(policy, home, domain=0, sim=False):
    """Where each store lives for this ROS domain, with the same suffix rule as the owning nodes."""
    suffix = (f'_{domain}' if domain else '') + ('_sim' if sim else '')
    return {name: Path(home) / store['path'].format(
        suffix=f'_{domain}' + ('_sim' if sim else '') if name in ('observations', 'spatial_memory') else suffix)
        for name, store in policy['stores'].items()}


def _with_navigation_graph(policy, home, database):
    if database is None:
        return policy
    home, path = Path(home).resolve(), Path(database).expanduser()
    if not path.is_absolute() or not path.resolve().is_relative_to(home):
        raise ValueError('the managed RTAB-Map path must be absolute and within the robot home')
    if path.is_symlink():
        raise ValueError('the managed RTAB-Map path cannot be a symlink')
    relative = path.resolve().relative_to(home)
    if '{' in str(relative) or '}' in str(relative):
        raise ValueError('RTAB-Map path cannot contain format fields')
    if relative in (Path('.'), Path('.ros')) or path.suffix != '.db':
        raise ValueError('the managed RTAB-Map path must name a .db file')
    if any(relative.match(store['path'].replace('{suffix}', '*')) for store in policy['stores'].values()):
        raise ValueError('the RTAB-Map path overlaps a robot store')
    return {**policy, 'stores': {
        **policy['stores'], 'rtabmap': {'path': str(relative), 'kind': 'sqlite', 'lock': True},
    }}


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _snapshot(source, target):
    """Snapshot one database, including any committed WAL."""
    reader = _read_database(source)
    writer = sqlite3.connect(target)
    try:
        reader.backup(writer)
    finally:
        writer.close()
        reader.close()


def artifact_manifest(directory):
    """Every file under an artifact directory by relative path, size and digest; weights are not copied."""
    directory = Path(directory)
    if not directory.is_dir():
        return {}
    return {str(path.relative_to(directory)): {'size': path.stat().st_size, 'sha256': digest(path)}
            for path in sorted(directory.rglob('*')) if path.is_file() and not path.is_symlink()}


def backup(home, destination, *, domain=0, sim=False, policy=None, now=None, revision=None, rtabmap=None):
    policy = _with_navigation_graph(policy or load_policy(), home, rtabmap)
    home, destination = Path(home), Path(destination)
    paths = store_paths(policy, home, domain, sim)
    with ExitStack() as locks:
        _lock_stores(home, paths, policy, locks)
        return _backup(home, destination, paths, policy, domain, sim, now, revision)


def _backup(home, destination, paths, policy, domain, sim, now, revision):
    destination.mkdir(mode=0o700, parents=True, exist_ok=False)
    files, absent = {}, []
    for name, source in paths.items():
        if not source.is_file():
            absent.append(name)
            continue
        target = destination / f'{name}{source.suffix}'
        sealed_graph = name == 'rtabmap' and not Path(f'{source}-wal').exists()
        if policy['stores'][name]['kind'] == 'sqlite' and not sealed_graph:
            _snapshot(source, target)
        else:
            shutil.copyfile(source, target)
        target.chmod(0o600)
        files[name] = {'file': target.name, 'source': str(source.relative_to(home)),
                       'size': target.stat().st_size, 'sha256': digest(target)}
    deployed = home / '.ros/lekiwi/deployed-revision'
    manifest = {
        'schema': SCHEMA, 'created_at': (now or datetime.datetime.now(datetime.timezone.utc)).isoformat(),
        'domain': domain, 'sim': sim,
        'deployed_revision': revision or (deployed.read_text().strip() if deployed.is_file() else None),
        'stores': files, 'absent': absent,
        'rtabmap_path': policy['stores']['rtabmap']['path'] if 'rtabmap' in paths else None,
        'artifacts': {name: artifact_manifest(home / directory) for name, directory in policy['artifact_manifests'].items()}}
    for entry in files.values():
        _sync(destination / entry['file'])
    _write_record(destination / 'manifest.json', manifest)
    return manifest


def read_backup(directory):
    """The manifest, after every listed file proved byte-identical to what was backed up."""
    directory = Path(directory)
    manifest = json.loads((directory / 'manifest.json').read_text())
    if not isinstance(manifest, dict) or manifest.get('schema') != SCHEMA or not isinstance(manifest.get('stores'), dict):
        raise ValueError('not a robot data backup')
    if (type(manifest.get('domain')) is not int or not 0 <= manifest['domain'] <= 232
            or type(manifest.get('sim')) is not bool or not isinstance(manifest.get('absent'), list)):
        raise ValueError('backup needs a valid ROS domain, simulation flag and absent-store list')
    entries, absent = manifest['stores'], manifest['absent']
    if (any(not isinstance(name, str) or not name for name in absent)
            or len(set(absent)) != len(absent) or set(absent) & set(entries)):
        raise ValueError('backup has an invalid absent-store list')
    seen = set()
    for name, entry in entries.items():
        if (not isinstance(entry, dict) or not isinstance(entry.get('file'), str)
                or not entry['file'] or Path(entry['file']).name != entry['file']
                or entry['file'] in ('.', '..') or type(entry.get('size')) is not int
                or entry['size'] < 0 or not isinstance(entry.get('sha256'), str)):
            raise ValueError(f'{name} has an invalid backup file entry')
        path = directory / Path(entry['file']).name
        if path.name in seen:
            raise ValueError(f'{name} duplicates another backup entry')
        seen.add(path.name)
        _verify_backup_file(name, entry, path)
    return manifest


def _verify_backup_file(name, entry, path):
    if path.is_symlink() or not path.is_file() or path.stat().st_size != entry['size'] or digest(path) != entry['sha256']:
        raise ValueError(f'{name} in the backup is missing or corrupt')


def _upgrade_task_journal(database: sqlite3.Connection, version: int) -> None:
    # DEBT: docs/operations.md#versioned-contracts
    with database:
        database.execute('BEGIN')
        if version < 2:
            # Old rows may already have been sent. Retain that uncertainty.
            database.execute('ALTER TABLE tasks ADD COLUMN dispatched INTEGER NOT NULL DEFAULT 1')
        if version < 3:
            database.execute("ALTER TABLE tasks ADD COLUMN server_id TEXT NOT NULL DEFAULT ''")
            database.execute('ALTER TABLE tasks ADD COLUMN remaining_sec REAL')
            database.execute('ALTER TABLE tasks ADD COLUMN navigation_stopped INTEGER NOT NULL DEFAULT 0')
        if version < 4:
            database.execute('ALTER TABLE tasks ADD COLUMN pause_requested INTEGER NOT NULL DEFAULT 0')
            if version == 3:
                database.execute("""UPDATE tasks SET pause_requested=1
                    WHERE capability='navigate' AND dispatched=1 AND state='paused'""")
        for column in ("owner TEXT NOT NULL DEFAULT ''", 'generation INTEGER NOT NULL DEFAULT 0',
                       'reconciled_generation INTEGER NOT NULL DEFAULT 0',
                       "resources TEXT NOT NULL DEFAULT '[]'", 'api_schema INTEGER NOT NULL DEFAULT 1',
                       "digest TEXT NOT NULL DEFAULT ''", "cancel_receipt TEXT NOT NULL DEFAULT ''",
                       "checkpoint TEXT NOT NULL DEFAULT ''", "compensation TEXT NOT NULL DEFAULT ''",
                       "compensates TEXT NOT NULL DEFAULT ''"):
            database.execute(f'ALTER TABLE tasks ADD COLUMN {column}')
        for capability, names in CAPABILITY_RESOURCES.items():
            database.execute("""UPDATE tasks SET resources=? WHERE capability=?
                AND state NOT IN ('succeeded','canceled','failed')""", (json.dumps(list(names)), capability))
        seal_journal_layout(database)


def _prepare_task_journal_snapshot(path):
    """Qualify the staged file before replacing any installed store."""
    try:
        with closing(sqlite3.connect(path)) as database:
            version = database.execute('PRAGMA user_version').fetchone()[0]
            if version not in range(JOURNAL_SCHEMA + 1):
                raise ValueError('unsupported task journal version in backup')
            if version == 0 and empty_journal(database):
                initialize_journal(database)
            elif version < JOURNAL_SCHEMA:
                _upgrade_task_journal(database, version)
            current_journal_id(database)
            if database.execute('PRAGMA integrity_check').fetchall() != [('ok',)]:
                raise ValueError('corrupt task journal in backup')
    except sqlite3.DatabaseError as error:
        raise ValueError('unreadable task journal in backup') from error


def _read_database(path):
    return sqlite3.connect(f'{Path(path).resolve().as_uri()}?mode=ro', uri=True)


def _transaction(home):
    return Path(home) / '.ros/lekiwi/data-restore.json'


def _lock_stores(home, paths, policy, locks, *, recovering=False):
    locks.enter_context(lock_store(_transaction(home)))
    if _transaction(home).exists() and not recovering:
        raise RuntimeError('robot data restore is interrupted; run robot-data.py recover while the stack is stopped')
    for name, path in sorted(paths.items()):
        if not path.resolve().is_relative_to(home.resolve()) or path.is_symlink():
            raise ValueError(f'{name} store path escapes the robot home or is a symlink')
        if policy['stores'][name]['lock']:
            try:
                locks.enter_context(lock_store(path, recovering=recovering))
            except BlockingIOError as error:
                raise RuntimeError(f'{path.name} is open by its node; stop the robot services first') from error


def _sync(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _write_record(path, value):
    with NamedTemporaryFile(mode='w', dir=path.parent, prefix=f'.{path.name}-', delete=False) as temporary:
        staging = Path(temporary.name)
        try:
            json.dump(value, temporary, indent=2, sort_keys=True)
            temporary.write('\n')
            temporary.flush()
            os.fsync(temporary.fileno())
            os.replace(staging, path)
            _sync(path.parent)
        finally:
            staging.unlink(missing_ok=True)


def _prepare_spatial_snapshot(staging):
    """Preserve retained map identities and create only the new tables and indexes."""
    with closing(sqlite3.connect(staging)) as database:
        version = database.execute('PRAGMA user_version').fetchone()[0]
        if version not in range(SPATIAL_VERSION + 1):
            raise ValueError(f'unsupported spatial database version {version} in backup')
        if version < SPATIAL_VERSION:
            columns = {row[1] for row in database.execute('PRAGMA table_info(object_metric_evidence)')}
            revisions = {row[1] for row in database.execute('PRAGMA table_info(revisions)')}
            with database:
                if columns:
                    for name in ('model_sha256', 'profile_revision', 'camera_id'):
                        if name not in columns:
                            database.execute(f'ALTER TABLE object_metric_evidence ADD COLUMN {name} TEXT')
                if revisions:
                    if 'anchor_refs' not in revisions:
                        database.execute("ALTER TABLE revisions ADD COLUMN anchor_refs TEXT NOT NULL DEFAULT '[]'")
                    prepare_revision_anchors(database)
            initialize_spatial(database)


def _prepare_observation_snapshot(staging):
    """Record the vocabulary on a verified, offline copy without changing capture identity."""
    with closing(sqlite3.connect(staging)) as database, database:
        version = database.execute('PRAGMA user_version').fetchone()[0]
        if version == 0:
            initialize_observations(database)
        elif version != OBSERVATION_SCHEMA:
            raise ValueError(f'unsupported observation database version {version} in backup')
        unmarked = database.execute(
            """SELECT sequence, id, document FROM observations
               WHERE json_type(document, '$.vocabulary') IS NULL OR
                     (json_extract(document, '$.vocabulary') = 'closed'
                      AND json_type(document, '$.query') = 'null')
               ORDER BY sequence"""
        )
        for sequence, observation_id, raw in unmarked:
            document = json.loads(raw)
            # The original closed-proposal writer bound the model and proposal revision
            # into the inference ID. Open captures also bind the query revision.
            try:
                capture = json.dumps(
                    [document['camera_id'], document['frame_id'], document['stamp']],
                    sort_keys=True,
                ).encode()
                capture_id = hashlib.sha256(capture).hexdigest()
                inference = f"{capture_id}:{document['model_sha256']}:{document['profile']['revision']}"
                if (document.get('query') is not None or document['capture_id'] != capture_id
                        or document['id'] != observation_id
                        or hashlib.sha256(inference.encode()).hexdigest() != observation_id):
                    raise ValueError('capture identity does not identify a closed proposal')
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(
                    f'observation sequence {sequence} lacks a provable vocabulary marker'
                ) from error
            document['vocabulary'] = 'closed'
            document.pop('query', None)
            marked = json.dumps(document, allow_nan=False, sort_keys=True)
            database.execute(
                'UPDATE observations SET document=?, bytes=bytes+? WHERE sequence=?',
                (marked, len(marked.encode()) - len(raw.encode()), sequence),
            )


def _valid_stamp(stamp):
    return isinstance(stamp, str) and stamp and Path(stamp).name == stamp and stamp not in ('.', '..')


def _previous(target, stamp):
    return target.with_name(f'{target.name}.pre-restore-{stamp}')


def _restore_members(paths, staged, policy):
    members = {}
    for name in staged:
        target = paths[name]
        suffixes = ('', '-wal', '-shm') if policy['stores'][name]['kind'] == 'sqlite' else ('',)
        for suffix in suffixes:
            current = Path(f'{target}{suffix}')
            if current.is_symlink() or (current.exists() and not current.is_file()):
                raise ValueError(f'invalid installed path for {name}{suffix}')
        members[name] = [suffix for suffix in suffixes if Path(f'{target}{suffix}').is_file()]
    return members


def _finish_restore(home, paths, record, policy):
    """Recover the old generation or finish publishing the committed one."""
    affected = record['members']
    if record['phase'] == 'applying':
        for name, saved in affected.items():
            target = paths[name]
            suffixes = ('', '-wal', '-shm') if policy['stores'][name]['kind'] == 'sqlite' else ('',)
            for suffix in suffixes:
                current = Path(f'{target}{suffix}')
                if suffix in saved:
                    original = Path(f'{_previous(target, record["stamp"])}{suffix}')
                    # The reopened store must never write through a link to the retained original.
                    with NamedTemporaryFile(dir=current.parent, prefix=f'.{current.name}.recovering-',
                                            delete=False) as temporary:
                        staging = Path(temporary.name)
                        try:
                            with original.open('rb') as source:
                                shutil.copyfileobj(source, temporary)
                            temporary.flush()
                            os.fsync(temporary.fileno())
                            os.replace(staging, current)
                        finally:
                            staging.unlink(missing_ok=True)
                else:
                    current.unlink(missing_ok=True)
        for parent in {paths[name].parent for name in affected}:
            _sync(parent)
        # Recovery completed before any owner may return to service. A subsequent
        # recovery only clears markers, so it cannot overwrite a reopened writer.
        record['phase'] = 'finished'
        _write_record(_transaction(home), record)
    elif record['phase'] == 'preparing':
        # No files were activated. Drop partial links to the stores that will reopen.
        for name, saved in affected.items():
            previous = _previous(paths[name], record['stamp'])
            for suffix in saved:
                Path(f'{previous}{suffix}').unlink(missing_ok=True)
    for name in affected:
        marker = restore_fence(paths[name])
        marker.unlink(missing_ok=True)
        _sync(marker.parent)
    intent = _transaction(home)
    intent.unlink()
    _sync(intent.parent)


def recover(home, *, policy=None, rtabmap=None):
    """Complete a committed restore or roll back an interrupted activation."""
    policy = policy or load_policy()
    home = Path(home)
    intent = _transaction(home)
    if not intent.is_file():
        return {'recovered': False}
    record = json.loads(intent.read_text())
    if (not isinstance(record, dict) or not _valid_stamp(record.get('stamp'))
            or type(record.get('domain')) is not int or not 0 <= record['domain'] <= 232
            or type(record.get('sim')) is not bool or record.get('phase') not in ('preparing', 'applying', 'finished')
            or not isinstance(record.get('members'), dict)):
        raise ValueError('invalid robot data restore recovery record')
    policy = _with_navigation_graph(policy, home, rtabmap)
    expected_graph = policy['stores'].get('rtabmap', {}).get('path')
    if record.get('rtabmap_path') != expected_graph:
        raise ValueError('recovery requires the RTAB-Map path of the interrupted restore')
    paths = store_paths(policy, home, record['domain'], record['sim'])
    if any(name not in paths or not isinstance(saved, list)
           or any(value not in ('', '-wal', '-shm') for value in saved)
           for name, saved in record['members'].items()):
        raise ValueError('invalid restore recovery members')
    activated = record['phase'] == 'finished'
    with ExitStack() as locks:
        _lock_stores(home, paths, policy, locks, recovering=True)
        if json.loads(intent.read_text()) != record:
            raise RuntimeError('restore recovery changed while acquiring the locks')
        _finish_restore(home, paths, record, policy)
    return {'recovered': True, 'activated': activated}


def _activate(home, paths, staged, policy, domain, sim, stamp):
    members = _restore_members(paths, staged, policy)
    kept = {}
    record = {'phase': 'preparing', 'stamp': stamp, 'members': members, 'domain': domain, 'sim': sim,
              'rtabmap_path': policy['stores'].get('rtabmap', {}).get('path')}
    intent = _transaction(home)
    _write_record(intent, record)
    try:
        for name, saved in members.items():
            target = paths[name]
            marker = restore_fence(target)
            with marker.open('xb') as fence:
                os.fsync(fence.fileno())
            previous = _previous(target, stamp)
            if '' in saved:
                kept[name] = str(previous)
            for suffix in saved:
                os.link(Path(f'{target}{suffix}'), Path(f'{previous}{suffix}'))
            _sync(target.parent)
        record['phase'] = 'applying'
        _write_record(intent, record)
        for name, staging in staged.items():
            target = paths[name]
            for suffix in ('-wal', '-shm'):
                if suffix in members[name]:
                    Path(f'{target}{suffix}').unlink()
            if staging is None:
                target.unlink(missing_ok=True)
            else:
                os.replace(staging, target)
            _sync(target.parent)
        record['phase'] = 'finished'
        _write_record(intent, record)
    except BaseException:
        # Use the durable phase; a failed sync may occur after the rename.
        _finish_restore(home, paths, json.loads(intent.read_text()), policy)
        raise
    _finish_restore(home, paths, record, policy)
    return kept


def _qualify_rollback(staged, release_path, revision):
    tool = Path(__file__).resolve().parents[1] / 'scripts/check-robot-data-readers.py'
    source = release_path / 'source'
    try:
        subprocess.run([sys.executable, '-B', str(tool.with_name('check-release.py')),
                        'verify', str(release_path), revision, 'compute'], check=True)
        subprocess.run([sys.executable, '-B', str(tool), str(source),
                        *(f'{name}={path}' for name, path in staged.items())], check=True)
    except subprocess.CalledProcessError as error:
        raise ValueError('the sealed rollback release could not qualify the opening data') from error


def restore(directory, home, *, policy=None, stamp=None, release=None, release_path=None, rtabmap=None):
    """Restore one validated generation while all database owners are fenced."""
    directory, home = Path(directory), Path(home)
    policy = _with_navigation_graph(policy or load_policy(), home, rtabmap)
    manifest = read_backup(directory)
    if manifest.get('rtabmap_path') != policy['stores'].get('rtabmap', {}).get('path'):
        raise ValueError('restore requires the tracked RTAB-Map path from the opening backup')
    domain, sim = manifest['domain'], manifest['sim']
    paths = store_paths(policy, home, domain, sim)
    if set(manifest['stores']) | set(manifest['absent']) != set(paths):
        raise ValueError('the backup must declare every store in this policy')
    if not manifest['stores']:
        raise ValueError('the backup contains no robot data')
    if (release is None) != (release_path is None):
        raise ValueError('paired rollback requires the opening revision and its sealed compute release')
    if release is not None and (len(release) != 40 or any(c not in '0123456789abcdef' for c in release)
                                or manifest.get('deployed_revision') != release):
        raise ValueError('the opening data backup does not belong to the selected release')
    stamp = stamp or datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    if not _valid_stamp(stamp):
        raise ValueError('restore stamp must be a filename component')
    with ExitStack() as cleanup:
        _lock_stores(home, paths, policy, cleanup)
        if (release is None and 'observations' in manifest['stores'] and 'spatial_memory' not in manifest['stores']
                and paths['spatial_memory'].exists()):
            raise ValueError('restore observations and installed spatial memory together')
        staged = {}
        for name, entry in manifest['stores'].items():
            target = paths[name]
            target.parent.mkdir(parents=True, exist_ok=True)
            previous = _previous(target, stamp)
            for suffix in ('', '-wal', '-shm'):
                if Path(f'{previous}{suffix}').exists():
                    raise ValueError(f'{name} pre-restore copy already exists')
            with NamedTemporaryFile(dir=target.parent, prefix=f'.{target.name}.restoring-', delete=False) as temporary:
                staging = Path(temporary.name)
            cleanup.callback(staging.unlink, missing_ok=True)
            shutil.copyfile(directory / Path(entry['file']).name, staging, follow_symlinks=False)
            _verify_backup_file(name, entry, staging)
            if release is None:
                try:
                    if name == 'task_journal':
                        _prepare_task_journal_snapshot(staging)
                    elif name == 'observations':
                        _prepare_observation_snapshot(staging)
                    elif name == 'spatial_memory':
                        _prepare_spatial_snapshot(staging)
                except sqlite3.DatabaseError as error:
                    raise ValueError(f'{name} in the backup cannot be prepared: {error}') from error
            staged[name] = staging
        prospective = {**paths, **staged} if release is None else staged
        _check_cursor(prospective)
        _rebase_cursor(staged, paths)
        if release is not None:
            for store in (staged.get('task_journal'), paths['task_journal']):
                if store and store.is_file():
                    with closing(_read_database(store)) as database:
                        if database.execute("""SELECT 1 FROM tasks
                                WHERE state NOT IN ('succeeded','canceled','failed') LIMIT 1""").fetchone():
                            raise RuntimeError('settle pending robot tasks before release rollback')
        for name, staging in staged.items():
            if policy['stores'][name]['kind'] == 'sqlite' and name != 'rtabmap':
                with closing(sqlite3.connect(staging)) as database:
                    database.execute('PRAGMA journal_mode=DELETE')
                    if release is None:
                        database.execute('REINDEX')
            _sync(staging)
        verification = _verify_paths(staged, policy, required=set(staged), release=release)
        if not verification['healthy']:
            details = {name: value for name, value in verification.items() if isinstance(value, dict)}
            raise ValueError(f'backup stores failed verification: {details}')
        activation = dict(staged)
        if release is not None:
            activation.update({name: None for name in manifest['absent'] if paths[name].exists()})
            for name in activation.keys() - staged.keys():
                previous = _previous(paths[name], stamp)
                if any(Path(f'{previous}{suffix}').exists() for suffix in ('', '-wal', '-shm')):
                    raise ValueError(f'{name} pre-restore copy already exists')
        if release is not None:
            _qualify_rollback(staged, Path(release_path).resolve(strict=True), release)
        kept = _activate(home, paths, activation, policy, domain, sim, stamp)
        for entry in verification.values():
            if isinstance(entry, dict) and 'indexes_rebuilt' in entry:
                entry['indexes_rebuilt'] = release is None
        return {'restored': sorted(staged), 'kept': kept, 'absent': manifest['absent'], 'verification': verification}


def rehearse(directory, opening_release, revision):
    """Exercise the two releases against copies of the same immutable opening backup."""
    directory = Path(directory)
    manifest = read_backup(directory)
    graph = manifest.get('rtabmap_path')
    if manifest.get('deployed_revision') != revision or 'task_journal' not in manifest['stores']:
        raise ValueError('rehearsal needs the sealed opening revision and its settled task journal')
    with TemporaryDirectory(prefix='lekiwi-data-rehearsal-') as scratch:
        home = Path(scratch)
        rtabmap = home / _relative(graph) if graph else None
        opening = restore(directory, home, stamp='opening', release=revision,
                          release_path=Path(opening_release), rtabmap=rtabmap)
        candidate = restore(directory, home, stamp='candidate', rtabmap=rtabmap)
        require_settled(home, domain=manifest['domain'], sim=manifest['sim'])
        rolled_back = restore(directory, home, stamp='rollback', release=revision,
                              release_path=Path(opening_release), rtabmap=rtabmap)
        if graph and 'rtabmap' in manifest['stores'] and digest(rtabmap) != manifest['stores']['rtabmap']['sha256']:
            raise RuntimeError('rollback changed the sealed RTAB-Map graph')
    return {'opening_release': revision, 'manifest_sha256': digest(directory / 'manifest.json'),
            'opening': opening['verification'], 'candidate': candidate['verification'],
            'rollback': rolled_back['verification']}


def _schema_layout(database):
    columns = database.execute("""
        SELECT relations.name, columns.name, columns.type, columns.pk
        FROM sqlite_schema AS relations JOIN pragma_table_info(relations.name) AS columns
        WHERE relations.type='table' AND relations.name NOT LIKE 'sqlite_%'
    """)
    indexes = database.execute("SELECT tbl_name, name FROM sqlite_schema WHERE type='index' AND sql IS NOT NULL")
    return set(columns) | set(indexes)


def _verify_layout(database, initialize):
    with closing(sqlite3.connect(':memory:')) as expected:
        initialize(expected)
        if not _schema_layout(expected) <= _schema_layout(database):
            raise ValueError('installed database is missing required columns, tables or indexes')


def _observation_boundary(database):
    if database.execute("SELECT 1 FROM sqlite_schema WHERE type='table' AND name='observations'").fetchone() is None:
        return None  # A retained backup can predate the observation store.
    epoch = observation_epoch(database)
    counters = database.execute("SELECT seq FROM sqlite_sequence WHERE name='observations'").fetchall()
    sequence = counters[0][0] if len(counters) == 1 else 0
    latest, = database.execute('SELECT COALESCE(MAX(sequence),0) FROM observations').fetchone()
    if len(counters) > 1 or type(sequence) is not int or not 0 <= latest <= sequence:
        raise ValueError('observation store has an invalid sequence counter')
    evicted = database.execute('SELECT sequence FROM evicted').fetchall()
    if len(evicted) != 1 or type(evicted[0][0]) is not int or not 0 <= evicted[0][0] <= sequence:
        raise ValueError('observation store has an invalid eviction cursor')
    return epoch, sequence, evicted[0][0]


def _check_cursor(paths):
    observation, spatial = paths.get('observations'), paths.get('spatial_memory')
    if not observation or not spatial or not observation.is_file() or not spatial.is_file():
        return
    with closing(_read_database(observation)) as writer, closing(_read_database(spatial)) as reader:
        if reader.execute("SELECT 1 FROM sqlite_schema WHERE type='table' AND name='object_cursor'").fetchone() is None:
            return  # A retained spatial backup can predate object-map ingestion.
        cursors = reader.execute('SELECT epoch, sequence, evicted FROM object_cursor').fetchall()
        if not cursors:
            return
        if len(cursors) != 1:
            raise ValueError('spatial memory has multiple observation cursors')
        epoch, sequence, evicted = cursors[0]
        if (not isinstance(epoch, str) or len(epoch) != 32 or any(c not in '0123456789abcdef' for c in epoch)
                or type(sequence) is not int or type(evicted) is not int or min(sequence, evicted) < 0):
            raise ValueError('spatial observation cursor is invalid')
        writer.execute('BEGIN')
        boundary = _observation_boundary(writer)
        if boundary and epoch == boundary[0] and (sequence > boundary[1] or evicted > boundary[2]):
            raise ValueError('spatial observation cursor is ahead of the observation snapshot')


def _rebase_cursor(staged, paths):
    """An older snapshot gives external cursors a new epoch before its sequence can repeat."""
    observation = staged.get('observations')
    if not observation:
        return
    with closing(sqlite3.connect(observation)) as database:
        boundary = _observation_boundary(database)
        if boundary is None:
            return
        installed = paths['observations']
        if installed.is_file() and _same_observations(database, boundary, installed):
            return
        old_epoch, epoch = boundary[0], uuid4().hex
        with database:
            database.execute('UPDATE metadata SET epoch=?', (epoch,))
    spatial = staged.get('spatial_memory')
    if spatial:
        with closing(sqlite3.connect(spatial)) as database, database:
            for table in ('object_cursor', 'object_support'):
                if database.execute("SELECT 1 FROM sqlite_schema WHERE type='table' AND name=?", (table,)).fetchone():
                    database.execute(f'UPDATE {table} SET epoch=? WHERE epoch=?', (epoch, old_epoch))


def _same_observations(database, boundary, installed):
    """An in-place format migration preserves the epoch if the retained stream did not change."""
    try:
        with closing(_read_database(installed)) as live:
            return (boundary == _observation_boundary(live)
                    and database.execute('SELECT sequence, id FROM observations ORDER BY sequence').fetchall()
                    == live.execute('SELECT sequence, id FROM observations ORDER BY sequence').fetchall())
    except (sqlite3.DatabaseError, ValueError):
        return False


def _evidence(database):
    counts = {'records': 0, 'matched': 0, 'mismatched': 0}
    for sequence, document, evidence in database.execute('SELECT sequence, document, evidence FROM observations'):
        counts['records'] += 1
        try:
            record = json.loads(document)
            observation_query_labels(record)
            if not valid_id(record.get('capture_id')):
                raise ValueError('invalid capture ID')
            flags = record['input_quality']['flags']
            if not isinstance(flags, list) or any(not isinstance(flag, str) or not flag for flag in flags):
                raise ValueError('invalid input quality flags')
        except (KeyError, AttributeError, TypeError, ValueError, RecursionError) as error:
            raise ValueError(f'observation sequence {sequence} has an invalid document: {error}') from error
        expected = record.get('evidence')
        expected = expected.get('sha256') if isinstance(expected, dict) else None
        matched = isinstance(evidence, bytes) and hashlib.sha256(evidence).hexdigest() == expected
        counts['matched' if matched else 'mismatched'] += 1
    return counts


def _verify_paths(paths, policy, *, required, release=None, thorough=True):
    report, healthy = {}, True
    for name in required - paths.keys():
        report[name] = {'present': False}
        healthy = False
    for name, path in paths.items():
        if not path.is_file():
            report[name] = {'present': False}
            healthy &= name not in required
            continue
        entry = {'present': True}
        if policy['stores'][name]['kind'] == 'sqlite':
            try:
                with closing(_read_database(path)) as database:
                    database.execute('BEGIN')
                    if thorough:
                        entry['integrity'] = '\n'.join(row[0] for row in database.execute('PRAGMA integrity_check'))
                    entry['schema_version'] = database.execute('PRAGMA user_version').fetchone()[0]
                    supported = SUPPORTED_VERSIONS.get(name)
                    entry['schema_supported'] = release is not None or supported is None or entry['schema_version'] in supported
                    if entry['schema_supported'] and release is None:
                        if name == 'task_journal':
                            current_journal_id(database)
                        elif name == 'observations':
                            _verify_layout(database, initialize_observations)
                            _observation_boundary(database)
                            if thorough:
                                entry['evidence'] = _evidence(database)
                        elif name == 'spatial_memory':
                            _verify_layout(database, initialize_spatial)
                            if database.execute("""SELECT 1 FROM revisions WHERE json_type(anchor_refs) != 'array'
                                              OR json_array_length(anchor_refs) != anchors LIMIT 1""").fetchone():
                                raise ValueError('a spatial revision has incomplete anchor membership')
                    entry['indexes_rebuilt'] = False
            except (sqlite3.DatabaseError, RuntimeError, ValueError) as error:
                entry['integrity'] = f'unreadable: {error}'
            healthy &= entry.get('integrity', 'ok') == 'ok' and entry.get('schema_supported', False)
        elif name == 'arm_calibration' and release is None:
            try:
                load_calibration(path)
            except ValueError as error:
                entry['integrity'] = str(error)
                healthy = False
        report[name] = entry
    try:
        _check_cursor(paths)
    except (sqlite3.DatabaseError, ValueError) as error:
        report['observation_cursor_error'] = str(error)
        healthy = False
    counts = report.get('observations', {}).get('evidence')
    report['visual_evidence'] = ('verified' if counts and counts['records'] and not counts['mismatched']
                                 else 'empty' if counts and not counts['records'] else 'unverified')
    report['healthy'] = bool(healthy)
    return report


def verify(home, *, policy=None, domain=0, sim=False, required=None, thorough=True, selected=None, rtabmap=None):
    """Read-only check of the stores selected by the topology and their format and cursor."""
    home = Path(home)
    policy = policy or load_policy()
    paths = store_paths(policy, home, domain, sim)
    if rtabmap is not None:
        graph = Path(rtabmap).expanduser()
        if not graph.is_absolute() or graph.is_symlink() or graph.resolve() in {
            path.resolve() for path in paths.values()
        }:
            raise ValueError('RTAB-Map must name a distinct absolute database path')
        paths['rtabmap'] = graph
        policy = {**policy, 'stores': {**policy['stores'], 'rtabmap': {'kind': 'sqlite', 'lock': True}}}
    if selected is not None:
        if not set(selected) <= paths.keys():
            raise ValueError('verification selected an unknown store')
        paths = {name: paths[name] for name in selected}
    required = set(SUPPORTED_VERSIONS if required is None else required)
    if not required <= paths.keys():
        raise ValueError('verification requires an unknown store')
    if _transaction(home).exists() or any(restore_fence(path).exists() for path in paths.values()):
        raise RuntimeError('robot data restore is interrupted; run robot-data.py recover while the stack is stopped')
    return _verify_paths(paths, policy, required=required, thorough=thorough)


def require_settled(home, *, policy=None, domain=0, sim=False):
    """Require the opening snapshot to have no pending work across a release boundary."""
    home = Path(home)
    if _transaction(home).exists():
        raise RuntimeError('robot data restore is interrupted; run robot-data.py recover while the stack is stopped')
    path = store_paths(policy or load_policy(), home, domain, sim)['task_journal']
    if not path.is_file():
        return
    with closing(_read_database(path)) as database:
        columns = {column[1] for column in database.execute('PRAGMA table_info(tasks)')}
        if not columns and empty_journal(database):
            return
        tasks = database.execute("""SELECT id FROM tasks
            WHERE state NOT IN ('succeeded','canceled','failed') ORDER BY id LIMIT 20""").fetchall()
        if tasks:
            raise RuntimeError('settle nonterminal robot tasks before cutover: ' + ', '.join(row[0] for row in tasks))


def audit(home, *, policy=None, domain=0, sim=False):
    """Every path of each class whose permission bits exceed the class mode; nothing is changed."""
    policy = policy or load_policy()
    paths = store_paths(policy, home, domain, sim)
    findings = []
    for name, value in policy['classes'].items():
        targets = [paths[value['store']]] if value.get('store') else [Path(home) / item for item in value['locations']]
        allowed = int(value['mode'], 8)
        for target in targets:
            if not target.exists() or target.is_symlink():
                continue
            for path in [target] + (sorted(target.rglob('*')) if target.is_dir() else []):
                mode = path.lstat().st_mode & 0o777
                if mode & ~allowed:
                    findings.append({'class': name, 'path': str(path), 'mode': f'{mode:04o}', 'allowed': value['mode']})
    return findings
