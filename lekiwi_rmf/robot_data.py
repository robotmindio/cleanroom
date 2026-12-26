"""Robot-local data classes, backup, restore and post-restore verification (config/data_retention.yaml).

A backup holds the robot's journals and records (task journal, observation store with its evidence,
spatial memory, arm calibration) and manifests of the artifacts it runs. Restoring checks every file
against the backup manifest, keeps what it replaces, rebuilds SQLite indexes and reconciles each
observation record with its evidence bytes: a store whose records restored without matching images
recovers its history but is reported as visual evidence unverified, never as intact memory.
"""

import datetime
from contextlib import ExitStack, closing
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
from tempfile import NamedTemporaryFile

import yaml

from lekiwi_rmf.object_cameras import config_directory
from lekiwi_rmf.spatial_anchors import SCHEMA_VERSION as SPATIAL_VERSION, initialize_spatial
from lekiwi_rmf.task_journal import CAPABILITY_RESOURCES
from lekiwi_rmf.task_journal import SCHEMA as JOURNAL_SCHEMA
from lekiwi_rmf.task_journal import current_journal_id, empty_journal, initialize_journal, seal_journal_layout

SCHEMA = 'lekiwi.robot_data_backup/1'
CLASSES = ('transient_buffer', 'pinned_evidence', 'training_samples', 'model_artifacts')
KINDS = ('sqlite', 'file')
# Installed schemas the owners accept after offline restore.
SUPPORTED_VERSIONS = {
    'task_journal': (JOURNAL_SCHEMA,), 'observations': (0, 1), 'spatial_memory': (SPATIAL_VERSION,),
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


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _snapshot(source, target):
    """SQLite's online backup: consistent even while the owning node writes."""
    reader = sqlite3.connect(f'file:{source}?mode=ro', uri=True)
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


def backup(home, destination, *, domain=0, sim=False, policy=None, now=None):
    policy = policy or load_policy()
    home, destination = Path(home), Path(destination)
    destination.mkdir(mode=0o700, parents=True, exist_ok=False)
    files, absent = {}, []
    for name, source in store_paths(policy, home, domain, sim).items():
        if not source.is_file():
            absent.append(name)
            continue
        target = destination / f'{name}{source.suffix}'
        if policy['stores'][name]['kind'] == 'sqlite':
            _snapshot(source, target)
        else:
            shutil.copyfile(source, target)
        target.chmod(0o600)
        files[name] = {'file': target.name, 'source': str(source.relative_to(home)),
                       'size': target.stat().st_size, 'sha256': digest(target)}
    revision = home / '.ros/lekiwi/deployed-revision'
    manifest = {
        'schema': SCHEMA, 'created_at': (now or datetime.datetime.now(datetime.timezone.utc)).isoformat(),
        'domain': domain, 'sim': sim, 'deployed_revision': revision.read_text().strip() if revision.is_file() else None,
        'stores': files, 'absent': absent,
        'artifacts': {name: artifact_manifest(home / directory) for name, directory in policy['artifact_manifests'].items()}}
    target = destination / 'manifest.json'
    target.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
    target.chmod(0o600)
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
    for name, entry in manifest['stores'].items():
        if (not isinstance(entry, dict) or not isinstance(entry.get('file'), str)
                or not entry['file'] or Path(entry['file']).name != entry['file']
                or entry['file'] in ('.', '..') or type(entry.get('size')) is not int
                or entry['size'] < 0 or not isinstance(entry.get('sha256'), str)):
            raise ValueError(f'{name} has an invalid backup file entry')
        path = directory / Path(entry['file']).name
        _verify_backup_file(name, entry, path)
    return manifest


def _verify_backup_file(name, entry, path):
    if path.is_symlink() or not path.is_file() or path.stat().st_size != entry['size'] or digest(path) != entry['sha256']:
        raise ValueError(f'{name} in the backup is missing or corrupt')


def _upgrade_task_journal(database: sqlite3.Connection, version: int) -> None:
    # DEBT: docs/operations.md#versioned-contracts-and-compatibility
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


def _restore_lock(path, cleanup):
    """Keep the owner's lock until replacement and verification finish."""
    lock = Path(f'{path}.lock')
    lock.parent.mkdir(parents=True, exist_ok=True)
    stream = cleanup.enter_context(lock.open('a'))
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        raise RuntimeError(f'{path.name} is open by its node; stop the robot services before restoring') from error


def _prepare_spatial_snapshot(staging):
    """Preserve retained map identities and create only the new tables and indexes."""
    with closing(sqlite3.connect(staging)) as database:
        version = database.execute('PRAGMA user_version').fetchone()[0]
        if version not in (0, 1, 2, SPATIAL_VERSION):
            raise ValueError(f'unsupported spatial database version {version} in backup')
        if version < SPATIAL_VERSION:
            initialize_spatial(database)


def _prepare_observation_snapshot(staging):
    """Record the vocabulary on a verified, offline copy without changing capture identity."""
    with closing(sqlite3.connect(staging)) as database, database:
        if database.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='observations'"
        ).fetchone() is None:
            return
        unmarked = database.execute(
            """SELECT sequence, id, document FROM observations
               WHERE json_type(document, '$.vocabulary') IS NULL ORDER BY sequence"""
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
            marked = json.dumps(document, allow_nan=False, sort_keys=True)
            database.execute(
                'UPDATE observations SET document=?, bytes=bytes+? WHERE sequence=?',
                (marked, len(marked.encode()) - len(raw.encode()), sequence),
            )
        if database.execute(
            """SELECT 1 FROM observations WHERE
               CASE json_extract(document, '$.vocabulary')
                 WHEN 'closed' THEN json_type(document, '$.query') IS NULL
                                 OR json_type(document, '$.query') = 'null'
                 WHEN 'open' THEN json_type(document, '$.query') IS 'object'
                 ELSE 0
               END IS NOT TRUE LIMIT 1"""
        ).fetchone():
            raise ValueError('observation snapshot has an invalid vocabulary or query')


def restore(directory, home, *, policy=None, stamp=None):
    """Replace the stores from a verified backup; each replaced file is kept beside it, never deleted."""
    with ExitStack() as cleanup:
        policy = policy or load_policy()
        directory, home = Path(directory), Path(home)
        manifest = read_backup(directory)
        paths = store_paths(policy, home, manifest['domain'], manifest['sim'])
        if set(manifest['stores']) - set(paths):
            raise ValueError('the backup holds stores this policy does not know')
        stamp = stamp or datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        if not isinstance(stamp, str) or not stamp or Path(stamp).name != stamp or stamp in ('.', '..'):
            raise ValueError('restore stamp must be a filename component')
        for name in manifest['stores']:
            target = paths[name]
            if not target.resolve().is_relative_to(home.resolve()) or target.is_symlink():
                raise ValueError(f'{name} restore target escapes the robot home or is a symlink')
            if policy['stores'][name]['lock']:
                _restore_lock(target, cleanup)
            for suffix in ('', '-wal', '-shm'):
                if target.with_name(f'{target.name}.pre-restore-{stamp}{suffix}').exists():
                    raise ValueError(f'{name} pre-restore copy already exists')
        staged = {}
        for name, entry in manifest['stores'].items():
            target = paths[name]
            target.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(dir=target.parent, prefix=f'.{target.name}.restoring-', delete=False) as temporary:
                staging = Path(temporary.name)
            cleanup.callback(staging.unlink, missing_ok=True)
            shutil.copyfile(directory / Path(entry['file']).name, staging, follow_symlinks=False)
            staging.chmod(0o600)
            _verify_backup_file(name, entry, staging)
            if name == 'task_journal':
                _prepare_task_journal_snapshot(staging)
            elif name == 'observations':
                _prepare_observation_snapshot(staging)
            elif name == 'spatial_memory':
                _prepare_spatial_snapshot(staging)
            staged[name] = staging
        kept = {}
        for name, staging in staged.items():
            target = paths[name]
            if target.exists():
                previous = target.with_name(f'{target.name}.pre-restore-{stamp}')
                os.link(target, previous)
                # Old WAL belongs to the preserved database, never to the restored snapshot.
                if policy['stores'][name]['kind'] == 'sqlite':
                    for suffix in ('-wal', '-shm'):
                        sidecar = Path(f'{target}{suffix}')
                        if sidecar.exists():
                            os.link(sidecar, Path(f'{previous}{suffix}'))
                            sidecar.unlink()
                kept[name] = str(previous)
            os.replace(staging, target)
        return {'restored': sorted(manifest['stores']), 'kept': kept, 'absent': manifest['absent'],
                'verification': verify(home, policy=policy, domain=manifest['domain'], sim=manifest['sim'])}


def _evidence(database):
    counts = {'records': 0, 'matched': 0, 'mismatched': 0}
    if database.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='observations'").fetchone() is None:
        return counts  # created by the owner on first open
    for document, evidence in database.execute('SELECT document, evidence FROM observations'):
        counts['records'] += 1
        try:
            expected = json.loads(document)['evidence']['sha256']
        except (KeyError, TypeError, ValueError):
            expected = None
        matched = isinstance(evidence, bytes) and hashlib.sha256(evidence).hexdigest() == expected
        counts['matched' if matched else 'mismatched'] += 1
    return counts


def verify(home, *, policy=None, domain=0, sim=False):
    """Integrity, schema version and rebuilt indexes per store, and records reconciled with evidence."""
    policy = policy or load_policy()
    report, healthy = {}, True
    for name, path in store_paths(policy, home, domain, sim).items():
        if not path.is_file():
            report[name] = {'present': False}
            continue
        entry = {'present': True}
        if policy['stores'][name]['kind'] == 'sqlite':
            database = sqlite3.connect(path)
            try:
                entry['integrity'] = database.execute('PRAGMA integrity_check').fetchone()[0]
                entry['schema_version'] = database.execute('PRAGMA user_version').fetchone()[0]
                if name in SUPPORTED_VERSIONS and entry['schema_version'] not in SUPPORTED_VERSIONS[name]:
                    entry['indexes_rebuilt'] = False
                else:
                    if name == 'task_journal':
                        current_journal_id(database)
                    database.execute('REINDEX')
                    entry['indexes_rebuilt'] = True
                if name == 'observations':
                    entry['evidence'] = _evidence(database)
            except (sqlite3.DatabaseError, RuntimeError) as error:
                entry['integrity'] = f'unreadable: {error}'
            finally:
                database.close()
            supported = SUPPORTED_VERSIONS.get(name)
            entry['schema_supported'] = supported is None or entry.get('schema_version') in supported
            healthy &= entry['integrity'] == 'ok' and entry['schema_supported']
        report[name] = entry
    observations = report.get('observations', {})
    counts = observations.get('evidence')
    report['visual_evidence'] = ('verified' if counts and counts['records'] and not counts['mismatched']
                                 else 'empty' if counts and not counts['records'] else 'unverified')
    report['healthy'] = bool(healthy)
    return report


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
