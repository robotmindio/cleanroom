"""Robot-local data classes, and backup, restore and index rebuild reconciling records with evidence (T-32)."""

import json
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
import sqlite3
import subprocess
import sys

import pytest
import yaml

from lekiwi_rmf import robot_data
from lekiwi_rmf.arm_trajectory import ARM_JOINTS
from lekiwi_rmf.object_cameras import config_directory
from lekiwi_rmf.object_observations import ObservationStore, observation
from lekiwi_rmf.robot_data import CLASSES, SUPPORTED_VERSIONS, audit, backup, load_policy, read_backup, restore, store_paths, verify
from lekiwi_rmf.spatial_anchors import SpatialStore, Transform
from lekiwi_rmf.task_journal import TaskJournal
from test_object_observations import MODEL_SHA256, PROFILE, QUALITY, capture

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/robot-data.py'


def populated(home, domain=0, sim=False):
    """The real owners write their own stores, as on the robot."""
    simulation = '_sim' if sim else ''
    paths = {
        'task_journal': home / f'.ros/lekiwi_tasks{f"_{domain}" if domain else ""}{simulation}.sqlite3',
        'observations': home / f'.ros/lekiwi/observations_{domain}{simulation}.sqlite3',
        'spatial_memory': home / f'.ros/lekiwi/spatial_{domain}{simulation}.sqlite3',
        'arm_calibration': home / '.ros/lekiwi_arm_calibration.json',
    }
    journal = TaskJournal(paths['task_journal'])
    journal.admit('task-1', 'explore', '{}', b'\x01' * 16)
    journal.close()
    store = ObservationStore(paths['observations'])
    documents = []
    for stamp in (1, 2):
        document, jpeg = observation(*capture(stamp=stamp), MODEL_SHA256, 'front', profile=PROFILE, quality_limits=QUALITY)
        store.put(document, jpeg)
        documents.append(document)
    store.close()
    SpatialStore(paths['spatial_memory'], site_ref='home', observer_ref='lekiwi').close()
    paths['arm_calibration'].write_text(json.dumps({'zero_positions': dict.fromkeys(ARM_JOINTS, 0),
                                                    'directions': dict.fromkeys(ARM_JOINTS, 1)}))
    models = home / '.ros/lekiwi/models/yolox'
    models.mkdir(parents=True)
    (models / 'weights.onnx').write_bytes(b'weights')
    return paths, documents


def test_tracked_policy_defines_every_class_from_its_enforcing_parameters():
    policy = load_policy()
    assert tuple(policy['classes']) == CLASSES
    observations = yaml.safe_load((config_directory() / 'object_perception.yaml').read_text())
    retention = observations['object_observations']['ros__parameters']['retention_sec']
    assert policy['classes']['transient_buffer']['retention_sec'] == retention
    assert policy['classes']['pinned_evidence']['retention_sec'] == retention
    # Nothing expires training samples or a referenced model behind its operator's back.
    assert policy['classes']['training_samples']['retention_sec'] is None
    assert policy['classes']['model_artifacts']['retention_sec'] is None
    assert all(not int(value['mode'], 8) & 0o002 for value in policy['classes'].values())
    assert all(policy['classes'][name]['mode'] in ('0600', '0700') for name in CLASSES[:3])


@pytest.mark.parametrize('change', [
    lambda d: d['classes'].pop('training_samples'),
    lambda d: d['classes']['transient_buffer'].update(mode='0644'),
    lambda d: d['classes']['transient_buffer'].update(store='nowhere'),
    lambda d: d['classes']['transient_buffer'].update(retention={'file': 'object_perception.yaml',
                                                                  'node': 'object_observations', 'parameter': 'none'}),
    lambda d: d['classes']['model_artifacts'].update(locations=['/etc']),
    lambda d: d['stores']['task_journal'].update(path='../outside.sqlite3'),
    lambda d: d['stores']['task_journal'].update(kind='tar')])
def test_malformed_policies_are_rejected(tmp_path, change):
    document = yaml.safe_load((config_directory() / 'data_retention.yaml').read_text())
    change(document)
    path = tmp_path / 'policy.yaml'
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError):
        load_policy(path)


@pytest.mark.parametrize('domain, sim', [(0, False), (0, True), (5, False), (5, True)])
def test_backup_restore_round_trip_rebuilds_indexes_and_reconciles_evidence(tmp_path, domain, sim):
    home, target = tmp_path / 'robot', tmp_path / 'replacement'
    paths, documents = populated(home, domain, sim)
    with closing(TaskJournal(paths['task_journal'])) as journal:
        receipt = journal.request_cancel('task-1', reason=2, requester='fixture')
        journal.update('task-1', 'canceled', 'confirmed stop', {'stopped': True})
        original_task = dict(journal.row('task-1'))
        original_events = journal.events_since(0)
    manifest = backup(home, tmp_path / 'backup', domain=domain, sim=sim)
    assert set(manifest['stores']) == {'task_journal', 'observations', 'spatial_memory', 'arm_calibration'}
    assert manifest['absent'] == [] and manifest['artifacts']['models']['yolox/weights.onnx']['size'] == 7
    assert not any(path.suffix == '.onnx' for path in (tmp_path / 'backup').iterdir())  # weights by digest only
    assert all((tmp_path / 'backup' / entry['file']).stat().st_mode & 0o777 == 0o600
               for entry in manifest['stores'].values())

    result = restore(tmp_path / 'backup', target)
    assert result['restored'] == ['arm_calibration', 'observations', 'spatial_memory', 'task_journal'] and not result['kept']
    report = result['verification']
    assert report['healthy'] and report['visual_evidence'] == 'verified'
    assert report['observations']['evidence'] == {'records': 2, 'matched': 2, 'mismatched': 0}
    assert all(report[name]['integrity'] == 'ok' and report[name]['indexes_rebuilt']
               for name in ('task_journal', 'observations', 'spatial_memory'))
    # The owners reopen what was restored, with the same records and identities.
    restored = store_paths(load_policy(), target, domain, sim)
    with closing(TaskJournal(restored['task_journal'])) as journal:
        assert dict(journal.row('task-1')) == original_task
        assert journal.events_since(0) == original_events
        assert journal.request_cancel('task-1') == receipt
    store = ObservationStore(restored['observations'])
    try:
        ids = {item['id'] for item in store.query('{"limit": 10}')['observations']}
        assert ids == {document['id'] for document in documents}
        assert store.evidence(documents[0]['id'])
    finally:
        store.close()


@pytest.mark.parametrize('provable', [True, False])
def test_restore_marks_closed_observations_without_rewriting_the_source(tmp_path, provable):
    home, target = tmp_path / 'robot', tmp_path / 'replacement'
    paths, documents = populated(home)
    original = documents[0]
    unmarked = original.copy()
    del unmarked['vocabulary']
    if not provable:
        unmarked['profile'] = {**unmarked['profile'], 'revision': '0' * 64}
    raw = json.dumps(unmarked, sort_keys=True)
    with closing(sqlite3.connect(paths['observations'])) as database, database:
        before = database.execute(
            'SELECT sequence, id, stored_at, evidence FROM observations WHERE id=?',
            (original['id'],),
        ).fetchone()
        epoch = database.execute('SELECT epoch FROM metadata').fetchone()
        database.execute(
            'UPDATE observations SET document=?, bytes=? WHERE id=?',
            (raw, len(raw.encode()) + len(before[3]), original['id']),
        )
    snapshot = tmp_path / 'backup'
    backup(home, snapshot)
    restored = store_paths(load_policy(), target)
    if not provable:
        with pytest.raises(ValueError, match='lacks a provable vocabulary marker'):
            restore(snapshot, target)
        assert not any(path.exists() for path in restored.values())
        return

    result = restore(snapshot, target)
    assert result['verification']['visual_evidence'] == 'verified'
    with closing(sqlite3.connect(restored['observations'])) as database:
        sequence, identity, stored_at, evidence, document, size = database.execute(
            'SELECT sequence, id, stored_at, evidence, document, bytes FROM observations WHERE id=?',
            (original['id'],),
        ).fetchone()
        assert (sequence, identity, stored_at, evidence) == before
        assert json.loads(document) == original
        assert size == len(document.encode()) + len(evidence)
        assert database.execute('SELECT epoch FROM metadata').fetchone() != epoch
    with closing(sqlite3.connect(snapshot / 'observations.sqlite3')) as database:
        assert database.execute('SELECT document FROM observations WHERE id=?',
                                (original['id'],)).fetchone() == (raw,)


@pytest.mark.parametrize('opening_version', [2, 4])
def test_restore_prepares_the_current_spatial_layout(tmp_path, opening_version):
    home, target = tmp_path / 'robot', tmp_path / 'replacement'
    path = store_paths(load_policy(), home)['spatial_memory']
    store_options = {'site_ref': 'home', 'observer_ref': 'lekiwi'}
    with closing(SpatialStore(path, **store_options)) as store:
        store.start_session(now=1.0)
        poses = {'test:1': Transform((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
                 'test:2': Transform((2.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0))}
        revision = store.ingest(poses, created_at=2.0)
        latest = store.ingest({'test:2': poses['test:2']}, created_at=3.0)
    with closing(sqlite3.connect(path)) as database, database:
        if opening_version == 2:
            database.execute('DROP TABLE object_metric_evidence')
        database.execute('ALTER TABLE revisions DROP COLUMN anchor_refs')
        database.execute(f'PRAGMA user_version={opening_version}')
    with pytest.raises(ValueError, match='prepare it through robot-data.py restore'):
        SpatialStore(path, **store_options)
    assert not verify(home)['healthy']

    snapshot = tmp_path / 'backup'
    backup(home, snapshot)
    assert restore(snapshot, target)['verification']['healthy']
    restored = store_paths(load_policy(), target)['spatial_memory']
    with closing(SpatialStore(restored, **store_options)) as store:
        assert store.latest() == latest
        assert store.connection.execute('SELECT * FROM object_metric_evidence').fetchall() == []
        assert store.nearest_anchor(revision, (1.0, 2.0, 3.0))[0] == 'test:1'
        assert store.nearest_anchor(latest, (1.0, 2.0, 3.0))[0] == 'test:2'

    with closing(sqlite3.connect(snapshot / 'spatial_memory.sqlite3')) as database:
        assert database.execute('PRAGMA user_version').fetchone() == (opening_version,)


@pytest.mark.parametrize('evidence', [b'\x00', 'not a binary image', 42])
def test_records_without_matching_media_restore_history_but_not_visual_memory(tmp_path, evidence):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    database = sqlite3.connect(paths['observations'])
    with database:
        database.execute('UPDATE observations SET evidence=? WHERE sequence=1', (evidence,))
    database.close()
    report = verify(home)
    assert report['healthy'] and report['observations']['evidence']['mismatched'] == 1
    assert report['visual_evidence'] == 'unverified'


def test_restore_keeps_replaced_files_and_refuses_corrupt_backups_or_running_nodes(tmp_path):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    backup(home, tmp_path / 'backup')
    result = restore(tmp_path / 'backup', home, stamp='20261019T000000Z')
    assert set(result['kept']) == set(result['restored'])
    assert (paths['task_journal'].parent / 'lekiwi_tasks.sqlite3.pre-restore-20261019T000000Z').is_file()
    journal = TaskJournal(paths['task_journal'])  # a running gateway holds the journal lock
    try:
        with pytest.raises(RuntimeError, match='open by its node'):
            restore(tmp_path / 'backup', home)
    finally:
        journal.close()
    manifest = json.loads((tmp_path / 'backup/manifest.json').read_text())
    (tmp_path / 'backup' / manifest['stores']['observations']['file']).write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='missing or corrupt'):
        read_backup(tmp_path / 'backup')


@pytest.mark.parametrize('version,error,message', (
    (5, RuntimeError, 'incomplete task journal'),
    (3, ValueError, 'unreadable task journal in backup'),
))
def test_restore_refuses_incomplete_journals_before_replacement(tmp_path, version, error, message):
    policy = load_policy()
    source, target, archive = tmp_path / 'source', tmp_path / 'target', tmp_path / 'backup'
    source_path = store_paths(policy, source, 0, False)['task_journal']
    target_path = store_paths(policy, target, 0, False)['task_journal']
    TaskJournal(source_path).close()
    with sqlite3.connect(source_path) as database:
        if version == 5:
            database.execute('DELETE FROM meta')
        else:
            database.execute('DROP TABLE tasks')
            database.execute(f'PRAGMA user_version={version}')
    backup(source, archive, policy=policy)

    journal = TaskJournal(target_path)
    journal.admit('live', 'explore', '{}', bytes(16), resources=('base',))
    journal.close()
    contents = target_path.read_bytes()
    with pytest.raises(error, match=message):
        restore(archive, target, policy=policy)
    assert target_path.read_bytes() == contents
    assert not verify(source, policy=policy)['healthy']


def test_restore_refuses_a_changed_snapshot_before_replacing_other_stores(tmp_path, monkeypatch):
    policy = load_policy()
    source, target, archive = tmp_path / 'source', tmp_path / 'target', tmp_path / 'backup'
    for home, calibration in ((source, '{"arm": {"fixture": "source"}}'),
                              (target, '{"arm": {"fixture": "target"}}')):
        paths = store_paths(policy, home)
        TaskJournal(paths['task_journal']).close()
        paths['arm_calibration'].write_text(calibration)
    manifest = backup(source, archive, policy=policy)
    snapshot = archive / manifest['stores']['task_journal']['file']
    installed = store_paths(policy, target)
    before = {name: installed[name].read_bytes() for name in manifest['stores']}
    copyfile = robot_data.shutil.copyfile

    def change_source_before_copy(source_path, destination, **kwargs):
        if source_path == snapshot:
            with sqlite3.connect(source_path) as database:
                database.execute('DELETE FROM meta')
        return copyfile(source_path, destination, **kwargs)

    monkeypatch.setattr(robot_data.shutil, 'copyfile', change_source_before_copy)
    with pytest.raises(ValueError, match='task_journal in the backup is missing or corrupt'):
        restore(archive, target, policy=policy)
    assert {name: installed[name].read_bytes() for name in before} == before


def test_audit_reports_class_data_beyond_its_mode(tmp_path):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    assert audit(home) == []
    paths['observations'].chmod(0o644)
    episodes = home / '.ros/lekiwi/episodes/one'
    episodes.mkdir(parents=True)
    episodes.chmod(0o755)
    findings = {(item['class'], item['path']) for item in audit(home)}
    assert ('transient_buffer', str(paths['observations'])) in findings
    assert ('pinned_evidence', str(paths['observations'])) in findings
    assert ('training_samples', str(episodes)) in findings


def test_restore_preserves_the_original_copy_when_stamp_is_reused(tmp_path):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    backup(home, tmp_path / 'backup')
    restore(tmp_path / 'backup', home, stamp='same')
    preserved = paths['arm_calibration'].with_name(paths['arm_calibration'].name + '.pre-restore-same')
    before = preserved.read_bytes()
    paths['arm_calibration'].write_text('new calibration')
    with pytest.raises(ValueError, match='already exists'):
        restore(tmp_path / 'backup', home, stamp='same')
    assert preserved.read_bytes() == before
    assert paths['arm_calibration'].read_text() == 'new calibration'


def test_restore_holds_owner_locks_through_verification(tmp_path, monkeypatch):
    from lekiwi_rmf import robot_data
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    backup(home, tmp_path / 'backup')
    original = robot_data._verify_paths
    checks = []

    def check(*args, **kwargs):
        with pytest.raises(BlockingIOError):
            TaskJournal(paths['task_journal'])
        checks.append(True)
        return original(*args, **kwargs)

    monkeypatch.setattr(robot_data, '_verify_paths', check)
    assert restore(tmp_path / 'backup', home)['verification']['healthy']
    assert checks
    TaskJournal(paths['task_journal']).close()


def test_restore_keeps_crash_wal_with_old_database_not_restored_database(tmp_path):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    backup(home, tmp_path / 'backup')
    path = paths['task_journal']
    subprocess.run([sys.executable, '-c', '''
import os, sqlite3, sys
db = sqlite3.connect(sys.argv[1])
db.execute('PRAGMA journal_mode=WAL')
db.execute('CREATE TABLE crash_canary(value)')
db.execute('INSERT INTO crash_canary VALUES (42)')
db.commit()
os._exit(0)
''', str(path)], check=True)
    assert Path(f'{path}-wal').is_file()
    result = restore(tmp_path / 'backup', home)
    with sqlite3.connect(path) as db:
        assert not db.execute("SELECT 1 FROM sqlite_master WHERE name='crash_canary'").fetchall()
    with sqlite3.connect(result['kept']['task_journal']) as db:
        assert db.execute('SELECT value FROM crash_canary').fetchone() == (42,)


@pytest.mark.parametrize('change', [
    lambda d: d.update(domain='../escape'),
    lambda d: d.update(sim='false'),
    lambda d: d['stores']['observations'].update(file='../observations.sqlite3'),
    lambda d: d['stores']['observations'].update(size=True),
])
def test_restore_rejects_malformed_manifests_before_replacing_data(tmp_path, change):
    home = tmp_path / 'robot'
    paths, _ = populated(home)
    directory = tmp_path / 'backup'
    manifest = backup(home, directory)
    change(manifest)
    (directory / 'manifest.json').write_text(json.dumps(manifest))
    before = paths['task_journal'].read_bytes()
    with pytest.raises(ValueError):
        restore(directory, home)
    assert paths['task_journal'].read_bytes() == before


def test_cli_backs_up_and_verifies_a_home(tmp_path):
    home = tmp_path / 'robot'
    populated(home, domain=5)

    def run(*args):
        return subprocess.run([sys.executable, str(SCRIPT), *args, '--home', str(home), '--domain', '5'],
                              capture_output=True, text=True, check=False)
    assert run('backup', str(tmp_path / 'backup')).returncode == 0
    verified = run('verify')
    assert verified.returncode == 0 and json.loads(verified.stdout)['visual_evidence'] == 'verified'
    assert run('restore').returncode == 2  # restore needs the backup directory


@pytest.mark.parametrize('name, owner', [('task_journal', TaskJournal), ('observations', ObservationStore)])
def test_restored_schema_versions_are_judged_as_their_owner_would(tmp_path, name, owner):
    """T-61: verify and open the current owner schema and refuse a future version."""
    home = tmp_path / 'robot'
    path = store_paths(load_policy(), home)[name]
    path.parent.mkdir(parents=True)
    newest = max(SUPPORTED_VERSIONS[name])
    for version, supported in ((newest, True), (newest + 1, False)):
        path.unlink(missing_ok=True)
        owner(path).close()
        database = sqlite3.connect(path)
        database.execute(f'PRAGMA user_version={version}')
        database.close()
        report = verify(home, required=(name,))
        assert report[name]['schema_supported'] is supported and report['healthy'] is supported
        if supported:
            owner(path).close()
        else:
            with pytest.raises((RuntimeError, ValueError), match='unsupported'):
                owner(path)


def test_verify_rejects_missing_stores_layout_and_unreadable_observation_queries(tmp_path):
    assert not verify(tmp_path / 'empty')['healthy']
    paths, _ = populated(tmp_path)
    with closing(sqlite3.connect(paths['spatial_memory'])) as database, database:
        database.execute('DROP TABLE poses')
    with closing(sqlite3.connect(paths['observations'])) as database, database:
        database.execute("""UPDATE observations SET document=json_set(document, '$.vocabulary',
                         'open', '$.query', json('{}'))""")
    report = verify(tmp_path)
    assert not report['healthy']
    assert 'required columns, tables or indexes' in report['spatial_memory']['integrity']
    assert 'invalid document' in report['observations']['integrity']
    assert report['visual_evidence'] == 'unverified'
    backup(tmp_path, tmp_path / 'backup')
    with pytest.raises(ValueError, match='backup stores failed verification'):
        restore(tmp_path / 'backup', tmp_path / 'target')


@pytest.mark.parametrize('owner,name', [(TaskJournal, 'task_journal'), (ObservationStore, 'observations'),
                                       (SpatialStore, 'spatial_memory')])
def test_backup_acquires_every_writer_lock_before_snapshotting(tmp_path, owner, name):
    paths, _ = populated(tmp_path)
    options = {'site_ref': 'home', 'observer_ref': 'lekiwi'} if owner is SpatialStore else {}
    with closing(owner(paths[name], **options)):
        with pytest.raises(RuntimeError, match='open by its node'):
            backup(tmp_path, tmp_path / 'backup')
        assert not (tmp_path / 'backup').exists()


def test_restore_rejects_an_observation_snapshot_behind_its_spatial_cursor(tmp_path):
    paths, _ = populated(tmp_path)
    with closing(sqlite3.connect(paths['observations'])) as database:
        epoch = database.execute('SELECT epoch FROM metadata').fetchone()[0]
    with closing(sqlite3.connect(paths['spatial_memory'])) as database, database:
        database.execute('INSERT INTO object_cursor VALUES (?,?,?)', (epoch, 3, 0))
    archive = tmp_path / 'backup'
    backup(tmp_path, archive)
    with pytest.raises(ValueError, match='cursor is ahead'):
        restore(archive, tmp_path / 'target')


def test_restoring_an_older_snapshot_rotates_public_and_spatial_cursors(tmp_path):
    paths, _ = populated(tmp_path)
    with closing(ObservationStore(paths['observations'])) as observations:
        before = observations.epoch
    with closing(sqlite3.connect(paths['spatial_memory'])) as database, database:
        database.execute('INSERT INTO object_cursor VALUES (?,?,?)', (before, 2, 0))
    archive = tmp_path / 'backup'
    backup(tmp_path, archive)
    with closing(ObservationStore(paths['observations'])) as observations:
        document, jpeg = observation(*capture(stamp=3), MODEL_SHA256, 'front', profile=PROFILE, quality_limits=QUALITY)
        assert observations.put(document, jpeg) == 3
    restore(archive, tmp_path)
    with closing(ObservationStore(paths['observations'])) as observations:
        assert observations.epoch != before
        with pytest.raises(ValueError, match='epoch changed'):
            observations.query(json.dumps({'epoch': before, 'after_sequence': 3}))
        epoch = observations.epoch
    with closing(sqlite3.connect(paths['spatial_memory'])) as database:
        assert database.execute('SELECT epoch, sequence FROM object_cursor').fetchone() == (epoch, 2)


def test_a_failed_replacement_recovers_the_entire_generation(tmp_path, monkeypatch):
    paths, _ = populated(tmp_path)
    archive = tmp_path / 'backup'
    backup(tmp_path, archive)
    paths['arm_calibration'].write_text('{"arm": {"fixture": "after-backup"}}')
    before = {name: path.read_bytes() for name, path in paths.items()}
    replace = robot_data.os.replace

    def interrupt(source, target):
        if target == paths['observations'] and '.restoring-' in str(source):
            raise OSError('interrupted replacement')
        return replace(source, target)

    monkeypatch.setattr(robot_data.os, 'replace', interrupt)
    with pytest.raises(OSError, match='interrupted replacement'):
        restore(archive, tmp_path)
    assert {name: path.read_bytes() for name, path in paths.items()} == before
    assert not robot_data.recover(tmp_path)['recovered']


def test_interrupted_recovery_fences_owners_until_the_old_generation_is_recovered(tmp_path, monkeypatch):
    paths, _ = populated(tmp_path)
    archive = tmp_path / 'backup'
    backup(tmp_path, archive)
    stamp = 'interrupted'
    original = paths['arm_calibration'].read_text()
    paths['arm_calibration'].write_text(f'{original}\n')
    replace = robot_data.os.replace

    def interrupt(source, target):
        if ((target == paths['observations'] and '.restoring-' in str(source))
                or '.recovering' in str(source)):
            raise OSError('process stopped during activation')
        return replace(source, target)

    with monkeypatch.context() as scoped:
        scoped.setattr(robot_data.os, 'replace', interrupt)
        with pytest.raises(OSError, match='process stopped during activation'):
            restore(archive, tmp_path, stamp=stamp)
    assert paths['arm_calibration'].read_text() == original
    with pytest.raises(RuntimeError, match='interrupted restore'):
        ObservationStore(paths['observations'])
    with pytest.raises(RuntimeError, match='interrupted restore'):
        SpatialStore(paths['spatial_memory'], site_ref='home', observer_ref='lekiwi')
    assert robot_data.recover(tmp_path) == {'recovered': True, 'activated': False}
    assert paths['arm_calibration'].read_text() == f'{original}\n'
    ObservationStore(paths['observations']).close()


def test_opening_data_for_an_exact_release_requires_its_qualified_reader(tmp_path, monkeypatch):
    paths, _ = populated(tmp_path)
    with pytest.raises(RuntimeError, match='settle nonterminal robot tasks'):
        robot_data.require_settled(tmp_path)
    with closing(TaskJournal(paths['task_journal'])) as journal:
        journal.update('task-1', 'canceled', 'confirmed stop', {'stopped': True})
    robot_data.require_settled(tmp_path)
    archive = tmp_path / 'backup'
    release = 'b' * 40
    backup(tmp_path, archive, revision=release)
    sealed = tmp_path / 'sealed'
    sealed.mkdir()
    with pytest.raises(ValueError, match='does not belong'):
        restore(archive, tmp_path, release='a' * 40, release_path=sealed)
    before = paths['task_journal'].read_bytes()
    checked = []

    def qualify(staged, path, revision):
        assert path == sealed and revision == release
        assert set(staged) == set(paths)
        checked.append(True)
        if len(checked) == 1:
            raise ValueError('opening reader refused')

    monkeypatch.setattr(robot_data, '_qualify_rollback', qualify)
    with pytest.raises(ValueError, match='opening reader refused'):
        restore(archive, tmp_path, release=release, release_path=sealed)
    assert paths['task_journal'].read_bytes() == before
    assert restore(archive, tmp_path, release=release, release_path=sealed)['verification']['healthy']


def test_rehearsal_retains_distinct_generations_within_one_clock_second(tmp_path, monkeypatch):
    paths, _ = populated(tmp_path)
    with closing(TaskJournal(paths['task_journal'])) as journal:
        journal.update('task-1', 'canceled', 'confirmed stop')
    revision = 'b' * 40
    archive = tmp_path / 'backup'
    backup(tmp_path, archive, revision=revision)
    before = (archive / 'manifest.json').read_bytes()
    sealed = tmp_path / 'sealed'
    sealed.mkdir()

    class FixedClock(datetime):
        @classmethod
        def now(cls, tz=None):
            return datetime(2026, 12, 26, tzinfo=timezone.utc).astimezone(tz)

    checked = []

    def qualify(staged, path, original):
        assert set(staged) == set(paths)
        checked.append((path, original))

    monkeypatch.setattr(robot_data.datetime, 'datetime', FixedClock)
    monkeypatch.setattr(robot_data, '_qualify_rollback', qualify)
    result = robot_data.rehearse(archive, sealed, revision)
    assert all(result[stage]['healthy'] for stage in ('opening', 'candidate', 'rollback'))
    assert checked == [(sealed, revision), (sealed, revision)]
    assert (archive / 'manifest.json').read_bytes() == before
