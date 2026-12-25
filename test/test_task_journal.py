"""Recovery distinguishes proven-unsent work from uncertain action delivery."""

import json
from pathlib import Path
import sqlite3

import pytest

from lekiwi_rmf.robot_data import backup, load_policy, read_backup, restore, verify
from lekiwi_rmf.task_journal import REFUSALS, Refused, TaskJournal

SCHEMA_5_COLUMNS = ('owner', 'generation', 'reconciled_generation', 'resources', 'api_schema', 'digest',
                    'cancel_receipt', 'checkpoint', 'compensation', 'compensates')


def test_dispatch_proof_survives_restart(tmp_path):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('unsent', 'explore', '{}', bytes(16))
    journal.admit('attempted', 'explore', '{}', bytes(range(16)))
    journal.mark_dispatched('attempted')
    events = journal.events_since(0)
    journal.close()
    contents = path.read_bytes()
    recovered = TaskJournal(path)
    try:
        assert not recovered.row('unsent')['dispatched']
        assert recovered.row('attempted')['dispatched']
        assert recovered.events_since(0) == events
    finally:
        recovered.close()
    assert path.read_bytes() == contents


@pytest.mark.parametrize('damage', (
    "DELETE FROM meta WHERE key='journal_id'", 'DROP TABLE events', 'DROP TABLE tasks',
    'DROP INDEX events_task', 'DROP INDEX tasks_goal_id', 'DROP INDEX tasks_active',
    'ALTER TABLE tasks DROP COLUMN generation', 'ALTER TABLE events DROP COLUMN data',
    'ALTER TABLE meta DROP COLUMN value',
))
def test_current_journal_refuses_incomplete_restore_without_repair(tmp_path, damage):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('live', 'explore', '{}', bytes(16), resources=('base',))
    journal.mark_dispatched('live')
    journal.close()
    with sqlite3.connect(path) as database:
        database.execute(damage)
    contents = path.read_bytes()
    with pytest.raises(RuntimeError, match='incomplete task journal'):
        TaskJournal(path).close()
    assert path.read_bytes() == contents


def open_restored_journal(path):
    policy = load_policy()
    policy['stores']['task_journal']['path'] = path.name
    before = path.read_bytes()
    with pytest.raises(RuntimeError, match='prepare it through robot-data.py restore'):
        TaskJournal(path)
    assert not verify(path.parent, policy=policy)['task_journal']['schema_supported']
    assert path.read_bytes() == before

    archive = path.parent / 'backup'
    manifest = backup(path.parent, archive, policy=policy)
    result = restore(archive, path.parent, policy=policy)
    assert result['verification']['healthy']
    assert Path(result['kept']['task_journal']).read_bytes() == before
    assert read_backup(archive) == manifest
    return TaskJournal(path)


@pytest.mark.parametrize('version', (0, 1))
def test_migration_never_replays_old_rows(tmp_path, version):
    path = tmp_path / 'tasks.db'
    with sqlite3.connect(path) as database:
        database.execute('''CREATE TABLE tasks (
            id TEXT PRIMARY KEY, capability TEXT, parameters TEXT, goal_id BLOB,
            state TEXT, detail TEXT, result TEXT DEFAULT '{}', cancel_requested INTEGER DEFAULT 0)''')
        database.execute("INSERT INTO tasks (id,state) VALUES ('old','starting')")
        database.execute(f'PRAGMA user_version={version}')
    journal = open_restored_journal(path)
    assert journal.row('old')['dispatched']
    journal.close()
    reopened = TaskJournal(path)
    assert reopened.row('old')['dispatched']
    reopened.close()


def test_terminal_result_is_immutable_and_deadline_reason_survives_cancel(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'navigate', '{}', bytes(16))
        journal.request_cancel('task', reason=2)
        journal.request_cancel('task')
        assert journal.row('task')['cancel_requested'] == 2
        assert journal.update('task', 'failed', 'deadline reached', {'error': 1})
        assert not journal.update('task', 'unknown', 'late transport error')
        assert journal.row('task')['state'] == 'failed'
        assert journal.row('task')['result'] == '{"error": 1}'
    finally:
        journal.close()


def test_rejected_journal_version_releases_lock(tmp_path):
    path = tmp_path / 'tasks.db'
    with sqlite3.connect(path) as database:
        database.execute('PRAGMA user_version=99')
    with pytest.raises(RuntimeError, match='unsupported'):
        TaskJournal(path)
    with sqlite3.connect(path) as database:
        database.execute('PRAGMA user_version=0')
    journal = TaskJournal(path)
    journal.close()


def test_navigation_resume_requires_terminal_proof_and_preserves_budget(tmp_path):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('task', 'navigate', '{"x":1,"y":2}', bytes(16))
    journal.mark_dispatched('task', 'original-server')
    journal.navigation_budget('task', 123.4)
    with pytest.raises(RuntimeError, match='confirmed termination'):
        journal.resume_navigation('task', bytes(range(16)))
    journal.navigation_stopped('task')
    journal.close()
    journal = TaskJournal(path)
    try:
        assert journal.row('task')['server_id'] == 'original-server'
        journal.resume_navigation('task', bytes(range(16)))
        row = journal.row('task')
        assert row['remaining_sec'] == 123.4
        assert row['goal_id'] == bytes(range(16))
        assert not row['dispatched'] and not row['navigation_stopped'] and not row['pause_requested']
        journal.navigation_stopped('task')
        journal.request_cancel('task')
        with pytest.raises(RuntimeError, match='confirmed termination'):
            journal.resume_navigation('task', bytes(16))
    finally:
        journal.close()


def test_version_two_migration_preserves_unsent_rows(tmp_path):
    path = tmp_path / 'tasks.db'
    with sqlite3.connect(path) as database:
        database.execute('''CREATE TABLE tasks (
            id TEXT PRIMARY KEY, capability TEXT, parameters TEXT, goal_id BLOB,
            state TEXT, detail TEXT, result TEXT DEFAULT '{}', cancel_requested INTEGER DEFAULT 0,
            dispatched INTEGER NOT NULL DEFAULT 1)''')
        database.execute("INSERT INTO tasks (id,state,dispatched) VALUES ('old','starting',0)")
        database.execute('PRAGMA user_version=2')
    journal = open_restored_journal(path)
    try:
        row = journal.row('old')
        assert not row['dispatched'] and not row['navigation_stopped'] and not row['pause_requested']
        assert row['server_id'] == '' and row['remaining_sec'] is None
    finally:
        journal.close()


def test_pause_intent_survives_restart_and_clears_only_when_resuming(tmp_path):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('task', 'navigate', '{}', bytes(16))
    journal.mark_dispatched('task', 'server')
    journal.request_navigation_pause('task')
    journal.close()
    journal = TaskJournal(path)
    try:
        assert journal.row('task')['pause_requested']
        assert not journal.row('task')['navigation_stopped']
        with pytest.raises(RuntimeError, match='confirmed termination'):
            journal.resume_navigation('task', bytes(range(16)))
        journal.navigation_stopped('task')
        journal.resume_navigation('task', bytes(range(16)))
        assert not journal.row('task')['pause_requested']
    finally:
        journal.close()


def test_version_three_migration_recovers_explicit_pending_pause(tmp_path):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('task', 'navigate', '{}', bytes(16))
    journal.mark_dispatched('task', 'server')
    journal.navigation_budget('task', 123.4)
    journal.update('task', 'paused', 'paused: StopZone')
    journal.close()
    with sqlite3.connect(path) as database:
        for column in ('pause_requested', *SCHEMA_5_COLUMNS):
            database.execute(f'ALTER TABLE tasks DROP COLUMN {column}')
        database.execute('DROP TABLE events')
        database.execute('DROP TABLE meta')
        database.execute('PRAGMA user_version=3')
    journal = open_restored_journal(path)
    try:
        row = journal.row('task')
        assert row['pause_requested'] and not row['navigation_stopped']
        assert row['remaining_sec'] == 123.4 and row['server_id'] == 'server'
    finally:
        journal.close()


def schema_4(path, rows):
    """A journal exactly as a schema-4 gateway left it."""
    TaskJournal(path).close()
    with sqlite3.connect(path) as database:
        for column in SCHEMA_5_COLUMNS:
            database.execute(f'ALTER TABLE tasks DROP COLUMN {column}')
        database.execute('DROP TABLE events')
        database.execute('DROP TABLE meta')
        for identifier, capability, state in rows:
            database.execute("""INSERT INTO tasks (id,capability,parameters,goal_id,state,detail,dispatched)
                VALUES (?,?,'{}',?,?,'',1)""", (identifier, capability, identifier.encode().ljust(16, b'.'), state))
        database.execute('PRAGMA user_version=4')


def test_schema_4_active_task_keeps_its_resources_after_migration(tmp_path):
    path = tmp_path / 'tasks.db'
    schema_4(path, [('live', 'search', 'running'), ('done', 'explore', 'succeeded')])
    journal = open_restored_journal(path)
    try:
        assert journal.resource_state() == {
            'base': {'task_id': 'live', 'owner': '', 'generation': 0, 'state': 'running'},
            'arm': None, 'perception_query': {'task_id': 'live', 'owner': '', 'generation': 0, 'state': 'running'}}
        with pytest.raises(Refused) as refused:
            journal.admit('next', 'skill', '{}', bytes(16), resources=('arm', 'base'))
        assert refused.value.code == 'resource_busy'
        assert (refused.value.data['retryable'], refused.value.data['next_condition']) == (True, 'wait_resource_free')
        assert journal.row('next') is None
        assert journal.events_since(0)['events'] == []
    finally:
        journal.close()


def test_empty_journal_opens_in_current_schema(tmp_path):
    path = tmp_path / 'fresh.db'
    with sqlite3.connect(path):
        pass
    journal = TaskJournal(path)
    journal_id = journal.journal_id
    assert journal.active() == []
    journal.close()
    reopened = TaskJournal(path)
    assert reopened.journal_id == journal_id
    reopened.close()
    assert path.stat().st_mode & 0o777 == 0o600
    assert not list(tmp_path.glob('fresh.db.v*.bak'))


def test_uncertain_holder_is_reported_as_uncertain_not_busy(tmp_path):
    path = tmp_path / 'tasks.db'
    schema_4(path, [('lost', 'navigate', 'unknown')])
    journal = open_restored_journal(path)
    try:
        with pytest.raises(Refused) as refused:
            journal.require_free(('base',))
        assert refused.value.code == 'execution_uncertain'
        assert refused.value.data['holders'][0]['task_id'] == 'lost'
    finally:
        journal.close()


def test_resources_are_released_only_by_a_terminal_row(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        first = journal.admit('first', 'skill', '{}', bytes(16), resources=('arm', 'base'), owner='agent-a')
        journal.update('first', 'unknown', 'result transport failed; termination unconfirmed')
        with pytest.raises(Refused):
            journal.admit('second', 'navigate', '{}', bytes(range(16)), resources=('base',), owner='agent-b')
        journal.update('first', 'canceled', 'stopped')
        second = journal.admit('second', 'navigate', '{}', bytes(range(16)), resources=('base',), owner='agent-b')
        assert second['generation'] > first['generation']
        released = [event for event in journal.events_since(0, 'first')['events'] if event['data'].get('terminal')]
        assert released[0]['data']['released'] == ['arm', 'base']
    finally:
        journal.close()


def test_cancel_receipt_is_durable_and_idempotent(tmp_path):
    path = tmp_path / 'tasks.db'
    journal = TaskJournal(path)
    journal.admit('task', 'explore', '{}', bytes(16), resources=('base',))
    receipt = journal.request_cancel('task', requester='agent-a')
    assert journal.request_cancel('task', reason=2, requester='deadline') == receipt
    journal.close()
    journal = TaskJournal(path)
    try:
        assert journal.request_cancel('task') == receipt
        assert journal.row('task')['cancel_requested'] == 2
        kinds = [event['kind'] for event in journal.events_since(0, 'task')['events']]
        assert kinds.count('cancel_requested') == 1
    finally:
        journal.close()


def test_handoff_fences_the_previous_owner_and_requires_reconciliation(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        row = journal.admit('task', 'explore', '{}', bytes(16), resources=('base',), owner='agent-a')
        handed = journal.transfer('task', row['generation'], 'agent-a', 'agent-b', {'summary': 'continue'})
        assert handed['owner'] == 'agent-b' and handed['generation'] > row['generation']
        for generation, owner, code in ((row['generation'], 'agent-a', 'stale_generation'),
                                        (handed['generation'], 'agent-a', 'authority_denied')):
            with pytest.raises(Refused) as refused:
                journal.fence('task', generation, owner)
            assert refused.value.code == code
        with pytest.raises(Refused) as refused:
            journal.fence('task', handed['generation'], 'agent-b', reconciled=True)
        assert refused.value.code == 'execution_uncertain'
        journal.reconcile('task', row['generation'])
        assert journal.row('task')['reconciled_generation'] == row['generation']
        journal.reconcile('task', handed['generation'])
        assert journal.fence('task', handed['generation'], 'agent-b', reconciled=True)['owner'] == 'agent-b'
        # The superseded owner cannot hand it back.
        with pytest.raises(Refused):
            journal.transfer('task', row['generation'], 'agent-a', 'agent-a', {'summary': 'steal'})
    finally:
        journal.close()


def test_events_resume_from_a_cursor_and_report_truncation(tmp_path, monkeypatch):
    import lekiwi_rmf.task_journal as module
    monkeypatch.setattr(module, 'EVENT_RETENTION', 3)
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        first = journal.events_since(0)
        assert [event['kind'] for event in first['events']] == ['admitted'] and not first['truncated']
        for index in range(5):
            journal.update('task', 'running', f'stage {index}')
        later = journal.events_since(first['cursor'])
        assert later['truncated'] and later['cursor'] == later['head']
        assert journal.events_since(later['cursor'])['events'] == []
        assert journal.events_since(later['head'] + 10)['truncated']
    finally:
        journal.close()


def test_compensation_never_changes_the_original_outcome(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        row = journal.admit('weld', 'skill', '{}', bytes(16), resources=('arm', 'base'), owner='agent-a')
        journal.update('weld', 'failed', 'implementation aborted')
        plan = {'plan': {'intent': 'isolate', 'steps': [{'capability': 'navigate', 'parameters': {'x': 0, 'y': 0}}],
                         'note': 'move away from the part'}, 'status': 'planned', 'tasks': {}}
        journal.record_compensation('weld', row['generation'], 'agent-a', plan)
        # The same plan again is the lost reply's retry; a different one never replaces it.
        assert journal.record_compensation('weld', row['generation'], 'agent-a', plan)['compensation']
        with pytest.raises(Refused) as conflict:
            journal.record_compensation('weld', row['generation'], 'agent-a',
                                        {**plan, 'plan': {**plan['plan'], 'steps': []}})
        assert conflict.value.code == 'identity_conflict'
        journal.admit('away', 'navigate', '{"x":0,"y":0}', bytes(range(16)), resources=('base',),
                      owner='agent-a', compensates='weld')
        journal.update('away', 'succeeded', 'reached')
        original = journal.row('weld')
        assert original['state'] == 'failed'
        assert json.loads(original['compensation'])['status'] == 'succeeded'
    finally:
        journal.close()


def test_compensation_steps_run_in_order_with_their_own_parameters_and_a_failed_one_is_retried(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    steps = [{'capability': 'navigate', 'parameters': {'x': 1, 'y': 0}}, {'capability': 'explore', 'parameters': {}},
             {'capability': 'navigate', 'parameters': {'x': 0, 'y': 0}}]

    def status():
        return json.loads(journal.row('weld')['compensation'])['status']

    def step(identifier, capability, parameters):
        return journal.admit(identifier, capability, json.dumps(parameters), identifier.encode().ljust(16),
                             resources=('base',), owner='agent-a', compensates='weld')
    try:
        journal.admit('weld', 'skill', '{}', bytes(16), resources=('arm', 'base'), owner='agent-a')
        with pytest.raises(Refused, match='no open compensation plan'):
            journal.compensation_step('weld', 'navigate', {'x': 1, 'y': 0})
        journal.update('weld', 'failed', 'implementation aborted')
        journal.record_compensation('weld', 1, 'agent-a', {
            'plan': {'intent': 'isolate', 'steps': steps, 'note': ''}, 'status': 'planned', 'tasks': {}})
        # Another capability of the plan, a later step and other parameters are all refused, journaling nothing.
        for capability, parameters in (('explore', {}), ('navigate', {'x': 0, 'y': 0}), ('navigate', {'x': 1, 'y': 1})):
            with pytest.raises(Refused) as refused:
                step('wrong', capability, parameters)
            assert refused.value.code == 'precondition_failed' and refused.value.data == {
                'step': 0, 'retryable': False, 'next_condition': 'fix_request'}
        assert journal.row('wrong') is None and status() == 'planned'
        step('first', 'navigate', {'x': 1.0, 'y': 0})
        assert status() == 'in_progress'
        with pytest.raises(Refused, match='first has not finished') as waiting:
            journal.compensation_step('weld', 'explore', {})
        assert waiting.value.data == {'retryable': True, 'next_condition': 'wait_task_terminal'}
        journal.update('first', 'canceled', 'stopped')
        assert status() == 'failed'
        # The failed step stays the next step; the one after it is still refused.
        with pytest.raises(Refused):
            step('early', 'explore', {})
        step('first-again', 'navigate', {'x': 1, 'y': 0})
        assert status() == 'in_progress'
        journal.update('first-again', 'succeeded', 'reached')
        step('second', 'explore', {})
        journal.update('second', 'succeeded', 'explored')
        assert status() == 'in_progress'
        step('third', 'navigate', {'x': 0, 'y': 0})
        journal.update('third', 'succeeded', 'reached')
        assert status() == 'succeeded'
        with pytest.raises(Refused, match='no open compensation plan'):
            step('fourth', 'navigate', {'x': 0, 'y': 0})
        started = [event['data'] for event in journal.events_since(0, 'weld')['events']
                   if event['kind'] == 'compensation_started']
        assert [(item['task_id'], item['step']) for item in started] == [
            ('first', 0), ('first-again', 0), ('second', 1), ('third', 2)]
        assert journal.row('weld')['state'] == 'failed'
    finally:
        journal.close()


def test_a_refusal_always_says_whether_a_retry_can_help():
    assert set(REFUSALS) >= {'invalid_request', 'resource_busy', 'execution_uncertain', 'capability_unavailable',
                             'precondition_failed', 'map_unaligned', 'site_mismatch', 'revision_unknown'}
    for code, (retryable, condition) in REFUSALS.items():
        assert Refused(code, 'refused').data == {'retryable': retryable, 'next_condition': condition}
    specific = Refused('precondition_failed', 'no map yet', retryable=True, next_condition='needs_map',
                       field='target.point', holders=[])
    assert specific.data == {'retryable': True, 'next_condition': 'needs_map', 'field': 'target.point', 'holders': []}
    assert str(specific) == 'no map yet' and isinstance(specific, ValueError)
    # An unlisted code would leave a client guessing, so it cannot be raised.
    with pytest.raises(KeyError):
        Refused('surprise', 'undocumented')


def test_a_reason_code_belongs_to_its_state_and_is_journaled_with_it(tmp_path):
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'navigate', '{}', bytes(16), result={'_task': {'parameters': {'x': 1}}})
        assert journal.update('task', 'paused', 'paused: collision monitor stop: StopZone', code='collision_stop')
        assert json.loads(journal.row('task')['result']) == {
            '_task': {'parameters': {'x': 1}}, 'reason_code': 'collision_stop'}
        # The same state and text is one event, whatever else is said about it.
        assert not journal.update('task', 'paused', 'paused: collision monitor stop: StopZone', code='collision_stop')
        assert journal.update('task', 'running', 'navigating')
        assert json.loads(journal.row('task')['result']) == {'_task': {'parameters': {'x': 1}}}
        assert journal.update('task', 'failed', 'Nav2 aborted', {'error_code': 204}, 'executor_error')
        assert json.loads(journal.row('task')['result']) == {'error_code': 204, 'reason_code': 'executor_error'}
        states = [event['data'] for event in journal.events_since(0, 'task')['events'] if event['kind'] == 'state']
        assert [(event['state'], event.get('reason_code')) for event in states] == [
            ('paused', 'collision_stop'), ('running', None), ('failed', 'executor_error')]
    finally:
        journal.close()
