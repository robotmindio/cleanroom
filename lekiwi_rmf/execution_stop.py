"""Exact, read-only stop evidence retained by a native action executor."""

from collections import OrderedDict
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Lock

from action_msgs.msg import GoalStatus
from rosidl_runtime_py.convert import message_to_ordereddict

from lekiwi_rmf.navigation_observer import server_instance
from lekiwi_rmf.srv import GetExecutionStop


CONTROLLER_ACTION = '/arm_controller/follow_joint_trajectory'
PROOFS = ('navigation_stopped', 'arm_stopped', 'base_stopped')
LIMIT = 128


def stop_service(action):
    return f'{action}/get_execution_stop'


class ExecutionStops:
    def __init__(self, node, action, group):
        self._node, self._action = node, action
        self._records = OrderedDict()
        self._lock = Lock()
        action_key = action.strip('/').replace('/', '-')
        domain = int(os.environ.get('ROS_DOMAIN_ID', '0') or 0)
        self._file = Path.home() / '.ros/lekiwi-execution-stops' / f'{domain}-{action_key}.json'
        self._previous = self._load()
        node.create_service(GetExecutionStop, stop_service(action), self._read, callback_group=group)

    def _load(self):
        try:
            data = json.loads(self._file.read_text())
            return data if isinstance(data, dict) else {}
        except FileNotFoundError:
            return {}
        except (OSError, ValueError) as error:
            self._node.get_logger().error(f'cannot read durable stop receipts: {error}')
            return {}

    def _save(self, goal_id, record):
        # The issuing executor binds the durable proof. A replacement can only read it.
        identity = record['executor_id']
        if not identity or not record.get('finished'):
            return
        document = dict(self._previous)
        document[goal_id.hex()] = record
        document = dict(list(document.items())[-LIMIT:])
        self._file.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=self._file.parent, mode='w', delete=False) as stream:
            path = Path(stream.name)
            try:
                json.dump(document, stream, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
                os.replace(path, self._file)
            finally:
                path.unlink(missing_ok=True)
        descriptor = os.open(self._file.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
        self._previous = document

    def record(self, goal_id, *, finished=False, native_state="", result=None, **proofs):
        """Positive evidence is monotonic for one attempt. A late proof may precede finalization."""
        with self._lock:
            record = self._records.setdefault(goal_id, {'executor_id': server_instance(self._node, self._action)})
            record.update({field: True for field in PROOFS if proofs.get(field) is True})
            if finished:
                record['finished'] = True
                if native_state and result is not None:
                    record['native_state'] = native_state
                    record['result_json'] = json.dumps(message_to_ordereddict(result), allow_nan=False)
            self._records.move_to_end(goal_id)
            while len(self._records) > LIMIT:
                self._records.popitem(last=False)
            try:
                self._save(goal_id, record)
            except OSError as error:
                self._node.get_logger().error(f'cannot retain exact stop receipt: {error}')

    def record_terminal(self, goal, result, **proofs):
        states = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled',
                  GoalStatus.STATUS_ABORTED: 'failed'}
        if state := states.get(goal.status):
            self.record(bytes(goal.goal_id.uuid), finished=True, native_state=state, result=result, **proofs)

    def confirmed(self, goal_id, *fields):
        with self._lock:
            record = self._records.get(goal_id, {})
            return all(record.get(field) is True for field in fields)

    def _read(self, request, response):
        if not request.executor_id:
            return response
        goal_id = bytes(request.goal_id)
        with self._lock:
            record = self._records.get(goal_id) or self._previous.get(goal_id.hex())
            if (isinstance(record, dict) and record.get('finished') is True
                    and record.get('executor_id') == request.executor_id):
                response.finished = True
                response.native_state = record.get('native_state', '')
                response.result_json = record.get('result_json', '')
                for field in PROOFS:
                    setattr(response, field, record.get(field) is True)
        return response
