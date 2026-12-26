"""Exact, read-only stop evidence retained by a native action executor."""

from collections import OrderedDict
from threading import Lock

from lekiwi_rmf.navigation_observer import server_instance
from lekiwi_rmf.srv import GetExecutionStop


def stop_service(action):
    return f'{action}/get_execution_stop'


class ExecutionStops:
    def __init__(self, node, action, group):
        self._node, self._action = node, action
        self._records = OrderedDict()
        self._lock = Lock()
        node.create_service(GetExecutionStop, stop_service(action), self._read, callback_group=group)

    def record(self, goal_id, *, finished=False, **proofs):
        """Positive evidence is monotonic for one attempt. A late proof may precede finalization."""
        with self._lock:
            record = self._records.setdefault(goal_id, {})
            record.update({field: True for field, confirmed in proofs.items() if confirmed is True})
            if finished:
                record['finished'] = True
            self._records.move_to_end(goal_id)
            while len(self._records) > 128:
                self._records.popitem(last=False)

    def confirmed(self, goal_id, *fields):
        with self._lock:
            record = self._records.get(goal_id, {})
            return all(record.get(field) is True for field in fields)

    def _read(self, request, response):
        if not request.executor_id or server_instance(self._node, self._action) != request.executor_id:
            return response
        with self._lock:
            record = self._records.get(bytes(request.goal_id), {})
            if record.get('finished'):
                for field, value in record.items():
                    setattr(response, field, value)
        return response
