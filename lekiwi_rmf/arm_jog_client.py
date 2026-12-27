"""Operator jogging through the task gateway and its exclusive arm reservation."""

import json
import time
import uuid

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from lekiwi_rmf.srv import TaskApi
from lekiwi_rmf.task_journal import TASK_API, TASK_API_SCHEMA, TERMINAL


class ArmJogClient(Node):
    def __init__(self, name):
        super().__init__(name)
        self.positions = {}
        self.received_at = 0.0
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.task_clients = {
            action: self.create_client(TaskApi, TASK_API[action])
            for action in ('submit', 'status', 'cancel')
        }
        self.active = None

    def _joint_state(self, message):
        self.positions = dict(zip(message.name, message.position))
        self.received_at = time.monotonic()

    def measured(self, joint):
        if time.monotonic() - self.received_at < 1.0:
            return self.positions.get(joint)
        return None

    def _call(self, operation, payload):
        client = self.task_clients[operation]
        if not client.wait_for_service(timeout_sec=1.0):
            if operation == 'submit':
                self.active = None
            raise RuntimeError('managed arm task service unavailable')
        future = client.call_async(TaskApi.Request(schema=TASK_API_SCHEMA, request_json=json.dumps(payload)))
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f'arm jog {operation} is unconfirmed; task {payload["task_id"]}')
        reply = future.result()
        if reply.schema != TASK_API_SCHEMA or not reply.ok:
            body = json.loads(reply.response_json or '{}')
            if operation == 'submit' and body.get('accepted') is False:
                self.active = None
            raise RuntimeError(f'{reply.error}: {reply.detail}')
        task = json.loads(reply.response_json)['task']
        if task['task_id'] != payload['task_id'] or task['capability'] != 'arm_jog':
            raise RuntimeError('arm jog task receipt does not match the command')
        return task

    def status(self):
        task = self._call('status', {'task_id': self.active})
        if task['state'] in TERMINAL and task['stop'] == 'confirmed':
            self.active = None
        return task

    def submit(self, joint, target, duration):
        if self.active is not None:
            self.status()
        if self.active is not None:
            raise RuntimeError(f'arm jog {self.active} is still active')
        self.active = uuid.uuid4().hex
        return self._call('submit', {
            'task_id': self.active,
            'capability': 'arm_jog',
            'owner': 'operator/arm-jog',
            'parameters': {'joint': joint, 'position_rad': target, 'duration_sec': duration},
        })

    def cancel_active(self):
        if self.active is None:
            return
        task = self.status()
        if self.active is not None:
            self._call('cancel', {
                'task_id': self.active,
                'generation': task['generation'],
                'requester': 'operator/arm-jog',
            })
