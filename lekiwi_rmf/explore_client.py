#!/usr/bin/env python3
"""Submit, inspect and cancel attended exploration through the task gateway."""

import argparse
import json
import signal
import threading
import time
import uuid

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from lekiwi_rmf.srv import TaskApi
from lekiwi_rmf.task_journal import TASK_API, TASK_API_SCHEMA, TERMINAL


OWNER = 'operator/explore'
REQUEST_TIMEOUT_SEC = 5.0
CANCEL_TIMEOUT_SEC = 10.0


class ExploreClient(Node):
    def __init__(self, **kwargs):
        super().__init__('explore_operator', **kwargs)
        self._task_clients = {name: self.create_client(TaskApi, TASK_API[name])
                          for name in ('submit', 'status', 'cancel')}

    def _call(self, operation, request, *, timeout=REQUEST_TIMEOUT_SEC):
        service = self._task_clients[operation]
        until = time.monotonic() + timeout
        if not service.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'task gateway {operation} service unavailable')
        future = service.call_async(TaskApi.Request(schema=TASK_API_SCHEMA, request_json=json.dumps(request)))
        self._client_executor.spin_until_future_complete(future, timeout_sec=max(0., until - time.monotonic()))
        if not future.done():
            service.remove_pending_request(future)
            future.cancel()
            raise TimeoutError(f'task gateway {operation} reply unconfirmed')
        if future.cancelled():
            raise TimeoutError(f'task gateway {operation} reply canceled locally')
        response = future.result()
        if response.schema != TASK_API_SCHEMA:
            raise ValueError('task gateway returned an incompatible schema')
        if not response.ok:
            raise ValueError(f'{response.error}: {response.detail}')
        task = json.loads(response.response_json)['task']
        if task['task_id'] != request['task_id'] or task['capability'] != 'explore':
            raise ValueError('task identity or capability does not match this exploration')
        return task

    @staticmethod
    def _report(task):
        print(f'{task["state"]} ({task["stop"]}): {task["detail"]}', flush=True)

    @staticmethod
    def _exit_code(task, interrupted):
        if task['state'] not in TERMINAL or task['stop'] != 'confirmed':
            return 2
        if task['state'] == 'succeeded':
            return 0
        if task['reason_code'] == 'goal_rejected':
            return 2
        if task['state'] == 'canceled' and interrupted:
            return 130
        return 1

    def _cancel(self, task, interrupted):
        task_id = task['task_id']
        deadline = time.monotonic() + CANCEL_TIMEOUT_SEC
        try:
            task = self._call('cancel', {'task_id': task_id, 'generation': task['generation'], 'requester': OWNER})
        except (TimeoutError, RuntimeError):
            # A lost cancel reply carries no proof. The journal may still record the stop.
            pass
        while task['stop'] != 'confirmed':
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not rclpy.ok(context=self.context):
                break
            time.sleep(min(.2, remaining))
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            task = self._call('status', {'task_id': task_id}, timeout=min(REQUEST_TIMEOUT_SEC, remaining))
        self._report(task)
        if task['stop'] != 'confirmed':
            return 2
        return self._exit_code(task, interrupted) if interrupted else 0

    def run(self, interrupted, *, task_id=None, parameters=None, resume=None, status=False, cancel=False):
        task_id = task_id or uuid.uuid4().hex
        print(f'exploration task {task_id}', flush=True)
        self._client_executor = SingleThreadedExecutor(context=self.context)
        self._client_executor.add_node(self)
        try:
            if status or cancel:
                task = self._call('status', {'task_id': task_id})
                if cancel:
                    return self._cancel(task, False)
                print(json.dumps(task, indent=2), flush=True)
                return 0
            if interrupted.is_set():
                return 130
            parameters = {'revisit_known': True} if parameters is None else parameters
            if resume:
                previous = self._call('status', {'task_id': resume})
                checkpoint = previous.get('exploration_checkpoint_id')
                if previous['stop'] != 'confirmed' or previous['state'] != 'failed' or not checkpoint:
                    raise ValueError('exploration resume requires a failed task with confirmed stop and a checkpoint ID')
                parameters = {'resume_task_id': checkpoint,
                              'revisit_known': previous['parameters'].get('revisit_known', False)}
            try:
                task = self._call('submit', {'task_id': task_id, 'capability': 'explore',
                                             'owner': OWNER, 'parameters': parameters})
            except (TimeoutError, RuntimeError):
                # Read the same identity after a lost reply. Absence cannot prove the submit did not arrive.
                task = self._call('status', {'task_id': task_id})
            reported = None
            while rclpy.ok(context=self.context):
                state = (task['state'], task['stop'], task['detail'])
                if state != reported:
                    self._report(task)
                    reported = state
                if task['state'] in TERMINAL:
                    return self._exit_code(task, interrupted.is_set())
                if task['stop'] == 'uncertain' and not interrupted.is_set():
                    return 2
                if interrupted.wait(.2):
                    return self._cancel(task, True)
                task = self._call('status', {'task_id': task_id})
            return 2
        except (KeyError, TypeError, ValueError, RuntimeError, TimeoutError) as error:
            print(f'exploration task {task_id}: {error}', flush=True)
            return 2
        finally:
            self._client_executor.remove_node(self)
            self._client_executor.shutdown()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--status', metavar='TASK_ID', help='read a recorded exploration')
    mode.add_argument('--cancel', metavar='TASK_ID', help='cancel one recorded exploration')
    mode.add_argument('--resume', metavar='TASK_ID', help='continue a stopped exploration from its native checkpoint')
    parser.add_argument('--task-id', help='stable identity for a new or retried submit')
    parser.add_argument('--frontiers-only', action='store_true', help='skip revisiting mapped space')
    parser.add_argument('--duration', type=float, metavar='SECONDS')
    parser.add_argument('--radius', type=float, metavar='METRES')
    parser.add_argument('--region', type=float, nargs=3, metavar=('X', 'Y', 'RADIUS'))
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    limits = {'max_duration_sec': options.duration, 'max_radius_m': options.radius}
    parameters = {'revisit_known': not options.frontiers_only, **{key: value for key, value in limits.items()
                                                                 if value is not None}}
    if options.region is not None:
        parameters['region'] = dict(zip(('x', 'y', 'radius_m'), options.region))
    if (options.status or options.cancel) and options.task_id:
        parser.error('--task-id is for submit and resume')
    if (options.status or options.cancel or options.resume) and (len(parameters) > 1 or options.frontiers_only):
        parser.error('status, cancel and resume use the recorded exploration parameters')
    interrupted = threading.Event()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda _sig, _frame: interrupted.set())
    node = ExploreClient()
    try:
        code = node.run(interrupted, task_id=options.status or options.cancel or options.task_id,
                        parameters=parameters, resume=options.resume, status=bool(options.status),
                        cancel=bool(options.cancel))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
