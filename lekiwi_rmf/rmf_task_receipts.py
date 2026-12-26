#!/usr/bin/env python3
"""Retain the fleet adapter's task state for the robot's managed bookings."""

import asyncio
import json
from pathlib import Path
import sqlite3
from threading import Event, Lock, Thread

import rclpy
from rclpy.node import Node
from websockets.legacy.server import serve

from lekiwi_rmf.object_cameras import config_directory
from lekiwi_rmf.rmf_navigation import BOOKING, RECEIPTS_PORT, RECEIPTS_SERVICE, RMF_STATE, fleet_identity
from lekiwi_rmf.srv import GetRmfTask
from lekiwi_rmf.store_lock import lock_store

class TaskReceipts(Node):
    def __init__(self):
        super().__init__('rmf_task_receipts')
        config = self.declare_parameter('fleet_config', str(config_directory() / 'fleet_config.yaml')).value
        self._fleet, self._robot = fleet_identity(config)
        root = Path.home() / '.ros/lekiwi-execution-stops'
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        path = root / f'rmf-{self.context.get_domain_id()}.sqlite3'
        self._owner = lock_store(path)
        self._db = sqlite3.connect(path, check_same_thread=False)
        path.chmod(0o600)
        with self._db:
            self._db.execute('CREATE TABLE IF NOT EXISTS receipts (id TEXT PRIMARY KEY, state TEXT NOT NULL)')
        self._lock = Lock()
        self._stop = Event()
        self.create_service(GetRmfTask, RECEIPTS_SERVICE, self._read)
        self._server = Thread(target=self._run)
        self._server.start()

    def _read(self, request, response):
        if BOOKING.fullmatch(request.task_id):
            with self._lock:
                row = self._db.execute('SELECT state FROM receipts WHERE id=?', (request.task_id,)).fetchone()
            if row is not None:
                response.state = row[0]
        return response

    def _record(self, raw):
        event = json.loads(raw)
        if not isinstance(event, dict) or event.get('type') != 'task_state_update':
            return
        state = event['data']
        if state.get('assigned_to') != {'group': self._fleet, 'name': self._robot}:
            return
        identifier = state['booking']['id']
        observed = RMF_STATE.get(state.get('status'))
        if not isinstance(identifier, str) or not BOOKING.fullmatch(identifier) or observed is None:
            return
        # A reconnect can deliver stale queue updates after the same booking has ended.
        with self._lock, self._db:
            self._db.execute(
                """INSERT INTO receipts VALUES (?, ?) ON CONFLICT(id) DO UPDATE SET state=excluded.state
                WHERE receipts.state NOT IN ('succeeded', 'failed', 'canceled')""",
                (identifier, observed),
            )

    async def _consume(self, websocket, _path):
        async for raw in websocket:
            try:
                self._record(raw)
            except (AttributeError, KeyError, TypeError, ValueError, RecursionError):
                self.get_logger().warning('ignored malformed RMF task state', throttle_duration_sec=10)

    async def _listen(self):
        async with serve(self._consume, '127.0.0.1', RECEIPTS_PORT, max_size=262144, max_queue=16):
            while not self._stop.is_set():
                await asyncio.sleep(0.2)

    def _run(self):
        try:
            asyncio.run(self._listen())
        except (OSError, RuntimeError) as error:
            self.get_logger().error(f'RMF task state receiver stopped: {error}')
            self.context.try_shutdown()

    def destroy_node(self):
        self._stop.set()
        self._server.join()
        self._db.close()
        self._owner.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = TaskReceipts()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
