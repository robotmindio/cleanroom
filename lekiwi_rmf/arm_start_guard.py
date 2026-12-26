"""Controller-owned authorization and stop proof for managed arm motion."""

import json
import math
from pathlib import Path
import sqlite3
from threading import Lock
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from unique_identifier_msgs.msg import UUID

from lekiwi_rmf.arm_trajectory import ARM_JOINTS
from lekiwi_rmf.srv import GetExecutionStop
from lekiwi_rmf.store_lock import lock_store

ARM_START_ACK = '/robot/arm/scope_guarded'
ARM_SCOPE_STOP = '/robot/arm/managed_stop'
SKILL_SCOPE_PREFIX = 'lekiwi_skill_'
TERMINAL = {'succeeded', 'aborted', 'canceled'}


class ArmStartGuard:
    def __init__(self, node, *, callback_group=None, path=None):
        self._lock = Lock()
        self._scope = None
        self._seen = 0.0
        self._host_proof = None
        self._logger = node.get_logger()
        if path is None:
            path = Path.home() / '.ros/lekiwi-execution-stops' / f'arm-scope-{node.context.get_domain_id()}.sqlite3'
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        self._owner = lock_store(path)
        self._db = sqlite3.connect(path, check_same_thread=False)
        path.chmod(0o600)
        with self._db:
            self._db.execute('CREATE TABLE IF NOT EXISTS scopes (id TEXT PRIMARY KEY, sealed INTEGER NOT NULL)')
            self._db.execute('''CREATE TABLE IF NOT EXISTS children (
                id TEXT PRIMARY KEY, parent TEXT NOT NULL, session TEXT, host_id INTEGER, stopped INTEGER NOT NULL
            )''')
        self._valid = not self._db.execute(
            'SELECT 1 FROM scopes WHERE sealed=0 UNION ALL SELECT 1 FROM children WHERE stopped=0 LIMIT 1'
        ).fetchone()
        self._ack = node.create_publisher(UUID, ARM_START_ACK, 10)
        node.create_subscription(
            String, '/robot/resources', self._resources,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=callback_group,
        )
        node.create_service(GetExecutionStop, ARM_SCOPE_STOP, self._read, callback_group=callback_group)

    def close(self):
        with self._lock:
            self._db.close()
            self._owner.close()

    @staticmethod
    def _parse(message):
        snapshot = json.loads(message.data)
        if snapshot['schema'] != 1:
            raise ValueError('unsupported resource snapshot')
        arm = snapshot['resources']['arm']
        scope = arm.get('execution') if arm is not None else None
        if scope is None:
            return None
        identifier = bytes.fromhex(scope['goal_id'])
        deadline, joints = scope['deadline_unix_sec'], scope['joints']
        if (len(identifier) != 16 or type(scope['seal']) is not bool
                or (deadline is not None and (type(deadline) not in (int, float) or not math.isfinite(deadline)))
                or scope['capability'] not in ('reach', 'gripper', 'skill', 'arm_jog')
                or not isinstance(joints, dict) or set(joints) - set(ARM_JOINTS)
                or bool(joints) == (scope['capability'] == 'skill')
                or any(type(value) not in (int, float) or not math.isfinite(value) for value in joints.values())):
            raise ValueError('invalid managed arm scope')
        return scope

    def _resources(self, message):
        try:
            scope = self._parse(message)
            with self._lock, self._db:
                if scope is None:
                    # Ended and rejected plans have no further permission to issue children.
                    self._db.execute('UPDATE scopes SET sealed=1 WHERE sealed=0')
                    sealed = True
                else:
                    self._db.execute('INSERT OR IGNORE INTO scopes VALUES (?, ?)',
                                     (scope['goal_id'], scope['seal']))
                    if scope['seal']:
                        self._db.execute('UPDATE scopes SET sealed=1 WHERE id=?', (scope['goal_id'],))
                    sealed, = self._db.execute('SELECT sealed FROM scopes WHERE id=?', (scope['goal_id'],)).fetchone()
                self._scope, self._seen, self._valid = scope, time.monotonic(), True
        except (AttributeError, KeyError, TypeError, ValueError, RecursionError, sqlite3.Error) as error:
            with self._lock:
                self._valid = False
            self._logger.warning(f'arm execution scope unavailable: {error}', throttle_duration_sec=5)
            return
        if not sealed:
            self._ack.publish(UUID(uuid=list(bytes.fromhex(scope['goal_id']))))

    def _deadline(self, trajectory, goal_id=None):
        if not self._valid:
            raise ValueError('arm resource snapshot is invalid or not yet established')
        scope = self._scope
        frame = trajectory.header.frame_id
        if scope is None:
            if frame.startswith(SKILL_SCOPE_PREFIX):
                raise ValueError('skill arm trajectory has no live reservation')
            if goal_id is not None and self._db.execute('SELECT 1 FROM scopes WHERE id=?', (goal_id,)).fetchone():
                raise ValueError('managed arm trajectory has no live reservation')
            if self._db.execute('SELECT 1 FROM children WHERE stopped=0 LIMIT 1').fetchone():
                raise ValueError('a previously authorized arm trajectory has no stop proof')
            return None
        if self._db.execute('SELECT 1 FROM children WHERE stopped=0 AND parent!=? LIMIT 1',
                            (scope['goal_id'],)).fetchone():
            raise ValueError('a previously authorized arm trajectory has no stop proof')
        expires = scope['deadline_unix_sec']
        sealed, = self._db.execute('SELECT sealed FROM scopes WHERE id=?', (scope['goal_id'],)).fetchone()
        if sealed or time.monotonic() - self._seen >= 1.0 or expires is not None and time.time() >= expires:
            raise ValueError('managed arm authorization expired or sealed')
        if scope['capability'] == 'skill':
            if frame != SKILL_SCOPE_PREFIX + scope['goal_id']:
                raise ValueError('arm trajectory does not belong to the reserved skill')
        elif frame.startswith(SKILL_SCOPE_PREFIX):
            raise ValueError('skill arm trajectory does not own this reservation')
        if scope['capability'] == 'arm_jog' and goal_id is not None and goal_id != scope['goal_id']:
            raise ValueError('arm trajectory does not own the jog reservation')
        target = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        if any(name not in target or abs(target[name] - value) > 0.01 for name, value in scope['joints'].items()):
            raise ValueError('arm trajectory does not end at the reserved target')
        return expires

    def deadline(self, trajectory):
        with self._lock:
            return self._deadline(trajectory)

    def begin(self, goal):
        """Enroll the child before any controller may send a motion command."""
        with self._lock, self._db:
            goal_id = bytes(goal.goal_id.uuid).hex()
            self._deadline(goal.request.trajectory, goal_id)
            if self._scope is not None:
                self._db.execute('INSERT INTO children VALUES (?, ?, NULL, NULL, 0)',
                                 (goal_id, self._scope['goal_id']))

    def authorize_start(self, goal, session=None, host_id=None):
        """Recheck enrollment at dispatch and, on hardware, bind the exact motor-host attempt."""
        with self._lock, self._db:
            goal_id = bytes(goal.goal_id.uuid).hex()
            deadline = self._deadline(goal.request.trajectory, goal_id)
            if self._scope is not None:
                changed = self._db.execute(
                    'UPDATE children SET session=?, host_id=? WHERE id=? AND parent=? AND stopped=0',
                    (session, host_id, goal_id, self._scope['goal_id']),
                )
                if changed.rowcount != 1:
                    raise ValueError('trajectory was not enrolled under the current arm reservation')
            return deadline

    def finish(self, goal):
        with self._lock, self._db:
            self._db.execute('UPDATE children SET stopped=1 WHERE id=?', (bytes(goal.goal_id.uuid).hex(),))

    def observe_host(self, session, status):
        if status is None or status['state'] not in TERMINAL:
            return
        proof = session, status['id']
        with self._lock:
            if self._host_proof == proof:
                return
            with self._db:
                self._db.execute('UPDATE children SET stopped=1 WHERE stopped=0 AND session=? AND host_id=?', proof)
            self._host_proof = proof

    def _read(self, request, response):
        parent = bytes(request.goal_id).hex()
        if request.executor_id != parent:
            return response
        with self._lock:
            row = self._db.execute(
                '''SELECT sealed AND NOT EXISTS (SELECT 1 FROM children WHERE parent=? AND stopped=0)
                   FROM scopes WHERE id=?''', (parent, parent)
            ).fetchone()
            response.finished = response.arm_stopped = bool(row and row[0])
            if response.finished:
                response.child_goal_ids = [item[0] for item in self._db.execute(
                    'SELECT id FROM children WHERE parent=? ORDER BY id', (parent,)
                )]
        return response
