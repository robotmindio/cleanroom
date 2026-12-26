"""Start authorization for time-limited reaches, shared by both arm controllers."""

import json
import math
from threading import Lock
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from unique_identifier_msgs.msg import UUID

from lekiwi_rmf.arm_trajectory import ARM_JOINTS

ARM_START_ACK = '/robot/arm/reach_guarded'


class ArmStartGuard:
    def __init__(self, node, *, callback_group=None):
        self._lock = Lock()
        self._reach = None
        self._valid = True
        self._seen = 0.0
        self._ack = node.create_publisher(UUID, ARM_START_ACK, 10)
        node.create_subscription(
            String, '/robot/resources', self._resources,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=callback_group,
        )

    def _resources(self, message):
        try:
            snapshot = json.loads(message.data)
            if snapshot['schema'] != 1:
                raise ValueError('unsupported resource snapshot')
            arm = snapshot['resources']['arm']
            reach = arm.get('bounded_reach') if arm is not None else None
            identifier = None
            if reach is not None:
                identifier = bytes.fromhex(reach['goal_id'])
                deadline, joints = reach['deadline_unix_sec'], reach['joints']
                if (len(identifier) != 16 or type(deadline) not in (int, float) or not math.isfinite(deadline)
                        or not isinstance(joints, dict) or not joints or set(joints) - set(ARM_JOINTS)
                        or any(type(value) not in (int, float) or not math.isfinite(value)
                               for value in joints.values())):
                    raise ValueError('invalid bounded reach')
        except (AttributeError, KeyError, TypeError, ValueError, RecursionError):
            with self._lock:
                self._valid = False
            return
        with self._lock:
            self._reach, self._seen, self._valid = reach, time.monotonic(), True
        if identifier is not None and deadline > time.time():
            self._ack.publish(UUID(uuid=list(identifier)))

    def deadline(self, trajectory):
        """A bounded child must finish at the reserved target and start before its deadline."""
        with self._lock:
            valid, reach, seen = self._valid, self._reach, self._seen
        if not valid:
            raise ValueError('arm resource snapshot is invalid')
        if reach is None:
            return None
        if time.monotonic() - seen >= 1.0 or time.time() >= reach['deadline_unix_sec']:
            raise ValueError('bounded reach authorization expired')
        target = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        expected = reach['joints']
        if any(name not in target or abs(target[name] - value) > 0.01 for name, value in expected.items()):
            raise ValueError('arm trajectory does not end at the reserved reach target')
        return reach['deadline_unix_sec']
