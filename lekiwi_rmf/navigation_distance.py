"""Read-only odometry accounting; reset epochs make uncertainty explicit."""

import math
import time
import uuid


# Conservative stop reserve based on the tracked stopping model, shared by both owners.
TRAVEL_STOP_RESERVE_M = 0.5


class NavigationDistance:
    def __init__(self):
        self.epoch = uuid.uuid4().hex
        self.meters = 0.0
        self._previous = None
        self.sample_at = 0.0
        self.reason = 'waiting for odometry'

    def update(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 10**9
        position = message.pose.pose.position
        point = (position.x, position.y)
        if message.header.frame_id != 'odom' or not all(math.isfinite(v) for v in (*point, stamp)) or stamp <= 0:
            self.reason = 'invalid odometry'
            return
        if self._previous:
            old_stamp, old_point = self._previous
            if stamp == old_stamp:
                return
            elapsed, delta = stamp - old_stamp, math.dist(point, old_point)
            if not 0 < elapsed <= 1 or delta > elapsed + .02:
                self.epoch, self.meters = uuid.uuid4().hex, 0.0
                self.reason = 'odometry reset or gap'
                self._previous = (stamp, point)
                self.sample_at = 0.0
                return
            self.meters += delta
        self._previous, self.sample_at, self.reason = (stamp, point), time.monotonic(), ''

    def status(self):
        ready = bool(self.sample_at and time.monotonic() - self.sample_at <= 1 and not self.reason)
        return {'schema': 1, 'ready': ready, 'epoch': self.epoch, 'meters': self.meters,
                'reason': self.reason or ('' if ready else 'odometry stale')}
