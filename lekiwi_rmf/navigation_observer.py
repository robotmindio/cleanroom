"""Observe Nav2 execution below the parent action before admitting another task."""

from collections import OrderedDict

from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
CHILD_ACTIONS = ('/follow_path', '/spin', '/backup', '/drive_on_heading', '/assisted_teleop',
                 '/navigate_through_poses')


def server_instance(node, name):
    if any(node.count_services(f'{name}/_action/{service}') != 1
           for service in ('send_goal', 'get_result', 'cancel_goal')):
        return ''
    return status_instance(node, name)


def status_instance(node, name):
    publishers = node.get_publishers_info_by_topic(f'{name}/_action/status')
    return bytes(publishers[0].endpoint_gid).hex() if len(publishers) == 1 else ''


class NavigationObserver:
    def __init__(self, node, actions=CHILD_ACTIONS):
        self.node = node
        self.active = {}
        self._unfinished = {name: {} for name in actions}
        self._confirmed = {name: OrderedDict() for name in actions}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in actions:
            node.create_subscription(GoalStatusArray, f'{name}/_action/status',
                                     lambda msg, action=name: self._status(action, msg), latched)

    def _status(self, name, message):
        unfinished = self._unfinished[name]
        confirmed = self._confirmed[name]
        executor_id = status_instance(self.node, name)
        for item in message.status_list:
            goal_id = bytes(item.goal_info.goal_id.uuid)
            if goal_id in confirmed:
                continue
            if item.status in TERMINAL:
                if executor_id and unfinished.get(goal_id) == executor_id:
                    unfinished.pop(goal_id)
            else:
                unfinished.setdefault(goal_id, executor_id)
        self.active[name] = (executor_id,
                             any(item.status not in TERMINAL and bytes(item.goal_info.goal_id.uuid) not in confirmed
                                 for item in message.status_list))

    def unfinished(self, action):
        return dict(self._unfinished[action])

    def confirm_stopped(self, action, goals):
        """Clear only controller attempts discharged by exact terminal evidence."""
        unfinished = self._unfinished[action]
        confirmed = self._confirmed[action]
        for goal in goals:
            unfinished.pop(goal, None)
            confirmed[goal] = None
            confirmed.move_to_end(goal)
        while len(confirmed) > 128:
            confirmed.popitem(last=False)
        if not unfinished:
            self.active.pop(action, None)

    def busy(self, *, include_replaced=False):
        if include_replaced and any(self._unfinished.values()):
            return True
        for name, (observed, active) in tuple(self.active.items()):
            publishers = self.node.get_publishers_info_by_topic(f'{name}/_action/status')
            if active and (not observed or any(bytes(item.endpoint_gid).hex() == observed for item in publishers)):
                return True
        return False
