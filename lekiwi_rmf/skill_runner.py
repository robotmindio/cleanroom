#!/usr/bin/env python3
"""Run registered skill implementations through the arm's existing guarded trajectory path.

Receding horizon: observe, ask the implementation for one action chunk, send it as
one FollowJointTrajectory goal that the driver validates and the host executes,
wait for its result, then observe again. A skill that also predicts base velocity
publishes it on the mux's manual channel while that arm chunk runs, so the mux,
the base-motion lease and the collision monitor apply unchanged. Nothing here
bypasses arming, permissions, calibration or joint limits, and a finished run never
claims the goal succeeded. A run reports a terminal outcome only after the arm
controller reported the last chunk terminal; when it does not, the result says the
arm stop is unconfirmed.
"""

import json
import os
from pathlib import Path
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from lekiwi_rmf.action import RunSkill
from lekiwi_rmf.arm_start_guard import SKILL_SCOPE_PREFIX
from lekiwi_rmf.arm_trajectory import ARM_JOINTS, STOP_UNCONFIRMED
from lekiwi_rmf.execution_stop import ExecutionStops
from lekiwi_rmf.latency_budget import LatencyBudget
from lekiwi_rmf.object_recognition import reject_parameter_changes
from lekiwi_rmf.observation_motion import ObservationMotion
from lekiwi_rmf.skills import (
    TASK_CONDITIONED_POLICIES, arm_targets, base_targets, camera_sources, catalog, conditioning,
    load_registry, skill_parameters, verify_artifact)

# The LeRobot environment (scripts/install-lerobot-export.sh); ROS stays importable through PYTHONPATH.
POLICY_RUNTIME = Path.home() / '.ros/lekiwi/lerobot-venv/bin/python'

CPU_PROCESSORS = {'device_processor': {'device': 'cpu'}}


def processor_overrides(path, post=False):
    """CPU device, plus the checkpoint's own backbone tokenizer so loading it fetches nothing."""
    overrides = dict(CPU_PROCESSORS)
    backbone = Path(path) / 'vlm'
    if not post and backbone.is_dir():
        overrides['tokenizer_processor'] = {'tokenizer_name': str(backbone)}
    return overrides

# Chunks in a row that may miss the control age limit before the run fails.
MAX_CONSECUTIVE_LATE = 3

# How long the arm controller has to answer a chunk, and to report a canceled chunk terminal.
ARM_ANSWER_SEC = 5.0
ARM_TERMINAL_STATUSES = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)

# Base re-publishes per second while a chunk runs: the mux drops a manual command after its
# 0.25 s timeout, so a skill recorded below 4 Hz still has to be republished.
BASE_PUBLISH_HZ = 10.0


class ArmStopUnconfirmed(RuntimeError):
    """The arm controller never reported the chunk terminal, so the arm may still be moving."""


def rgb_pixels(message):
    # cv_bridge is built against NumPy 1 and the policy environment uses NumPy 2.
    if message.encoding not in ('rgb8', 'bgr8') or message.is_bigendian or message.step < message.width * 3:
        raise RuntimeError(f'unsupported camera encoding {message.encoding}')
    image = np.frombuffer(bytes(message.data), np.uint8).reshape(message.height, message.step)
    image = image[:, :message.width * 3].reshape(message.height, message.width, 3)
    return np.ascontiguousarray(image[..., ::-1] if message.encoding == 'bgr8' else image)


class LeRobotPolicy:
    """A trained LeRobot policy with its saved normalization, loaded from a verified checkpoint."""

    def __init__(self, path):
        # Everything the policy needs is in the verified checkpoint; nothing is fetched while loading it.
        os.environ['HF_HUB_OFFLINE'] = '1'
        try:
            import torch
            from lerobot.configs.policies import PreTrainedConfig
            from lerobot.policies.factory import get_policy_class, make_pre_post_processors
        except ImportError as error:
            raise RuntimeError(f'LeRobot is not importable by {sys.executable}; '
                               'run scripts/install-lerobot-export.sh') from error
        # Checkpoints record the training device (cuda on the cluster); the compute host runs on CPU.
        config = PreTrainedConfig.from_pretrained(path)
        config.device = 'cpu'
        # A task-conditioned checkpoint carries the backbone's configuration and tokenizer beside its
        # weights; the fine-tuned VLM is in model.safetensors, so nothing is fetched while loading it.
        backbone = Path(path) / 'vlm'
        if backbone.is_dir():
            config.vlm_model_name = str(backbone)
            config.load_vlm_weights = False
        if getattr(config, 'pretrained_backbone_weights', None):
            # The checkpoint's state dict replaces the backbone, so torchvision's download would only fetch
            # unpinned weights from the network before they are overwritten.
            config.pretrained_backbone_weights = None
        self.torch = torch
        self.task_conditioned = config.type in TASK_CONDITIONED_POLICIES
        self.policy = get_policy_class(config.type).from_pretrained(path, config=config).eval()
        self.pre, self.post = make_pre_post_processors(
            self.policy.config, pretrained_path=str(path), preprocessor_overrides=processor_overrides(path),
            postprocessor_overrides=processor_overrides(path, post=True))
        self.image_shapes = {name: tuple(feature.shape) for name, feature in self.policy.config.input_features.items()
                             if name.startswith('observation.images.')}

    def reset(self):
        self.policy.reset()

    def chunk(self, state, images, task):
        import cv2
        observation = {'observation.state': self.torch.tensor(state, dtype=self.torch.float32), 'task': task}
        for camera, pixels in images.items():
            key = f'observation.images.{camera}'
            channels, height, width = self.image_shapes[key]
            resized = cv2.resize(pixels, (width, height)) if pixels.shape[:2] != (height, width) else pixels
            observation[key] = self.torch.from_numpy(resized).permute(2, 0, 1).float() / 255.0
        with self.torch.inference_mode():
            actions = self.post(self.policy.predict_action_chunk(self.pre(observation)))
        return np.asarray(actions[0].cpu())


class SkillRunner(Node):
    def __init__(self, policy_factory=LeRobotPolicy, **kwargs):
        super().__init__('skill_runner', **kwargs)
        self.declare_parameter('registry_file', '')
        self.declare_parameter('artifact_directory', '')
        self.declare_parameter('allow_experimental', False)
        self.declare_parameter('max_observation_age_sec', .5)
        self.declare_parameter('base_command_topic', '/cmd_vel_skill')
        self.declare_parameter('base_odometry_topic', '/wheel/odometry')
        self.declare_parameter('base_stop_sec', .5)
        reject_parameter_changes(self, ['registry_file', 'artifact_directory', 'allow_experimental',
                                        'max_observation_age_sec', 'base_command_topic', 'base_odometry_topic',
                                        'base_stop_sec'])
        self._registry = load_registry(self.get_parameter('registry_file').value or None,
                                       self.get_parameter('artifact_directory').value or None)
        self._experimental = self.get_parameter('allow_experimental').value
        self._max_age = self.get_parameter('max_observation_age_sec').value
        if not 0 < self._max_age <= 2:
            raise ValueError('max_observation_age_sec must be in (0, 2]')
        self._base_stop_sec = self.get_parameter('base_stop_sec').value
        if not 0 < self._base_stop_sec <= 5:
            raise ValueError('base_stop_sec must be in (0, 5]')
        self._policy_factory, self._policies = policy_factory, {}
        # A chunk computed from an observation older than max_observation_age_sec never moves the arm.
        self._budget = LatencyBudget('skill_control', self._max_age)
        self._lock, self._busy, self._uncertain_goal = threading.Lock(), False, None
        self._motion = ObservationMotion()
        self._joints, self._images = None, {}
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10, callback_group=group)
        self.create_subscription(Odometry, self.get_parameter('base_odometry_topic').value, self._odometry,
                                 qos_profile_sensor_data, callback_group=group)
        sources = camera_sources()
        for camera in sorted({camera for skill in self._registry.values() for camera in skill.cameras}):
            self.create_subscription(Image, sources[camera]['image_topic'],
                                     lambda message, name=camera: self._image(name, message),
                                     qos_profile_sensor_data, callback_group=group)
        self._arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
                                 callback_group=group)
        # The mux grants this stream when a skill holds the base. It uses the same motion
        # permission and collision-monitor path as navigation and teleoperation.
        self._base = self.create_publisher(Twist, self.get_parameter('base_command_topic').value, 10)
        self._server = ActionServer(self, RunSkill, '/robot/skills/run', self._execute, goal_callback=self._accept,
                                    cancel_callback=lambda _goal: CancelResponse.ACCEPT, callback_group=group)
        self._stop_receipts = ExecutionStops(self, '/robot/skills/run', group)
        self._diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1., self._health, callback_group=group)

    def _health(self):
        message = DiagnosticArray(status=[self._budget.status()])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics.publish(message)

    def destroy_node(self):
        # rclpy Node.destroy_node does not destroy action waitables.
        self._server.destroy()
        self._arm.destroy()
        return super().destroy_node()

    def catalog(self):
        return catalog(self._registry, self._experimental)

    def _joint_state(self, message):
        with self._lock:
            self._joints = message

    def _odometry(self, message):
        with self._lock:
            self._motion.odom(message)

    def _image(self, camera, message):
        with self._lock:
            self._images[camera] = message

    def _admitted(self, request):
        skill = self._registry.get(request.skill_id)
        if skill is None:
            raise ValueError('unknown skill')
        if request.acquisition and not self._experimental:
            raise ValueError('the acquisition launch profile is required')
        if skill.status != 'qualified' and not request.acquisition:
            raise ValueError('skill is experimental; only an acquisition protocol may run it')
        if request.version != skill.version or request.artifact_sha256 != skill.artifact_sha256:
            raise ValueError('requested skill version or artifact differs from the registered implementation')
        return skill, skill_parameters(skill, request.parameters_json)

    def _accept(self, request):
        try:
            self._admitted(request)
        except ValueError as error:
            self.get_logger().warn(f'Rejecting skill {request.skill_id!r}: {error}')
            return GoalResponse.REJECT
        with self._lock:
            if self._uncertain_goal is not None:
                self.get_logger().warn('Rejecting skill: a previous run left an unconfirmed motion stop')
                return GoalResponse.REJECT
            if self._busy:
                self.get_logger().warn('Rejecting skill: another skill owns the arm')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    @staticmethod
    def _stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _age(self, message):
        return self._now() - self._stamp(message)

    def _observation(self, skill):
        """Measured joints, camera pixels and the stamp (s) of the oldest input they came from."""
        with self._lock:
            joints, images = self._joints, {camera: self._images.get(camera) for camera in skill.cameras}
        if joints is None or not 0 <= self._age(joints) <= self._max_age:
            raise RuntimeError('joint state is missing or stale')
        measured = dict(zip(joints.name, joints.position))
        if set(ARM_JOINTS) - set(measured):
            raise RuntimeError('joint state lacks arm joints')
        pixels, oldest = {}, self._stamp(joints)
        for camera, message in images.items():
            if message is None or not 0 <= self._age(message) <= self._max_age:
                raise RuntimeError(f'{camera} image is missing or stale')
            pixels[camera] = rgb_pixels(message)
            oldest = min(oldest, self._stamp(message))
        self._budget.record('sensor_age', self._now() - oldest)
        return measured, pixels, oldest

    def _wait(self, future, timeout, goal_handle=None):
        deadline = time.monotonic() + timeout
        while not future.done():
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return None
            if time.monotonic() >= deadline or not rclpy.ok(context=self.context):
                raise TimeoutError('arm controller did not answer in time')
            time.sleep(.02)
        return future.result()

    def _stop_chunk(self, handle, outcome, goal_id):
        """Cancel one arm goal and wait for its terminal status: only that proves the arm stopped."""
        try:
            self._wait(handle.cancel_goal_async(), ARM_ANSWER_SEC)
            result = self._wait(outcome, ARM_ANSWER_SEC)
        except (RuntimeError, OSError) as error:
            outcome.add_done_callback(lambda done: self._late_arm_stop(done, goal_id))
            raise ArmStopUnconfirmed('the arm controller did not confirm that the chunk stopped') from error
        if result.status not in ARM_TERMINAL_STATUSES or result.result.error_code == STOP_UNCONFIRMED:
            raise ArmStopUnconfirmed('the arm controller no longer knows the chunk it was executing')

    def _cancel_late(self, sending, goal_id):
        # A chunk answered after the run gave up on it must not start moving the arm.
        if sending.cancelled():
            return
        try:
            handle = sending.result()
            if not handle.accepted:
                self._record_arm_stop(goal_id)
                return
            handle.get_result_async().add_done_callback(lambda done: self._late_arm_stop(done, goal_id))
            handle.cancel_goal_async()
        except (RuntimeError, OSError) as error:
            self.get_logger().error(f'late arm cancellation could not be confirmed: {error}')

    def _late_arm_stop(self, future, goal_id):
        if future.cancelled():
            return
        try:
            response = future.result()
            if response.status in ARM_TERMINAL_STATUSES and response.result.error_code != STOP_UNCONFIRMED:
                self._record_arm_stop(goal_id)
        except (RuntimeError, OSError) as error:
            self.get_logger().error(f'late arm stop is unconfirmed: {error}')

    def _record_arm_stop(self, goal_id):
        with self._lock:
            self._stop_receipts.record(goal_id, arm_stopped=True)
            if self._uncertain_goal == goal_id and self._stop_receipts.confirmed(goal_id, 'base_stopped'):
                self._uncertain_goal = None

    def _publish_base(self, row):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = row
        try:
            self._base.publish(message)
            return True
        except RuntimeError:
            # ROS invalidates publishers before a spinning executor observes SIGINT.
            return False

    def _stream_base(self, skill, rows, stop):
        """Publish one chunk's base rows at the mux's freshness rate until the arm chunk ends."""
        started, deadline = time.monotonic(), time.monotonic() + len(rows) / skill.fps
        period = min(1. / skill.fps, 1. / BASE_PUBLISH_HZ)
        while not stop.is_set() and time.monotonic() < deadline:
            index = min(int((time.monotonic() - started) * skill.fps), len(rows) - 1)
            if not self._publish_base(rows[index]):
                return
            stop.wait(min(period, max(0., deadline - time.monotonic())))
        self._publish_base((0., 0., 0.))

    def _settle_base(self):
        """Hold zero through the mux and prove the base stationary from newer measured odometry."""
        started = time.monotonic()
        since = self._now()
        held_until = started + self._base_stop_sec
        while time.monotonic() < held_until + 1.0:
            if not self._publish_base((0., 0., 0.)):
                return False
            if time.monotonic() >= held_until:
                with self._lock:
                    if self._motion.stationary(self._now(), since=since):
                        return True
            time.sleep(1 / BASE_PUBLISH_HZ)
        return False

    def _send_chunk(self, skill, rows, goal_handle, on_started=None):
        """Execute one chunk to its terminal status; False when the run was canceled and the arm stopped."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        for index, row in enumerate(rows, 1):
            point = JointTrajectoryPoint(positions=[row[name] for name in ARM_JOINTS])
            seconds = index / skill.fps
            point.time_from_start.sec, point.time_from_start.nanosec = int(seconds), int(seconds % 1 * 1e9)
            goal.trajectory.points.append(point)
        sent = time.monotonic()
        parent_id = bytes(goal_handle.goal_id.uuid)
        if not goal_handle.request.acquisition:
            goal.trajectory.header.frame_id = SKILL_SCOPE_PREFIX + parent_id.hex()
        sending = None
        try:
            sending = self._arm.send_goal_async(goal)
            handle = self._wait(sending, ARM_ANSWER_SEC)
        except (RuntimeError, OSError) as error:
            if sending is not None:
                sending.add_done_callback(lambda done: self._cancel_late(done, parent_id))
            raise ArmStopUnconfirmed('the arm controller did not answer the chunk; it may still execute it') from error
        if not handle.accepted:
            raise RuntimeError('arm controller rejected the chunk (disarmed, no permission or invalid targets)')
        try:
            outcome = handle.get_result_async()
        except (RuntimeError, OSError) as error:
            try:
                handle.cancel_goal_async()
            except (RuntimeError, OSError) as cancel_error:
                self.get_logger().error(f'canceling the accepted arm chunk failed: {cancel_error}')
            raise ArmStopUnconfirmed('cannot obtain the terminal result of the accepted arm chunk') from error
        try:
            if on_started is not None:
                # The base follows an accepted arm chunk.
                on_started()
            result = self._wait(outcome, len(rows) / skill.fps + ARM_ANSWER_SEC, goal_handle)
        except (RuntimeError, OSError) as error:
            self._stop_chunk(handle, outcome, parent_id)
            raise RuntimeError(f'arm chunk execution failed: {error}; it was canceled and the arm stopped') from error
        if result is None:
            self._stop_chunk(handle, outcome, parent_id)
            return False
        self._budget.record('execution', time.monotonic() - sent)
        if result.status not in ARM_TERMINAL_STATUSES or result.result.error_code == STOP_UNCONFIRMED:
            self._stop_chunk(handle, outcome, parent_id)
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f'arm chunk failed: {result.result.error_string or result.result.error_code}')
        return True

    def _execute(self, goal_handle):
        request, started, chunks, late, consecutive = goal_handle.request, time.monotonic(), 0, 0, 0
        goal_id = bytes(goal_handle.goal_id.uuid)
        result, detail, last, stopped, base_ok = RunSkill.Result(), '', None, True, True
        try:
            skill, parameters = self._admitted(request)
            identity = (skill.skill_id, skill.version, skill.artifact_sha256)
            policy = self._policies.get(identity)
            if policy is None:
                policy = self._policies[identity] = self._policy_factory(verify_artifact(skill))
            if skill.parameters and not policy.task_conditioned:
                raise ValueError('skill declares parameters but its policy type is not task-conditioned')
            policy.reset()
            # The duration limit bounds motion; loading the policy on first use must not consume it.
            motion_started = time.monotonic()
            task = conditioning(skill.task, parameters)
            while time.monotonic() - motion_started < skill.max_duration_sec:
                if goal_handle.is_cancel_requested:
                    raise InterruptedError
                measured, images, observed = self._observation(skill)
                computing = time.monotonic()
                chunk = policy.chunk([measured[name] for name in ARM_JOINTS], images, task)
                self._budget.record('inference', time.monotonic() - computing)
                if not self._budget.fresh(self._now() - observed):
                    # Too late for control: the arm has moved on since this observation. Observe again,
                    # and stop when the policy cannot keep up instead of idling through the run.
                    late, consecutive = late + 1, consecutive + 1
                    if consecutive >= MAX_CONSECUTIVE_LATE:
                        raise RuntimeError('policy chunks repeatedly arrived after max_observation_age_sec')
                    continue
                consecutive = 0
                # A chunk never outlasts the duration limit: only the steps that still fit are sent.
                remaining = skill.max_duration_sec - (time.monotonic() - motion_started)
                rows = arm_targets(skill, measured, chunk)[:max(0, int(remaining * skill.fps))]
                if not rows:
                    break
                base_rows = base_targets(skill, chunk)[:len(rows)]
                stop, stream = threading.Event(), None

                def start_base(base_rows=base_rows, stop=stop):
                    nonlocal stream, base_ok
                    if base_rows:
                        worker = threading.Thread(target=self._stream_base, args=(skill, base_rows, stop), daemon=True)
                        worker.start()
                        stream = worker
                        base_ok = False
                try:
                    if not self._send_chunk(skill, rows, goal_handle, start_base):
                        raise InterruptedError
                except ArmStopUnconfirmed:
                    stopped = False
                    raise
                finally:
                    if stream is not None:
                        stop.set()
                        stream.join(ARM_ANSWER_SEC)
                        settled = self._settle_base()
                        base_ok = not stream.is_alive() and settled
                if not base_ok:
                    raise RuntimeError('measured base stop unconfirmed after publishing zero')
                chunks, last = chunks + 1, rows[-1]
                goal_handle.publish_feedback(RunSkill.Feedback(
                    stage='executing', chunks_executed=chunks, elapsed_sec=time.monotonic() - started))
            if late and not chunks:
                raise RuntimeError('every policy chunk arrived after max_observation_age_sec')
            result.outcome = 'finished'
            goal_handle.succeed()
        except InterruptedError:
            if base_ok:
                result.outcome, detail = 'canceled', 'canceled before the run finished'
                goal_handle.canceled()
            else:
                result.outcome, detail = 'failed', 'measured base stop unconfirmed after cancellation'
                goal_handle.abort()
        except (RuntimeError, ValueError, OSError) as error:
            result.outcome, detail = 'failed', str(error)
            if not stopped:
                self.get_logger().error(f'Skill {request.skill_id!r} ended without a confirmed arm stop: {error}')
            goal_handle.abort()
        finally:
            skill = self._registry.get(request.skill_id)
            result.detail = detail
            result.result_json = json.dumps({
                'skill_id': request.skill_id, 'version': skill.version if skill else None,
                'artifact_sha256': skill.artifact_sha256 if skill else None, 'chunks_executed': chunks,
                'elapsed_sec': time.monotonic() - started, 'last_targets': last, 'late_chunks': late,
                # False: the arm controller never reported the last chunk terminal; the arm may still be moving.
                'arm_stopped': stopped,
                # False: the base stream, zero command or measured stop lacked confirmation.
                'base_stopped': base_ok,
                'verification': 'not performed by the runner'}, sort_keys=True)
            state = {'finished': 'succeeded', 'canceled': 'canceled', 'failed': 'failed'}.get(result.outcome, '')
            with self._lock:
                self._stop_receipts.record(goal_id, finished=True, native_state=state, result=result,
                                           arm_stopped=stopped, base_stopped=base_ok)
                if not self._stop_receipts.confirmed(goal_id, 'arm_stopped', 'base_stopped'):
                    self._uncertain_goal = goal_id
                self._busy = False
        return result


def use_policy_runtime():
    """Re-exec in the LeRobot environment when it exists; torch loads only with the first policy."""
    if POLICY_RUNTIME.is_file() and Path(sys.prefix) != POLICY_RUNTIME.parent.parent:
        os.execve(POLICY_RUNTIME, [str(POLICY_RUNTIME), str(Path(sys.argv[0]).resolve()), *sys.argv[1:]],
                  {**os.environ, 'PYTHONNOUSERSITE': '1'})


def main(args=None):
    use_policy_runtime()
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = SkillRunner()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
