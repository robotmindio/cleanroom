#!/usr/bin/env python3
"""Collect the object detector's exactly synchronized image, detections and operating point."""

import base64
from collections import deque
import json
import math
from pathlib import Path
import sqlite3
import time

import message_filters
from cv_bridge import CvBridgeError
import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
from nav_msgs.msg import Odometry
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray

from lekiwi_rmf.object_observations import ObservationEpochChanged, ObservationStore, abstentions, observation, valid_id
from lekiwi_rmf.object_geometry import ObjectGeometry
from lekiwi_rmf.object_cameras import camera_bindings
from lekiwi_rmf.observation_motion import ObservationMotion
from lekiwi_rmf.spatial_anchors import SCHEMA as SPATIAL_SCHEMA, Transform, valid_ref
from lekiwi_rmf.object_recognition import model_spec, open_vocabulary, recognition_identity, reject_parameter_changes
from lekiwi_rmf.perception_profiles import recorded_profile
from lekiwi_rmf.perception_query import capture_quality_usable, recorded_query
from lekiwi_rmf.search_evidence import parse_profile
from lekiwi_rmf.coverage_search import normalize_label
from lekiwi_rmf.msg import PerceptionOperatingPoint
from lekiwi_rmf.srv import GetObservationEvidence, QueryObservations, PinObservationEvidence, PrepareObservationEvidence


# Depth and CameraInfo pair with a capture stamped within this long of them.
DEPTH_PAIRING_SEC = .05


def bounded_json(text, name, limit=65536):
    if len(text.encode()) > limit:
        raise ValueError(f'frame {name} exceeds {limit} bytes')
    try:
        return json.loads(text)
    except (ValueError, RecursionError) as error:
        raise ValueError(f'frame {name} is not JSON') from error


class RecentMessages:
    """A stream's messages stamped within `seconds` of its newest one, whatever the stream's rate."""

    # Bounds memory on a fast stream; a capture older than what is held abstains as out of sync.
    LIMIT = 1024

    def __init__(self, seconds):
        self._span, self._messages = round(seconds * 1e9), deque(maxlen=self.LIMIT)

    def add(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if self._messages and stamp < self._messages[-1][0] - self._span:
            self._messages.clear()  # The clock went back; the old window can never pair again.
        self._messages.append((stamp, message))
        while self._messages[0][0] < stamp - self._span:
            self._messages.popleft()

    def nearest(self, stamp, tolerance):
        """The message stamped closest to `stamp` (nanoseconds) within `tolerance`, or None."""
        distance, message = min(((abs(held - stamp), message) for held, message in self._messages),
                                key=lambda item: item[0], default=(None, None))
        return message if message is not None and distance <= tolerance else None


class ObjectObservations(Node):
    def __init__(self, **kwargs):
        super().__init__('object_observations', **kwargs)
        suffix = f'_{self.context.get_domain_id()}'
        if self.get_parameter('use_sim_time').value:
            suffix += '_sim'
        self.declare_parameter('database_path', str(Path.home() / f'.ros/lekiwi/observations{suffix}.sqlite3'))
        for name, value in {'camera_ids': ['front'], 'camera_profiles_file': '', 'max_source_age_sec': 2.0,
                            'max_records': 100000, 'max_bytes': 2 * 1024**3, 'retention_sec': 7 * 86400.0}.items():
            self.declare_parameter(name, value)
        self._bindings = camera_bindings(self.get_parameter('camera_ids').value,
                                        self.get_parameter('camera_profiles_file').value or None)
        self.declare_parameter('model_name', 'yolox')
        self.declare_parameter('fallback_model_name', '')
        reject_parameter_changes(self, ['database_path', 'camera_ids', 'camera_profiles_file',
                                        'max_source_age_sec', 'max_records', 'max_bytes', 'retention_sec',
                                        'model_name', 'fallback_model_name'])
        name = self.get_parameter('model_name').value
        # Each detector output topic is bound to exactly one recognizer identity, computed here from the
        # same tracked model and runtime as the detector; every frame carries the profile (and an open
        # recognizer's query) it ran under on a third, exactly synchronized topic.
        self._roles = {'': (recognition_identity(name)[0], open_vocabulary(name), model_spec(name)['backend'])}
        fallback = self.get_parameter('fallback_model_name').value
        if fallback:
            self._roles['/fallback'] = (recognition_identity(fallback)[0], open_vocabulary(fallback),
                                        model_spec(fallback)['backend'])
        self._transforms = Buffer()
        self._listener = TransformListener(self._transforms, self)
        self._map_context = {'ready': False}
        self._closed_labels = {}
        self.create_subscription(String, '/robot/perception/profile', self._record_catalogues,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/robot/map_context', self._map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Recent map revisions, so a capture takes the revision its TF was solved in, not a later one.
        self._spatial = deque(maxlen=16)
        self.create_subscription(String, '/robot/spatial/revision', self._spatial_revision,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._motion = ObservationMotion()
        self.create_subscription(Odometry, '/wheel/odometry', self._motion.odom, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._motion.joint, qos_profile_sensor_data)
        self._age = self.get_parameter('max_source_age_sec').value
        if not 0 < self._age <= 10:
            raise ValueError('max_source_age_sec must be within (0,10]')
        self._streams = {}
        for name, binding in self._bindings.items():
            geometry = ObjectGeometry(binding['calibration_file'])
            if geometry.calibration and (geometry.calibration['camera_id'] != name or
                                         geometry.calibration['optical_frame'] != binding['optical_frame']):
                raise ValueError('calibration identity differs from tracked camera binding')
            if (geometry.sha256 or '') != binding['calibration_sha256']:
                raise ValueError('camera calibration changed during startup')
            stream = {'last': 0., 'stamp': 0, 'reason': 'waiting for synchronized image/detections',
                      'geometry': geometry, 'depth': None, 'info': None}
            if binding['depth_topic']:
                for key, kind, topic in [('depth', Image, binding['depth_topic']),
                                         ('info', CameraInfo, binding['camera_info_topic'])]:
                    # A capture is paired within DEPTH_PAIRING_SEC of its stamp until it leaves the
                    # freshness window, so that span of the stream is retained at whatever rate it runs.
                    stream[key] = RecentMessages(self._age + 2 * DEPTH_PAIRING_SEC)
                    self.create_subscription(kind, topic, stream[key].add, qos_profile_sensor_data)
            self._streams[name] = stream
        models = [model for model, _, _ in self._roles.values()]
        if len(set(models)) != len(models):
            raise ValueError('the primary and fallback recognizers need distinct identities')
        self._store = ObservationStore(self.get_parameter('database_path').value,
            max_records=self.get_parameter('max_records').value, max_bytes=self.get_parameter('max_bytes').value,
            retention_sec=self.get_parameter('retention_sec').value)
        self._events = self.create_publisher(String, '/robot/observations/events', 10)
        self._synchronizers = []
        for name, binding in self._bindings.items():
            for suffix, role in self._roles.items():
                sources = [message_filters.Subscriber(self, Image, binding['prefix'] + suffix + '/source_image',
                                                      qos_profile=qos_profile_sensor_data),
                           message_filters.Subscriber(self, Detection2DArray, binding['prefix'] + suffix + '/detections',
                                                      qos_profile=qos_profile_sensor_data),
                           message_filters.Subscriber(self, PerceptionOperatingPoint,
                                                      binding['prefix'] + suffix + '/operating_point',
                                                      qos_profile=qos_profile_sensor_data)]
                sync = message_filters.TimeSynchronizer(sources, 2)
                sync.registerCallback(lambda image, found, point, camera=name, role=role:
                                      self._capture(image, found, camera, role, point))
                self._synchronizers.append(sync)
        self.create_service(QueryObservations, '/robot/observations/query', self._query)
        self.create_service(GetObservationEvidence, '/robot/observations/evidence', self._evidence)
        self.create_service(PinObservationEvidence, '/robot/observations/pin', self._pin)
        self.create_service(PrepareObservationEvidence, '/robot/observations/prepare', self._prepare)
        self.create_service(Trigger, '/robot/observations/status', self._status)

    def _operating_point(self, image, point, role):
        """The frame's own operating point, accepted only if it is the role's recognizer and canonical."""
        model, queried, backend = role
        if point.header != image.header:
            raise ValueError('frame operating point differs from the capture header')
        if point.model_sha256 != model:
            raise ValueError('frame operating point names another recognizer')
        profile = recorded_profile(bounded_json(point.profile_json, 'profile'), backend)
        if queried != bool(point.query_json):
            raise ValueError('frame query does not match the recognizer vocabulary')
        query = recorded_query(bounded_json(point.query_json, 'query')) if queried else None
        if not valid_id(point.input_sha256):
            raise ValueError('frame operating point lacks its input artifact digest')
        extras = bounded_json(point.detections_json or '[]', 'detection evidence')
        run = bounded_json(point.run_json, 'provider run', 4096) if point.run_json else None
        if run is not None and (not isinstance(run, dict) or set(run) - {'run_id', 'inference_id', 'proposals'}):
            raise ValueError('frame provider run reference is malformed')
        degraded = None
        if point.degraded_reason:
            degraded = {'reason': 'provider_unavailable', 'detail': point.degraded_reason[:512]}
        return query, profile, extras, run, degraded, point.input_sha256

    def _capture(self, image, detections, camera, role, point):
        stream = self._streams[camera]
        started = time.monotonic()
        stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 10**9
        try:
            if not 0 <= age <= self._age:
                raise ValueError('capture timestamp is stale or in the future')
            if image.header.frame_id != self._bindings[camera]['optical_frame']:
                raise ValueError('capture frame differs from tracked camera binding')
            query, profile, extras, run, degraded, input_sha256 = self._operating_point(image, point, role)
            record, jpeg = observation(image, detections, role[0], camera, query, profile=profile, extras=extras,
                                       quality_limits=self._bindings[camera]['input_quality'],
                                       run=run, degraded=degraded, input_sha256=input_sha256)
            record['camera_sha256'] = self._bindings[camera]['sha256']
            record['stationary'] = self._motion.stationary(stamp / 1e9, self._bindings[camera]['mount'] == 'arm')
            record['clock_domain'] = 'ros_sim_time' if self.get_parameter('use_sim_time').value else 'ros_system_time'
            record['ros_domain_id'] = self.context.get_domain_id()
            def nearest(recent):
                return None if recent is None else recent.nearest(stamp, DEPTH_PAIRING_SEC * 1e9)
            stream['geometry'].ground(record, image, nearest(stream['depth']), nearest(stream['info']),
                                  self._transforms, self._map_context)
            record['map_pose'], reason = self._map_pose(image.header)
            if reason:
                record['map_pose_unavailable_reason'] = reason
            abstentions(record, query)
            source_age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if not 0 <= source_age <= self._age:
                raise ValueError('observation expired during ingestion')
            sequence = self._store.put(record, jpeg)
            stream.update(ingestion_sec=time.monotonic() - started, source_age_at_ingest_sec=source_age)
        except (ValueError, RuntimeError, OSError, sqlite3.Error, CvBridgeError, cv2.error) as error:
            stream['reason'] = str(error)
            self.get_logger().warning(f'observation rejected: {error}', throttle_duration_sec=5)
            return
        stream.update(last=time.monotonic(), stamp=stamp, reason='', usable=capture_quality_usable(record))
        self._events.publish(String(data=json.dumps({'schema': 1, 'observation_id': record['id'], 'sequence': sequence})))

    def _readiness(self):
        now, stamp_now = time.monotonic(), self.get_clock().now().nanoseconds
        result = {}
        for name, stream in self._streams.items():
            age = (stamp_now - stream['stamp']) / 1e9
            ready = bool(stream['last'] and now - stream['last'] <= self._age and
                         0 <= age <= self._age and not stream['reason'])
            result[name] = {'ready': ready, 'reason': stream['reason'] or ('' if ready else 'observation stream stale'),
                            'evidence_ready': ready and stream.get('usable') is True,
                            'ingestion_sec': stream.get('ingestion_sec'),
                            'source_age_at_ingest_sec': stream.get('source_age_at_ingest_sec'), 'source_age_sec': age}
        return result

    def _status(self, _request, response):
        streams = self._readiness()
        response.success = all(value['ready'] for value in streams.values())
        response.message = json.dumps({'streams': streams}, allow_nan=False)
        return response

    def _map(self, message):
        try:
            if len(message.data.encode()) > 4096:
                raise ValueError('map context exceeds 4096 bytes')
            value = json.loads(message.data)
            if not isinstance(value, dict) or type(value.get('ready')) is not bool:
                raise ValueError('invalid map context')
            if value['ready'] and (not valid_id(value.get('map_id')) or not isinstance(value.get('epoch'), str) or len(value['epoch']) != 32 or any(c not in '0123456789abcdef' for c in value['epoch'])):
                raise ValueError('invalid approved map identity')
            if value['ready'] and (type(value.get('started_at')) not in (int, float) or not math.isfinite(value['started_at']) or value['started_at'] <= 0):
                raise ValueError('map context requires its activation timestamp')
            self._map_context = value
        except (ValueError, TypeError, RecursionError):
            self._map_context = {'ready': False, 'reason': 'invalid map context'}

    def _spatial_revision(self, message):
        try:
            value = json.loads(message.data)
            if (not isinstance(value, dict) or value.get('schema') != SPATIAL_SCHEMA
                    or not all(valid_ref(value.get(key)) for key in ('site_ref', 'map_ref', 'revision'))
                    or type(value.get('created_at_unix_sec')) not in (int, float)
                    or not isinstance(value.get('session'), dict) or not valid_ref(value['session'].get('session'))):
                raise ValueError('invalid spatial revision')
        except (ValueError, TypeError, RecursionError):
            self.get_logger().warning('spatial revision rejected', throttle_duration_sec=10)
            return
        if self._spatial and value['session']['session'] != self._spatial[-1]['session']['session']:
            self._spatial.clear()  # A new localization session never inherits the old session's corrections.
        self._spatial.append(value)

    def _map_pose(self, header):
        """Capture-time ``T_map_camera`` with the map revision it was solved in."""
        stamp = header.stamp.sec + header.stamp.nanosec / 1e9
        revisions = [value for value in self._spatial if value['created_at_unix_sec'] <= stamp]
        if not revisions:
            return None, 'no_map_revision_at_capture'
        revision = revisions[-1]
        if revision['session'].get('map_ref') is None:
            return None, 'not_localized'
        try:
            transform = self._transforms.lookup_transform('map', header.frame_id, Time.from_msg(header.stamp))
        except TransformException:
            return None, 'historical_transform_unavailable'
        t, q = transform.transform.translation, transform.transform.rotation
        try:
            pose = Transform.create([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        except ValueError:
            return None, 'invalid_map_transform'
        return {'schema': SPATIAL_SCHEMA, 'site_ref': revision['site_ref'], 'map_ref': revision['map_ref'],
                'revision': revision['revision'], 'localization_session': revision['session']['session'],
                'frame_id': 'map', 'child_frame_id': header.frame_id, 'pose': pose.to_dict(),
                'source': 'tf_at_capture'}, ''

    def _query(self, request, response):
        try:
            result = self._store.query(request.request_json)
            result['streams'] = self._readiness()
            result['stream_ready'] = all(value['ready'] for value in result['streams'].values())
            result['map_context'] = self._map_context
            response.response_json = json.dumps(result, allow_nan=False)
            response.success = True
        except ObservationEpochChanged as error:
            response.error, response.detail = 'epoch_changed', str(error)
        except ValueError as error:
            response.error, response.detail = 'invalid_query', str(error)
        except (RuntimeError, OSError, sqlite3.Error) as error:
            response.error, response.detail = 'unavailable', str(error)
        return response

    def _record_catalogues(self, message):
        try:
            profile = parse_profile(message.data)
            if profile['cameras'] != {name: binding['sha256'] for name, binding in self._bindings.items()}:
                raise ValueError('detector camera bindings differ from observation bindings')
            active = {model for model, queried, _ in self._roles.values() if not queried}
            self._closed_labels = {
                (item['model_sha256'], item['profile']['revision']): frozenset(map(normalize_label, item['labels']))
                for item in profile['recognizers'] if item['model_sha256'] in active and not item['open_vocabulary']
            }
        except (ValueError, KeyError, TypeError, RecursionError) as error:
            self._closed_labels = {}
            self.get_logger().warning(f'observation catalogues unavailable: {error}', throttle_duration_sec=10)

    def _prepare(self, request, response):
        try:
            streams = self._readiness()
            ready_cameras = {name: self._bindings[name]['sha256']
                             for name, stream in streams.items() if stream['ready']}
            result = self._store.prepare(request.request_json,
                                         ready_cameras=ready_cameras, closed_labels=self._closed_labels)
            result['streams'] = streams
            result['map_context'] = self._map_context
            response.response_json = json.dumps(result, allow_nan=False)
            response.success = True
        except (ValueError, RuntimeError, OSError, sqlite3.Error, KeyError, TypeError, AttributeError) as error:
            response.detail = str(error)
        return response

    def _evidence(self, request, response):
        try:
            data, response.sha256 = self._store.evidence(request.observation_id)
            response.mime_type = 'image/jpeg'
            response.data_base64 = base64.b64encode(data).decode('ascii')
            response.success = True
        except (ValueError, RuntimeError, OSError, sqlite3.Error) as error:
            response.detail = str(error)
        return response

    def _pin(self, request, response):
        try:
            self._store.pin(request.request_json)
            response.success = True
        except (ValueError, RuntimeError, OSError, sqlite3.Error) as error:
            response.detail = str(error)
        return response

    def destroy_node(self):
        self._store.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ObjectObservations()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
