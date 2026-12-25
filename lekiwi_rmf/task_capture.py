"""Current camera frames and their on-demand task artifacts."""

from functools import partial
import hashlib
from pathlib import Path
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import yaml

from lekiwi_rmf.object_cameras import config_directory

CAMERAS = ('front', 'wrist')


class TaskCapture:
    def __init__(self, node, directory):
        self.directory = Path(directory).expanduser()
        self._clock = node.get_clock()
        self._frames = {}
        try:
            profiles = yaml.safe_load((config_directory() / 'object_cameras.yaml').read_text()) or {}
        except (OSError, yaml.YAMLError) as error:
            node.get_logger().warning(f'Using default capture topics: {error}')
            profiles = {}
        for camera in CAMERAS:
            topic = profiles.get(camera, {}).get('image_topic') or f'/camera/{camera}/image_raw'
            node.create_subscription(Image, topic, partial(self._record, camera), qos_profile_sensor_data)

    def _record(self, camera, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if stamp_ns > 0:
            self._frames[camera] = (time.monotonic(), stamp_ns, message)

    def fresh(self, camera, max_age_sec):
        frame = self._frames.get(camera)
        if frame is not None:
            received, stamp_ns, _ = frame
            source_age_ns = self._clock.now().nanoseconds - stamp_ns
            if 0 <= source_age_ns <= max_age_sec * 10**9 and time.monotonic() - received <= max_age_sec:
                return frame
        return None

    def save(self, identifier, camera, label, frame):
        import cv2
        from cv_bridge import CvBridge

        _, stamp_ns, message = frame
        image = CvBridge().imgmsg_to_cv2(message, desired_encoding='bgr8')
        self.directory.mkdir(parents=True, exist_ok=True)
        suffix = f'-{label}' if label else ''
        path = self.directory / f'{identifier}{suffix}.jpg'
        if not cv2.imwrite(str(path), image):
            raise RuntimeError(f'could not write {path}')
        return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'stamp': stamp_ns / 10**9, 'camera': camera}
