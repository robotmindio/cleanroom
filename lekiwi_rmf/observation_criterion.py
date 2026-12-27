"""One camera observation criterion for skill trials and authoritative readback."""

import json
import math

from lekiwi_rmf.perception_query import capture_quality_usable, label_key, observation_query_labels

PREDICATE_FIELDS = {'label', 'present', 'min_score', 'camera_id', 'region', 'volume', 'min_observations'}


def success_predicate(text):
    """What must be observed after a successful run, stated by the evaluator, never by the skill."""
    value = json.loads(text) if isinstance(text, str) else text
    if not isinstance(value, dict) or set(value) - PREDICATE_FIELDS or not isinstance(value.get('label'), str) \
            or not 1 <= len(value['label']) <= 128 or not label_key(value['label']):
        raise ValueError(f'success predicate needs a label and only {sorted(PREDICATE_FIELDS)}')
    predicate = {'label': value['label'], 'present': value.get('present', True), 'min_score': value.get('min_score', .5),
                 'camera_id': value.get('camera_id'), 'region': value.get('region'),
                 'min_observations': value.get('min_observations', 3)}
    if type(predicate['present']) is not bool or type(predicate['min_score']) not in (int, float) \
            or not 0 <= predicate['min_score'] <= 1:
        raise ValueError('present must be boolean and min_score in [0, 1]')
    if type(predicate['min_observations']) is not int or not 1 <= predicate['min_observations'] <= 20:
        raise ValueError('min_observations must be an integer in 1..20')
    region = predicate['region']
    if region is not None and (not isinstance(region, list) or len(region) != 4
                               or any(type(item) not in (int, float) for item in region)
                               or not 0 <= region[0] < region[2] <= 1 or not 0 <= region[1] < region[3] <= 1):
        raise ValueError('region is [x0, y0, x1, y1] in normalized image coordinates')
    volume = value.get('volume')
    if volume is not None:
        if (not isinstance(volume, dict) or set(volume) != {'frame', 'min', 'max'} or volume['frame'] not in ('camera', 'map')
                or any(not isinstance(volume[key], list) or len(volume[key]) != 3
                       or any(type(item) not in (int, float) or not math.isfinite(item) for item in volume[key])
                       for key in ('min', 'max'))
                or any(low >= high for low, high in zip(volume['min'], volume['max']))):
            raise ValueError('volume is {"frame": "camera"|"map", "min": [x, y, z], "max": [x, y, z]} in metres')
        # Only present when stated, so the digest of a protocol without a volume is unchanged.
        predicate['volume'] = volume
    return predicate


def matching(observation, predicate):
    """Detections that satisfy the label, score, image region and volume, and those depth did not ground.

    A detection of the label whose position is unknown can neither be counted inside the volume
    nor ruled out of it.
    """
    found, ungrounded = [], []
    volume = predicate.get('volume')
    for detection in observation.get('detections', []):
        if label_key(detection.get('label', '')) != label_key(predicate['label']) or detection.get('score', 0) < predicate['min_score']:
            continue
        if predicate['region'] is not None:
            x, y, w, h = detection['bbox']
            cx, cy = (x + w / 2) / observation['width'], (y + h / 2) / observation['height']
            x0, y0, x1, y1 = predicate['region']
            if not (x0 <= cx <= x1 and y0 <= cy <= y1):
                continue
        if volume is not None:
            position = detection.get('position') or {}
            xyz = (position.get('map') or {}).get('xyz') if volume['frame'] == 'map' else position.get('xyz')
            if xyz is None:
                ungrounded.append(detection)
                continue
            if not all(low <= item <= high for low, item, high in zip(volume['min'], xyz, volume['max'])):
                continue
        found.append(detection)
    return found, ungrounded


def judge(observations, predicate):
    """Holds only when enough observations exist and every one of them satisfies the predicate."""
    evidence = []
    for observation in observations:
        found, ungrounded = matching(observation, predicate)
        # Absence from a volume is not shown while a detection of the label has no measured position.
        satisfied = bool(found) if predicate['present'] else not found and not ungrounded
        evidence.append({'observation_id': observation['id'], 'camera_id': observation['camera_id'],
                         'stamp': observation['stamp'], 'evidence_sha256': observation['evidence']['sha256'],
                         'matching_detections': found, 'satisfied': satisfied})
    holds = len(evidence) >= predicate['min_observations'] and all(item['satisfied'] for item in evidence)
    return holds, evidence


def qualified_judgment(record, predicate, closed_labels):
    """Attest only a physical capture whose producer could answer this criterion."""
    camera = predicate['camera_id']
    label = label_key(predicate['label'])
    labels = observation_query_labels(record)
    if labels is None:
        profile = record.get('profile')
        if not isinstance(profile, dict):
            return None
        labels = closed_labels.get((record.get('model_sha256'), profile.get('revision')), ())
    if (record.get('clock_domain') != 'ros_system_time' or not capture_quality_usable(record)
            or not record.get('camera_sha256') or label not in labels
            or (camera is not None and record['camera_id'] != camera)):
        return None
    _, (fact,) = judge([record], predicate)
    return {**fact, 'capture_id': record['capture_id']}
