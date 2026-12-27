"""Navigation targets that are not a base pose yet; pure and ROS-free.

A map point (an object's location, a spot on a table) becomes the base pose from which
the robot faces it at a requested distance. The pose is admitted with the explorer's own
checks on the occupancy map: the clearance prefilter and the whole oriented Nav2 footprint
on known free cells. Nav2 still plans and validates the route.
"""

import math

from lekiwi_rmf.exploration import footprint_is_free, known_safe_cells, world_to_cell
from lekiwi_rmf.object_map import SCHEMA as OBJECT_MAP_SCHEMA
from lekiwi_rmf.object_observations import valid_id
from lekiwi_rmf.task_journal import Refused

# The body reaches 0.274 m ahead of its origin; closer than that the point would be under it.
MIN_STANDOFF_M, DEFAULT_STANDOFF_M, MAX_STANDOFF_M = 0.3, 0.6, 3.0
MAX_BEARINGS = 360


class NoStandoff(ValueError):
    """No admissible pose on the standoff circle; ``unmapped`` when part of it is unknown space."""

    def __init__(self, unmapped):
        super().__init__('part of the standoff circle is unmapped' if unmapped
                         else 'every pose on the standoff circle is blocked or cannot see the point')
        self.unmapped = unmapped


def _sees(free, resolution, origin, start, point):
    """Whether the straight line from ``start`` reaches the point or the body that contains it.

    Walking back from the point, the occupied or unknown cells it lies in are its own body
    (a table, a shelf); every cell before them must be free, so a wall in between hides it.
    """
    steps = max(1, math.ceil(math.dist(start, point) / (resolution / 2)))
    in_body = True
    for step in range(steps + 1):
        fraction = step / steps
        x, y = world_to_cell((point[0] + fraction * (start[0] - point[0]), point[1] + fraction * (start[1] - point[1])),
                             resolution, origin)
        clear = 0 <= y < free.shape[0] and 0 <= x < free.shape[1] and bool(free[y, x])
        if clear:
            in_body = False
        elif not in_body:
            return False
    return True


def approach_pose(grid, resolution, origin, point, standoff, robot, *, clearance, footprint, free_threshold):
    """The pose (x, y, yaw) ``standoff`` metres from ``point`` that faces it, nearest to ``robot``.

    Raises NoStandoff when no pose on that circle is known, clear and in sight of the point.
    """
    if not all(math.isfinite(value) for value in (*point, *robot, standoff)) or standoff <= 0:
        raise ValueError('point, robot position and standoff must be finite, with a positive standoff')
    safe = known_safe_cells(grid, resolution, clearance, free_threshold)
    free = (grid >= 0) & (grid <= free_threshold)
    count = min(MAX_BEARINGS, max(16, math.ceil(2 * math.pi * standoff / resolution)))
    candidates = []
    for index in range(count):
        bearing = 2 * math.pi * index / count
        position = (point[0] + standoff * math.cos(bearing), point[1] + standoff * math.sin(bearing))
        candidates.append((math.dist(position, robot), index, position, math.remainder(bearing + math.pi, 2 * math.pi)))
    unmapped = False
    for _, _, position, yaw in sorted(candidates):
        x, y = world_to_cell(position, resolution, origin)
        if not (0 <= y < grid.shape[0] and 0 <= x < grid.shape[1]) or grid[y, x] < 0:
            unmapped = True
        elif (safe[y, x] and _sees(free, resolution, origin, position, point)
              and footprint_is_free(grid, resolution, origin, position, yaw, footprint, free_threshold)):
            return position[0], position[1], yaw
    raise NoStandoff(unmapped)


def object_standoff_target(answer, identifier, standoff, sigma_ratio, now, max_age):
    """Validate a landmark in the active map before planning a standoff pose."""
    def refused(code, detail, condition, retryable=False, field='target.object', **data):
        return Refused(code, detail, retryable=retryable, next_condition=condition, field=field, **data)

    try:
        if answer['schema'] != OBJECT_MAP_SCHEMA:
            raise refused('precondition_failed', f'the object map answers {answer["schema"]}, not '
                          f'{OBJECT_MAP_SCHEMA}', 'fix_deployment')
        entry = next((item for item in answer['objects'] if item['object_id'] == identifier), None)
        if entry is None:
            raise refused('not_found', 'the object map has no entry with this object_id', 'query_objects',
                          field='target.object.object_id')
        state, position, sigma = entry['state'], entry['position'], entry['sigma_m']
        if state != 'present':
            raise refused('precondition_failed', 'the object is not confirmed at its last place',
                          'run_search', retryable=True, object_state=state)
        if position is None and 'position_unavailable_reason' in entry:
            code = entry['position_unavailable_reason']
            raise refused(code if code in ('site_mismatch', 'map_unaligned', 'revision_unknown')
                          else 'precondition_failed', f'the object has no place in the current map: {code}',
                          'refresh_reference', spatial_code=code)
        if position is None:
            raise refused('precondition_failed', f'the object is known only as a direction ({entry["method"]}), '
                          'not as a point', 'run_search', retryable=True, method=entry['method'])
        if not answer['localized']:
            raise refused('precondition_failed', 'the robot is not localized in a known map', 'needs_localization',
                          retryable=True)
        if entry['map_ref'] != answer['map']['map_ref']:
            raise refused('map_unaligned', 'the object is in a map that has no alignment with the one the '
                          'robot is in', 'refresh_reference')
        if entry['revision'] != answer['map']['revision']:
            raise refused('revision_unknown', 'the object and active map disagree on the revision',
                          'refresh_reference')
        metric = entry.get('metric_observation')
        if entry['qualified'] is not True or metric is None:
            raise refused('precondition_failed', 'the object has no qualified metric position',
                          'run_search', retryable=True, method=entry['method'])
        seen = metric['stamp_unix_sec']
        if (not all(valid_id(metric[name]) for name in ('id', 'model_sha256', 'profile_revision'))
                or not isinstance(metric['camera_id'], str) or not metric['camera_id']
                or type(seen) not in (int, float) or not math.isfinite(seen)):
            raise TypeError('the metric observation must identify its capture, camera, model and proposal revision')
        if not -0.3 <= now - seen <= max_age:
            raise refused('precondition_failed', 'the metric object observation is outside the evidence window',
                          'run_search', retryable=True)
        point = (position['x'], position['y'])
        if any(type(value) not in (float, int) or not math.isfinite(value) for value in (*point, sigma)) or sigma < 0:
            raise TypeError('position and sigma_m must be finite numbers')
        # The pose stands standoff_m from the estimate and faces it. With the object one sigma_m away
        # from the estimate, the tracked 0.5 keeps it at least half the standoff from the base and
        # within 30 degrees of its heading; beyond that the robot may stop on the object or beside it.
        limit = sigma_ratio * standoff
        if sigma > limit:
            wider = sigma <= sigma_ratio * MAX_STANDOFF_M
            raise refused('precondition_failed', f'the object estimate is uncertain by {sigma} m, more than '
                          f'{limit:.3f} m ({sigma_ratio} of the standoff)',
                          'change_standoff' if wider else 'run_search', retryable=not wider,
                          field='target.object.standoff_m' if wider else 'target.object',
                          sigma_m=sigma, max_sigma_m=limit)
        resolved = {name: entry[name] for name in ('object_id', 'label', 'state', 'method', 'sigma_m', 'qualified', 'site_ref',
                                                   'last_seen_unix_sec', 'map_ref', 'revision', 'metric_observation')}
        resolved['verification'] = answer['verification']
    except (KeyError, TypeError) as error:
        raise refused('precondition_failed', f'the object map answer is malformed: {error!r}',
                      'fix_deployment') from error
    return point, resolved
