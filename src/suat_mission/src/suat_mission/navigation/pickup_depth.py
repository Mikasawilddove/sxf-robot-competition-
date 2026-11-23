"""Confirm a short pickup advance against the stopped RGB-D observation."""
import math

import numpy as np

from suat_mission.navigation.field_routes import StaticPlanner
from suat_mission.navigation.path_tracker import angle_error


MAX_ADVANCE_M = .045
STOP_RESERVE_M = .025
POSE_RESERVE_M = .015
MOUNT_RESERVE_M = .025
MAX_HEADING_ERROR_RAD = .06
MIN_ADVANCE_M = .010
MAX_AGE_S = 1.5
CELL_M = .015
GRID_ORIGIN = np.array([0., -.375])
GRID_SHAPE = (36, 50)
CELL_RESERVE_M = CELL_M / math.sqrt(2)
MIN_FLOOR_POINTS = 3
GRID_CENTERS = (
    (np.indices(GRID_SHAPE).reshape(2, -1).T + .5) * CELL_M + GRID_ORIGIN
)


def floor_cells(camera_points_mm, camera_to_arm, camera_xy_in_base_m, arm_yaw, floor_z_mm):
    """Use the existing calibrated depth and floor fit from the same frame."""
    arm_points = camera_points_mm @ camera_to_arm[:, :3].T
    c, s = math.cos(arm_yaw), math.sin(arm_yaw)
    base_xy = arm_points[:, :2] @ np.array([[c, s], [-s, c]]) / 1000.
    base_xy += camera_xy_in_base_m
    indices = np.floor((base_xy - GRID_ORIGIN) / CELL_M).astype(int)
    valid = np.all((indices >= 0) & (indices < GRID_SHAPE), axis=1)
    index = np.ravel_multi_index(indices[valid].T, GRID_SHAPE)
    height = arm_points[valid, 2] + camera_to_arm[2, 3] - floor_z_mm
    size = math.prod(GRID_SHAPE)
    floor = np.bincount(index[abs(height) <= 14.], minlength=size)
    raised = np.bincount(index[height > 20.], minlength=size)
    states = np.full(size, ord('?'), dtype=np.uint8)
    states[floor >= MIN_FLOOR_POINTS] = ord('.')
    states[raised > 0] = ord('#')
    return states.tobytes().decode('ascii')


def local_xy(pose, point):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return dx*c + dy*s, -dx*s + dy*c


def checked_advance(view, start, goal, now, raw_grid, keepout, radius, base_radius):
    """Require a straight start-bound segment and enough verified room to brake."""
    if not isinstance(view, dict):
        raise ValueError('no stopped RGB-D pickup clearance')
    observed = view.get('pose')
    stamp = view.get('stamp')
    cells = view.get('cells')
    if (type(stamp) not in (int, float) or not 0. <= now-stamp <= MAX_AGE_S
            or not isinstance(observed, (list, tuple)) or len(observed) != 3
            or not all(math.isfinite(v) for v in observed)
            or math.dist(start[:2], observed[:2]) > POSE_RESERVE_M
            or abs(angle_error(start[2], observed[2])) > MAX_HEADING_ERROR_RAD
            or not isinstance(cells, str) or len(cells) != math.prod(GRID_SHAPE)
            or set(cells) - {'.', '#', '?'}):
        raise ValueError('pickup depth view is stale, malformed or from another stop')

    distance, side = local_xy(start, goal)
    if (not MIN_ADVANCE_M-1e-6 <= distance <= MAX_ADVANCE_M+1e-6 or abs(side) > .005
            or abs(angle_error(goal[2], start[2])) > MAX_HEADING_ERROR_RAD
            or keepout.distance(goal) >= keepout.distance(start)-1e-5):
        raise ValueError('pickup depth view only supports a short forward step toward the array')
    length = distance + STOP_RESERVE_M
    tip = (start[0] + length*math.cos(start[2]), start[1] + length*math.sin(start[2]))
    if not StaticPlanner(raw_grid, radius=radius+POSE_RESERVE_M).segment_free(start, tip):
        raise ValueError('pickup advance or braking reserve crosses the saved obstacles')

    a = np.asarray(local_xy(observed, start))
    b = np.asarray(local_xy(observed, tip))
    delta = b-a
    offsets = GRID_CENTERS-a
    progress = np.clip(offsets @ delta / (delta @ delta), 0., 1.)
    swept = (np.linalg.norm(offsets-progress[:, None]*delta, axis=1)
             <= radius+CELL_RESERVE_M+POSE_RESERVE_M+MOUNT_RESERVE_M)
    # Ground underneath the present footprint is already occupied by our base.
    swept &= np.linalg.norm(GRID_CENTERS, axis=1) > base_radius-CELL_RESERVE_M
    states = np.frombuffer(cells.encode('ascii'), dtype=np.uint8)
    if np.any(swept & (states == ord('#'))):
        raise ValueError('depth sees an obstacle in the pickup advance')

    c, s = math.cos(observed[2]), math.sin(observed[2])
    checked = GRID_CENTERS[swept]
    map_points = checked @ np.array([[c, s], [-s, c]]) + observed[:2]
    # Outside the array the saved obstacle map governs the approach. Inside
    # the conservative array envelope only positive floor evidence clears it.
    array_cells = np.array([keepout.distance(point) <= CELL_RESERVE_M+POSE_RESERVE_M+MOUNT_RESERVE_M
                            for point in map_points], dtype=bool)
    forward = (checked-a) @ (delta/length)
    crosswise = (checked-a) @ (np.array([-delta[1], delta[0]])/length)
    front_cells = (forward >= base_radius) & (abs(crosswise) <= .07)
    if not front_cells.any() or np.any(states[swept][array_cells | front_cells] != ord('.')):
        raise ValueError('pickup advance lacks visible floor across the forward sweep')
    return length
