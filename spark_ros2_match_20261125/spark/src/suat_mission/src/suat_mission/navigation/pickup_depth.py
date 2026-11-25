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


def floor_cells(camera_points_mm, camera_to_arm, camera_xy_in_base_m, arm_yaw, floor_z_mm,
                *, base_radius=.20):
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
    # Mask self returns before rasterizing so external points sharing an
    # edge cell still count as occupied.
    outside_base = np.sum(base_xy[valid]**2, axis=1) > base_radius**2
    raised = np.bincount(index[(height > 20.) & outside_base], minlength=size)
    states = np.full(size, ord('?'), dtype=np.uint8)
    states[floor >= MIN_FLOOR_POINTS] = ord('.')
    states[raised > 0] = ord('#')
    return states.tobytes().decode('ascii')


def local_xy(pose, point):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return dx*c + dy*s, -dx*s + dy*c


def depth_observation_pose(view, start, now, odom_pose=None):
    """Place a stopped depth frame in the current map estimate."""
    stamp = view.get('stamp')
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        raise ValueError('pickup depth frame has no valid timestamp')
    age = now-stamp
    if not 0. <= age <= MAX_AGE_S:
        raise ValueError('pickup depth frame is outside the 1.5 s freshness window')
    exposure = view.get('odom_pose', view.get('pose'))
    current = odom_pose if 'odom_pose' in view else start
    if any(not isinstance(pose, (list,tuple)) or len(pose)!=3
           or not all(type(x) in (int,float) and math.isfinite(x) for x in pose)
           for pose in (exposure,current)):
        raise ValueError('pickup depth frame lacks a valid stop pose')
    angle = angle_error(exposure[2],current[2])
    if (math.dist(exposure[:2],current[:2])>POSE_RESERVE_M
            or abs(angle)>MAX_HEADING_ERROR_RAD):
        raise ValueError('base moved since the pickup depth exposure')
    if 'odom_pose' not in view:
        return exposure
    # Depth points are base-relative. Project their exposure coordinates
    # through the current map/odom relationship even if AMCL just corrected it.
    x,y = local_xy(current,exposure)
    c,s = math.cos(start[2]),math.sin(start[2])
    return (start[0]+c*x-s*y,start[1]+s*x+c*y,start[2]+angle)


def checked_advance(view, start, goal, now, raw_grid, keepout, radius, base_radius, *, odom_pose=None):
    """Require a straight start-bound segment and enough verified room to brake."""
    if not isinstance(view, dict):
        raise ValueError('no stopped RGB-D pickup clearance')
    observed = depth_observation_pose(view,start,now,odom_pose)

    distance, side = local_xy(start, goal)
    if (not MIN_ADVANCE_M-1e-6 <= distance <= MAX_ADVANCE_M+1e-6 or abs(side) > .005
            or abs(angle_error(goal[2], start[2])) > MAX_HEADING_ERROR_RAD
            or keepout.distance(goal) >= keepout.distance(start)-1e-5):
        raise ValueError('pickup depth view only supports a short forward step toward the array')
    length = distance + STOP_RESERVE_M
    tip = (start[0] + length*math.cos(start[2]), start[1] + length*math.sin(start[2]))
    if not StaticPlanner(raw_grid, radius=radius+POSE_RESERVE_M).segment_free(start, tip):
        raise ValueError('pickup advance or braking reserve crosses the saved obstacles')
    if not getattr(keepout, 'check_pickup_depth_clearance', True):
        if keepout.raster_distance(goal) < base_radius:
            raise ValueError('pickup advance exceeds the measured front row')
        return length

    cells = view.get('cells')
    if (not isinstance(cells, str) or len(cells) != math.prod(GRID_SHAPE)
            or set(cells) - {'.', '#', '?'}):
        raise ValueError('pickup depth frame has invalid floor cells')

    a = np.asarray(local_xy(observed, start))
    b = np.asarray(local_xy(observed, tip))
    delta = b-a
    offsets = GRID_CENTERS-a
    progress = np.clip(offsets @ delta / (delta @ delta), 0., 1.)
    swept = (np.linalg.norm(offsets-progress[:, None]*delta, axis=1)
             <= radius+CELL_RESERVE_M+POSE_RESERVE_M+MOUNT_RESERVE_M)
    # Ground underneath the present footprint is already occupied by our base.
    swept &= np.linalg.norm(offsets, axis=1) > base_radius-CELL_RESERVE_M
    states = np.frombuffer(cells.encode('ascii'), dtype=np.uint8)
    occupied = offsets[swept & (states == ord('#'))]
    if len(occupied):
        x,y = min(occupied, key=lambda point: math.hypot(*point))
        raise ValueError('depth sees an obstacle in the pickup advance '
                         '(nearest cell: forward %.0f mm, lateral %.0f mm)' %
                         (1000. * (x*delta[0]+y*delta[1])/length,
                          1000. * (y*delta[0]-x*delta[1])/length))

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
