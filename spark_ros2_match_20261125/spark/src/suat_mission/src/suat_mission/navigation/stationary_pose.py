"""Confirm a stopped base from distinct odometry poses after zero output."""
import math

STILL_S = .50
MAX_GAP_S = .20
MAX_AGE_S = .25
POSITION_DRIFT_M = .003
YAW_DRIFT_RAD = .009


def same_pose(a, b):
    return (math.dist(a[:2],b[:2]) <= POSITION_DRIFT_M
            and abs(math.remainder(a[2]-b[2],math.tau)) <= YAW_DRIFT_RAD)


def stopped_pose(history, now, last_motion_at):
    """Return recent evidence from one continuous, stable odometry window."""
    if not history:
        return None
    latest = history[-1]
    if not 0. <= now-latest[0] <= MAX_AGE_S:
        return None
    newer = None
    for count,row in enumerate(reversed(history),1):
        received,stamp,frame,_,_,x,y,yaw = row
        if (received <= last_motion_at or frame.lstrip('/') != 'odom'
                or not all(map(math.isfinite,(received,stamp,x,y,yaw)))
                or stamp <= 0. or not same_pose((x,y,yaw),latest[5:8])):
            return None
        if newer is not None and (not 0. < newer[0]-received <= MAX_GAP_S
                                  or not 0. < newer[1]-stamp <= MAX_GAP_S):
            return None
        if count >= 4 and min(latest[0]-received,latest[1]-stamp)>=STILL_S:
            return {'received_at':latest[0],'stamp':latest[1],'pose':latest[5:8],
                    'window_s':latest[1]-stamp,'samples':count}
        newer = row
    return None


def current_stop(proof, now, pose, stamp, age):
    return (proof is not None and 0. <= age <= MAX_AGE_S
            and 0. <= now-proof['received_at'] <= MAX_AGE_S
            and 0. <= stamp-proof['stamp'] <= MAX_AGE_S
            and same_pose(pose,proof['pose']))
