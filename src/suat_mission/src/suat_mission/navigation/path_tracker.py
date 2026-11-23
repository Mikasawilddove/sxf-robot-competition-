"""Track one verified map path with a fixed fast profile and continuous feedback."""
import math


BRAKING_LATENCY_S = .20
MAX_FORWARD_HEADING_ERROR_RAD = .42


def angle_error(target, current):
    return math.atan2(math.sin(target-current), math.cos(target-current))


class PathTracker:
    LOOKAHEAD = .11
    BRAKING_RANGE = .16

    def __init__(self, points, yaw, xy_tolerance, yaw_tolerance, speed, contact_end=None):
        self.points = [tuple(points[0])]
        self.lengths = [0.]
        self.contact_end = contact_end
        for point in map(tuple, points[1:]):
            length = math.dist(point, self.points[-1])
            if length > 1e-6:
                self.points.append(point)
                self.lengths.append(self.lengths[-1] + length)
        self.goal_yaw = yaw
        self.xy_tolerance = xy_tolerance
        self.yaw_tolerance = yaw_tolerance
        self.speed = speed
        self.progress = 0.
        self.position_reached = False
        self.v = self.w = 0.

    def command(self, pose, measured_w, dt, in_contact, *, measured_v=0., forward_clearance=None):
        x, y, yaw = pose
        distance = math.dist((x, y), self.points[-1])
        end = self.lengths[-1]
        # Localization can cross the capture boundary while the base settles.
        # Do not leave the controller latched at zero outside the requested
        # station tolerance; resume the same path controller from the new pose.
        if self.position_reached and distance > self.xy_tolerance:
            self.position_reached = False
        if not self.position_reached:
            # Progress can advance only on the nearby part of the path. A
            # parallel return leg cannot pull the lookahead across a corner.
            best = (float('inf'), self.progress)
            for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
                first, last = self.lengths[i:i+2]
                if last < self.progress or first > self.progress + .25:
                    continue
                dx, dy = b[0]-a[0], b[1]-a[1]
                fraction = max(0., min(1., ((x-a[0])*dx+(y-a[1])*dy)/(last-first)**2))
                progress = first + fraction*(last-first)
                if self.progress <= progress <= self.progress + .25:
                    best = min(best, (math.hypot(x-a[0]-fraction*dx, y-a[1]-fraction*dy), progress))
            if best[0] < float('inf'):
                self.progress = best[1]
            # Use the inner half for the position-to-heading handoff. Keep
            # the normal arrival tolerance as hysteresis while stopping.
            capture = .5*self.xy_tolerance
            if not in_contact and self.near_goal and distance <= capture:
                self.position_reached = True
        if self.position_reached:
            error = angle_error(self.goal_yaw, yaw)
            target_v = 0.
        else:
            if in_contact:
                tx, ty = self.contact_end
            else:
                look = min(self.progress + self.LOOKAHEAD, end)
                tx, ty = self.points[-1]
                for i, last in enumerate(self.lengths[1:], 1):
                    if last > look:
                        a, b = self.points[i-1:i+1]
                        fraction = (look-self.lengths[i-1])/(last-self.lengths[i-1])
                        tx, ty = (a[0]+fraction*(b[0]-a[0]), a[1]+fraction*(b[1]-a[1]))
                        break
            # Follow the path bearing all the way into the XY capture radius.
            # Mixing the recorded station yaw into this bearing before capture
            # creates a competing vector field: the robot can circle the goal
            # while neither reaching the point nor settling its final yaw.
            error = angle_error(math.atan2(ty-y,tx-x), yaw)
            # One controller and one fast profile drive the complete leg.
            # Straight travel uses the configured cap; geometry and stopping
            # distance continuously project that cap without selecting another
            # speed mode or controller.
            target_v = self.speed['linear']
            if not in_contact and self.near_goal:
                clearance = max(0., distance-.30*self.xy_tolerance)
                target_v = min(target_v, braking_speed(clearance,self.speed['accel_linear']))
            if forward_clearance is not None:
                target_v = min(target_v, braking_speed(forward_clearance,self.speed['accel_linear']))
            # A differential drive cannot translate at the straight-line cap
            # while also producing a tight turn. Projecting the same fast cap
            # onto the route heading is continuous control, not a profile swap.
            heading_floor = math.cos(MAX_FORWARD_HEADING_ERROR_RAD)
            target_v *= max(0., (math.cos(error)-heading_floor)/(1.-heading_floor))
        # One angular controller is used for the complete leg.  At large
        # heading error it turns under the same fast cap while the continuous
        # forward projection tends to zero; after XY capture the same law
        # settles the recorded station yaw without selecting another mode.
        if self.position_reached and abs(error) <= .6*self.yaw_tolerance:
            target_w = 0.
        else:
            target_w = max(-self.speed['angular'], min(
                self.speed['angular'], 1.25*error-.35*measured_w))
        self.v = self.slew(self.v, target_v, self.speed['accel_linear']*dt)
        self.w = self.slew(self.w, target_w, self.speed['accel_angular']*dt)
        return self.v, self.w

    @staticmethod
    def slew(previous, target, limit):
        return previous + max(-limit, min(limit, target-previous))

    def brake(self, dt):
        self.v = self.slew(self.v, 0., self.speed['accel_linear']*dt)
        self.w = 0.
        return self.v, self.w

    @property
    def near_goal(self):
        return self.lengths[-1]-self.progress <= self.BRAKING_RANGE

    def arrived(self, pose, measured_v, measured_w):
        return (self.position_reached and self.v == self.w == 0.
                and abs(measured_v) < .015 and abs(measured_w) < .03
                and math.dist(pose[:2], self.points[-1]) <= self.xy_tolerance
                and abs(angle_error(self.goal_yaw, pose[2])) <= self.yaw_tolerance)


def braking_speed(distance, deceleration):
    return deceleration * (math.sqrt(BRAKING_LATENCY_S**2 + 2*distance/deceleration)-BRAKING_LATENCY_S)


def goal_approach_candidates(goal, distances=(.30, .24, .18)):
    """Points behind a station that make the final segment match its yaw."""
    x, y, yaw = goal
    return [(x-distance*math.cos(yaw), y-distance*math.sin(yaw), yaw)
            for distance in distances]
