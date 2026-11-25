"""Track one verified map path with a fixed fast profile and continuous feedback."""
from bisect import bisect_left, bisect_right
import math


BRAKING_LATENCY_S = .20
MAX_FORWARD_HEADING_ERROR_RAD = .42


def angle_error(target, current):
    return math.atan2(math.sin(target-current), math.cos(target-current))


def pose_velocity(previous, current, dt):
    """Estimate longitudinal and angular velocity over one odometry interval."""
    turn = angle_error(current[2], previous[2])
    heading = previous[2] + .5*turn
    dx, dy = current[0]-previous[0], current[1]-previous[1]
    return (dx*math.cos(heading)+dy*math.sin(heading))/dt, turn/dt


def project_pose(pose, linear, angular, age):
    """Integrate the measured twist up to one feedback interval ahead."""
    x,y,yaw = pose
    dt = max(0.,min(age,.08))
    half_turn = .5*angular*dt
    chord = linear*dt
    if abs(half_turn) > 1e-6:
        chord *= math.sin(half_turn)/half_turn
    return (x+chord*math.cos(yaw+half_turn),y+chord*math.sin(yaw+half_turn),yaw+2*half_turn)


def path_curvature(a, b, c):
    chord_product = math.dist(a,b)*math.dist(b,c)*math.dist(a,c)
    if chord_product <= 1e-7:
        return 0.
    return 2*abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))/chord_product


def heading_departure(points, yaw, segment_clear, *, protected=False):
    """Join the path with a checked forward arc or plan one heading change."""
    origin = points[0]
    first = next((p for p in points[1:] if math.dist(origin,p) > .005),None)
    if first is None:
        return points, None, 'stationary'
    if not protected:
        # Skip grid-scale zigzags when choosing the initial bearing.
        first = next((p for p in points[1:] if math.dist(origin,p) >= .10),first)
    heading = math.atan2(first[1]-origin[1],first[0]-origin[0])
    misalignment = abs(angle_error(heading,yaw))
    if misalignment <= .55:
        return points, None, 'aligned'
    travelled = 0.
    candidates = []
    if not protected and misalignment < 2.1:
        # Keep the last segment and its approach tangent intact.
        for index,(a,b) in enumerate(zip(points,points[1:-1]),1):
            length = math.dist(a,b)
            if length <= 1e-6:
                continue
            unit = ((b[0]-a[0])/length,(b[1]-a[1])/length)
            for offset in (.28,.40,.54,.68):
                if not travelled < offset <= travelled+length:
                    continue
                join = tuple(p+(offset-travelled)*d for p,d in zip(a,unit))
                chord = math.dist(origin,join)
                if chord < .12:
                    continue
                for reach in (.45*chord,.70*chord,.95*chord):
                    lead = (origin[0]+reach*math.cos(yaw),origin[1]+reach*math.sin(yaw))
                    tail = tuple(p-reach*d for p,d in zip(join,unit))
                    count = max(12,math.ceil((chord+2*reach)/.018))
                    curve = [origin]
                    for step in range(1,count):
                        t = step/count
                        s = 1.-t
                        curve.append(tuple(s**3*w+3*s*s*t*x+3*s*t*t*y+t**3*z
                                           for w,x,y,z in zip(origin,lead,tail,join)))
                    curve.append(join)
                    pairs = list(zip(curve,curve[1:]))
                    arc_length = sum(math.dist(p,q) for p,q in pairs)
                    if (arc_length <= offset+.22
                            and max(path_curvature(*p) for p in zip(curve,curve[1:],curve[2:])) <= 7.
                            and all(segment_clear(p,q) for p,q in pairs)):
                        remaining = points[index+1:] if math.dist(join,b) < 1e-6 else points[index:]
                        candidates.append((arc_length-offset,curve+list(remaining)))
            travelled += length
            if travelled >= .68:
                break
    if candidates:
        return min(candidates,key=lambda item:item[0])[1], None, 'forward_arc'
    return points, heading, 'align_once'


def _simplify(points, segment_clear):
    """Remove small grid zigzags when the replacement is verified."""
    if len(points) <= 2:
        return list(points)
    a, b = points[0], points[-1]
    dx, dy = b[0]-a[0], b[1]-a[1]
    span = dx*dx+dy*dy

    def deviation(point):
        x, y = point[0]-a[0], point[1]-a[1]
        fraction = max(0., min(1., (x*dx+y*dy)/span)) if span else 0.
        return math.hypot(x-fraction*dx,y-fraction*dy)

    index = max(range(1,len(points)-1),key=lambda i:deviation(points[i]))
    if deviation(points[index]) <= .035:
        if segment_clear(a,b):
            return [a,b]
        index = len(points)//2
    return _simplify(points[:index+1],segment_clear)[:-1] + _simplify(points[index:],segment_clear)


def rounded_path(points, segment_clear, *, keep_first=False, keep_last=False):
    """Round corners inside the verified footprint, keeping protected connectors."""
    first = int(keep_first)
    last = len(points) - int(keep_last)
    section = list(points[first:last])
    if len(section) > 2:
        # Anchor the last approach before rounding so its tangent still
        # points toward the station at the desired bearing.
        section = _simplify(section[:-1],segment_clear) + section[-1:]

    rounded = list(points[:first]) + section[:1]
    changed = 0
    for a, b, c in zip(section, section[1:], section[2:]):
        before, after = math.dist(a,b), math.dist(b,c)
        cut = min(.17, .45*before, .45*after)
        turn = abs(angle_error(math.atan2(c[1]-b[1],c[0]-b[0]),
                               math.atan2(b[1]-a[1],b[0]-a[0])))
        if cut < .025 or not .08 < turn < math.pi*.70:
            rounded.append(b)
            continue
        start = tuple(y+(x-y)*cut/before for x,y in zip(a,b))
        end = tuple(x+(y-x)*cut/after for x,y in zip(b,c))
        steps = max(4, math.ceil(2*cut/.015))
        curve = [tuple((1-t)**2*x+2*(1-t)*t*y+t*t*z for x,y,z in zip(start,b,end))
                 for t in (index/steps for index in range(steps+1))]
        if all(segment_clear(p,q) for p,q in zip(curve,curve[1:])):
            rounded.extend(curve)
            changed += 1
        else:
            rounded.append(b)
    if len(section)>1:
        rounded.append(section[-1])
    return rounded + list(points[last:]), changed


class PathTracker:
    LOOKAHEAD = .11
    BRAKING_RANGE = .16
    CURVATURE_WINDOW = .10

    def __init__(self, points, yaw, xy_tolerance, yaw_tolerance, speed, contact_end=None,
                 *, capture_at_goal_tolerance=False, departure_heading=None,
                 linear_latency_s=BRAKING_LATENCY_S, angular_latency_s=BRAKING_LATENCY_S):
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
        self.capture_distance = xy_tolerance if capture_at_goal_tolerance else .5*xy_tolerance
        self.yaw_tolerance = yaw_tolerance
        self.speed = speed
        self.linear_latency_s = linear_latency_s
        self.angular_latency_s = angular_latency_s
        self.braking_range = max(self.BRAKING_RANGE,
                                 speed['linear']*linear_latency_s
                                 + speed['linear']**2/(2*speed['accel_linear'])
                                 + xy_tolerance)
        self.progress = 0.
        self.position_reached = False
        self.v = self.w = 0.
        self.departure_heading = departure_heading

    def point_at(self, progress):
        i = bisect_right(self.lengths,progress)
        if i >= len(self.lengths):
            return self.points[-1]
        a,b = self.points[i-1:i+1]
        fraction = (progress-self.lengths[i-1])/(self.lengths[i]-self.lengths[i-1])
        return (a[0]+fraction*(b[0]-a[0]),a[1]+fraction*(b[1]-a[1]))

    def command(self, pose, measured_w, dt, in_contact, *, measured_v=0., forward_clearance=None):
        x, y, yaw = pose
        if self.departure_heading is not None:
            error = angle_error(self.departure_heading,yaw)
            if abs(error) <= .26:
                self.departure_heading = None
            else:
                limit = min(self.departure_turn_limit(error,in_contact),
                            braking_speed(abs(error),self.speed['accel_angular'],self.angular_latency_s))
                target_w = max(-limit,min(limit,2.4*error-.45*measured_w))
                self.w = self.slew(self.w,target_w,self.speed['accel_angular']*dt)
                return 0.,self.w
        distance = math.dist((x, y), self.points[-1])
        end = self.lengths[-1]
        curvature = None
        # Localization can cross the capture boundary while the base settles.
        # Do not leave the controller latched at zero outside the requested
        # station tolerance; resume the same path controller from the new pose.
        if self.position_reached and distance > self.xy_tolerance:
            self.position_reached = False
        if not self.position_reached:
            # Progress can advance only on the nearby part of the path. A
            # parallel return leg cannot pull the lookahead across a corner.
            best = (float('inf'), self.progress)
            start_i = max(0, bisect_left(self.lengths, self.progress)-1)
            stop_i = min(len(self.points)-1, bisect_right(self.lengths, self.progress+.25))
            for i in range(start_i, stop_i):
                a, b = self.points[i:i+2]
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
            if not in_contact and self.near_goal and distance <= self.capture_distance:
                self.position_reached = True
        if self.position_reached:
            error = angle_error(self.goal_yaw, yaw)
            target_v = 0.
        else:
            if in_contact:
                tx, ty = self.contact_end
            else:
                lookahead = max(self.LOOKAHEAD, 1.05*measured_v) if not self.near_goal else self.LOOKAHEAD
                tx, ty = self.point_at(min(self.progress+lookahead,end))
            # Follow the path bearing all the way into the XY capture radius.
            # Mixing the recorded station yaw into this bearing before capture
            # creates a competing vector field: the robot can circle the goal
            # while neither reaching the point nor settling its final yaw.
            error = angle_error(math.atan2(ty-y,tx-x), yaw)
            # One controller and one fast profile drive the complete leg.
            # Straight travel uses the configured cap; geometry and stopping
            # distance continuously project that cap without selecting another
            # speed mode or controller.
            target_v = self.speed['linear'] if in_contact else self.cruise_limit()
            if not in_contact and self.near_goal:
                clearance = max(0., distance-.30*self.xy_tolerance)
                target_v = min(target_v, braking_speed(clearance,self.speed['accel_linear'],self.linear_latency_s))
            elif not in_contact and end-self.progress < self.braking_range:
                clearance = max(0., end-self.progress-.30*self.xy_tolerance)
                target_v = min(target_v, braking_speed(clearance,self.speed['accel_linear'],self.linear_latency_s))
            if forward_clearance is not None:
                target_v = min(target_v, braking_speed(
                    forward_clearance,self.speed['accel_linear'],self.linear_latency_s))
            # A differential drive cannot translate at the straight-line cap
            # while also producing a tight turn. Projecting the same fast cap
            # onto the route heading is continuous control, not a profile swap.
            if not in_contact and forward_clearance is None and not self.near_goal:
                curvature = 2*math.sin(error)/max(.04, math.hypot(tx-x,ty-y))
                bend = path_curvature(*(self.point_at(min(self.progress+i*self.CURVATURE_WINDOW,end))
                                        for i in range(3)))
                if bend > 1e-6:
                    target_v = min(target_v,.85*self.speed['angular']/bend,math.sqrt(.13/bend))
                target_v *= max(0., (math.cos(error)-.35)/.65)
            else:
                heading_floor = math.cos(MAX_FORWARD_HEADING_ERROR_RAD)
                target_v *= max(0., (math.cos(error)-heading_floor)/(1.-heading_floor))
        # One angular controller is used for the complete leg.  At large
        # heading error it turns under the same fast cap while the continuous
        # forward projection tends to zero; after XY capture the same law
        # settles the recorded station yaw without selecting another mode.
        if self.position_reached and abs(error) <= .6*self.yaw_tolerance:
            target_w = 0.
        else:
            target_w = 1.65*error-.35*measured_w
            if curvature is not None and target_v > 0.:
                weight = min(.95, target_v/.06)
                curve_speed = max(.06, .65*self.v+.35*target_v)
                tracking_w = curve_speed*curvature-.22*measured_w
                target_w = (1.-weight)*target_w + weight*tracking_w
            turn_limit = self.speed['angular']
            if self.position_reached or target_v < .035:
                room = max(0., abs(error) - .25*self.yaw_tolerance)
                turn_limit = min(turn_limit, braking_speed(room,self.speed['accel_angular'],self.angular_latency_s))
            target_w = max(-turn_limit, min(turn_limit, target_w))
        self.v = self.slew(self.v, target_v, self.speed['accel_linear']*dt)
        self.w = self.slew(self.w, target_w, self.speed['accel_angular']*dt)
        return self.v, self.w

    @staticmethod
    def slew(previous, target, limit):
        return previous + max(-limit, min(limit, target-previous))

    def cruise_limit(self):
        return self.speed['linear']

    def departure_turn_limit(self, error, in_contact):
        return self.speed['angular']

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


def braking_speed(distance, deceleration, latency_s=BRAKING_LATENCY_S):
    return math.sqrt((deceleration*latency_s)**2 + 2*distance*deceleration)-deceleration*latency_s


def goal_approach_candidates(goal, distances=(.30, .24, .18)):
    """Points behind a station that make the final segment match its yaw."""
    x, y, yaw = goal
    return [(x-distance*math.cos(yaw), y-distance*math.sin(yaw), yaw)
            for distance in distances]
