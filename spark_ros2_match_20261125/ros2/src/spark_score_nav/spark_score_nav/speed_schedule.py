"""Look beyond each bend to start braking while the robot is still straight."""
from bisect import bisect_left, bisect_right
from math import ceil, sqrt

from .path_tracker import PathTracker, path_curvature

# Measured straight and angular operating points. A combined-motion field
# trial is required before using these as live actuator limits.
TEST_CEILINGS = dict(linear=.30, angular=1.50, accel_linear=.30, accel_angular=1.35)
OPEN_STRAIGHT_MPS = .32
OPEN_TURN_RADPS = 1.80
SAMPLE_STEP_M = .04
CURVATURE_HALF_WINDOW_M = .08


class AdaptiveTracker(PathTracker):
    def __init__(self, *args, open_segment=None, **kwargs):
        super().__init__(*args, **kwargs)
        end = self.lengths[-1]
        self.open_departure = (open_segment is not None and self.contact_end is None
                               and end >= .30 and open_segment(self.points[0],self.points[0]))
        self.sample_distances = [min(i*SAMPLE_STEP_M,end)
                                 for i in range(ceil(end/SAMPLE_STEP_M)+1)]
        self.bend_limits = []
        for position in self.sample_distances:
            points = [self.point_at(s) for s in (
                max(0.,position-CURVATURE_HALF_WINDOW_M),position,
                min(end,position+CURVATURE_HALF_WINDOW_M))]
            bend = path_curvature(*points)
            cap = self.speed['linear']
            if (open_segment is not None and bend <= .1 and end-position > .30
                    and open_segment(points[0],points[-1])):
                cap = max(cap,OPEN_STRAIGHT_MPS)
            if bend > 1e-6:
                cap = min(cap,.85*self.speed['angular']/bend,sqrt(.13/bend))
            self.bend_limits.append(cap)
        self.maximum_cruise = max(self.bend_limits)
        self.braking_range = max(self.braking_range,self.maximum_cruise*self.linear_latency_s
                                 + self.maximum_cruise**2/(2*self.speed['accel_linear'])
                                 + self.xy_tolerance)

    def cruise_limit(self):
        """Highest current speed that can slow to each upcoming curve limit."""
        base = self.maximum_cruise
        rate = self.speed['accel_linear']
        latency = self.linear_latency_s
        behind = rate*latency
        horizon = base*latency+base**2/(2*rate)+SAMPLE_STEP_M
        first = max(0,bisect_right(self.sample_distances,self.progress)-1)
        last = bisect_left(self.sample_distances,self.progress+horizon)
        for i in range(first,last):
            speed = self.bend_limits[i]
            distance = max(0.,self.sample_distances[i]-self.progress-SAMPLE_STEP_M)
            base = min(base,sqrt((speed+behind)**2+2*rate*distance)-behind)
        return base

    def departure_turn_limit(self, error, in_contact):
        base = self.speed['angular']
        if in_contact or not self.open_departure:
            return base
        fraction = max(0.,min(1.,(abs(error)-1.2)/.6))
        return base+fraction*(max(base,OPEN_TURN_RADPS)-base)
