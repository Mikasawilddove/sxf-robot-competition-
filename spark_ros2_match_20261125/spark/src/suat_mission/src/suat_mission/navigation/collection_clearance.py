"""Chassis clearance to measured collection-zone block footprints."""
import math

from suat_mission.manipulation.placement_modes import inside
from suat_mission.navigation.pickup_grid import rotate_xy


def _segment_distance(x, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_squared = dx * dx + dy * dy
    fraction = ((x - a[0]) * dx - a[1] * dy) / length_squared if length_squared else 0.
    fraction = min(1., max(0., fraction))
    return math.hypot(a[0] + fraction * dx - x, a[1] + fraction * dy)


class StackClearance:
    max_retreat_m = .10

    def __init__(self, arm_xy_in_base, chassis_radius_m, stop_margin_m, correction_tolerance_m=.01):
        self.arm_xy_in_base = arm_xy_in_base
        self.required_m = chassis_radius_m + stop_margin_m
        self.stop_margin_m = stop_margin_m
        self.correction_tolerance_m = correction_tolerance_m

    def footprints(self, placement):
        polygons = []
        for top in placement.get('visible_tops', ()):
            try:
                polygon = tuple(self.arm_xy_in_base(point) for point in top['polygon_mm'])
            except (KeyError, TypeError, ValueError):
                continue
            if len(polygon) >= 3 and all(math.isfinite(v) for p in polygon for v in p):
                polygons.append(polygon)
        return polygons

    @staticmethod
    def distance(polygons, forward_m=0.):
        closest = math.inf
        for polygon in polygons:
            if inside(((forward_m, 0.),), polygon, 0.):
                return 0.
            closest = min(closest, *(_segment_distance(forward_m, a, b)
                                     for a, b in zip(polygon, polygon[1:] + polygon[:1])))
        return closest

    def retreat(self, polygons, required_m):
        if any(x < 0. for polygon in polygons for x, _ in polygon):
            return None
        for mm in range(20, round(self.max_retreat_m * 1000.) + 1, 5):
            distance = mm / 1000.
            if self.distance(polygons, -distance) >= required_m:
                return distance
        return None

    def approach_goal(self, goal, saved):
        backoff = self.stop_margin_m
        if saved is not None:
            origin, placement = saved
            offset = rotate_xy(origin[0] - goal[0], origin[1] - goal[1], -goal[2])
            polygons = []
            for polygon in self.footprints(placement):
                transformed = (rotate_xy(x, y, origin[2] - goal[2]) for x, y in polygon)
                polygons.append(tuple((x + offset[0], y + offset[1]) for x, y in transformed))
            planning_distance = self.required_m + self.stop_margin_m
            if polygons:
                if self.distance(polygons) >= planning_distance:
                    backoff = 0.
                else:
                    backoff = self.retreat(polygons, planning_distance) or self.max_retreat_m
        dx, dy = rotate_xy(backoff, 0., goal[2])
        return [goal[0] - dx, goal[1] - dy, goal[2]]
