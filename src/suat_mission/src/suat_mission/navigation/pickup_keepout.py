"""Map-bound exclusion for the block array, independent of laser returns."""
import json
import math
from pathlib import Path

from suat_mission.navigation.map_identity import validate_map_identity


PLANNING_MAP_TOPIC = '/suat/navigation/planning_map'
KEEP_OUT_FILE = 'data/navigation/central_pickup_keepout.json'


def pickup_station_goal(keepout, recorded, radius, clear, *, minimum_backoff_m=0.):
    x,y,yaw=recorded
    first_step = math.ceil((minimum_backoff_m - 1e-9) / .005)
    for step in range(first_step,31):
        backoff=step*.005
        pose=[x-backoff*math.cos(yaw),y-backoff*math.sin(yaw),yaw]
        if keepout.raster_distance(pose)>radius and clear(pose):
            return pose,backoff
    raise ValueError('no clear stop within 15 cm behind the recorded pickup station')
PICKUP_STAGE_DISTANCES_M = (.10, .12, .15, .18, .20, .25, .30)


def is_pickup_station(keepout, name):
    return (keepout is not None and keepout.precise_pickup
            and name in ('Sorting_W','Sorting_S','Sorting_E','Sorting_N'))


def pickup_stage_candidates(goal):
    """Return safe-side staging poses behind an original recorded pickup pose."""
    x, y, yaw = goal
    return [
        [x-distance*math.cos(yaw), y-distance*math.sin(yaw), yaw]
        for distance in PICKUP_STAGE_DISTANCES_M
    ]


class PickupKeepout:
    def __init__(self, record, binding):
        validate_map_identity(record, binding)
        xy = record['center_map_m']
        angle, size, padding = (record[k] for k in ('yaw_map_rad', 'side_m', 'boundary_padding_m'))
        if (record.get('schema') != 1 or len(xy) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in (*xy, angle, size, padding))
                or size <= 0 or padding < 0):
            raise ValueError('invalid central pickup keepout geometry')
        inset = record.get('west_edge_inset_m', 0.)
        if type(inset) not in (int, float) or not 0. <= inset < size:
            raise ValueError('invalid west edge inset for the central pickup keepout')
        self.center = tuple(xy)
        self.c, self.s = math.cos(angle), math.sin(angle)
        self.west_edge_inset = inset  # West is the negative local Y edge.
        self.half = size / 2 + padding
        self.precise_pickup = record.get('rasterize_brick_array_only') is True
        self.raster_half = size / 2 if self.precise_pickup else self.half
        self.max_height_after_cake_mm = record.get('max_height_after_cake_mm')
        if self.max_height_after_cake_mm is not None and (
                type(self.max_height_after_cake_mm) not in (int, float)
                or not math.isfinite(self.max_height_after_cake_mm) or self.max_height_after_cake_mm <= 0):
            raise ValueError('invalid height for the central block array')

    def radius_for_payload(self, base_radius, loaded_radius, lowest_overhang_mm):
        if (self.max_height_after_cake_mm is not None
                and type(lowest_overhang_mm) in (int, float)
                and math.isfinite(lowest_overhang_mm)
                and lowest_overhang_mm > self.max_height_after_cake_mm):
            return base_radius
        return loaded_radius

    @classmethod
    def load(cls, root, binding, filename=KEEP_OUT_FILE):
        return cls(json.loads((Path(root)/filename).read_text(encoding='utf-8')), binding)

    def relative(self, point):
        x, y = point[0]-self.center[0], point[1]-self.center[1]
        return self.c*x+self.s*y, self.c*y-self.s*x

    def on_corrected_west_side(self, point):
        x, y = self.relative(point)
        return (self.precise_pickup and self.west_edge_inset > 0.
                and abs(x) <= self.raster_half and y < -self.raster_half + self.west_edge_inset)

    def west_forward_clearance(self, pose, radius):
        if not self.on_corrected_west_side(pose):
            return None
        heading_x, heading_y = math.cos(pose[2]), math.sin(pose[2])
        inward = self.c*heading_y - self.s*heading_x
        if inward <= 0.:
            return None
        return max(0., (self.raster_distance(pose) - radius) / inward)

    def _distance(self, point, half):
        x, y = self.relative(point)
        west = -half + self.west_edge_inset
        return math.hypot(max(abs(x)-half, 0.), max(west-y, y-half, 0.))

    def distance(self, point):
        return self._distance(point, self.half)

    def raster_distance(self, point):
        return self._distance(point, self.raster_half)

    def _segment_clear(self, start, end, radius, half):
        if min(self._distance(start, half), self._distance(end, half)) <= radius:
            return False
        ax, ay = self.relative(start)
        bx, by = self.relative(end)
        dx, dy = bx-ax, by-ay
        squared = dx*dx+dy*dy
        if squared == 0:
            return True
        h = half
        west = -h + self.west_edge_inset
        # A segment with outside endpoints either crosses an edge, or its
        # minimum distance to the rectangle occurs at an endpoint or a corner.
        for fixed, other, dv, du, low, other_low in (
            (ax, ay, dx, dy, -h, west), (ay, ax, dy, dx, west, -h)
        ):
            if dv:
                for edge in (low, h):
                    t = (edge-fixed)/dv
                    if 0 <= t <= 1 and other_low <= other+t*du <= h:
                        return False
        for x in (-h, h):
            for y in (west, h):
                t = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/squared))
                if math.hypot(x-ax-t*dx, y-ay-t*dy) <= radius:
                    return False
        return True

    def segment_clear(self, start, end, radius):
        return self._segment_clear(start, end, radius, self.half)

    def raster_segment_clear(self, start, end, radius):
        return self._segment_clear(start, end, radius, self.raster_half)

    def pickup_approach_clear(self, start, end, radius):
        """Allow a short observation approach into padding, not the block array."""
        return self.raster_segment_clear(start, end, radius)

    def outward_directions(self, point):
        """Map-frame support directions at the nearest edge or corner."""
        x, y = self.relative(point)
        half = self.raster_half
        west = -half + self.west_edge_inset
        dx = x - min(half, max(-half, x))
        dy = y - min(half, max(west, y))
        length = math.hypot(dx, dy)
        if length:
            vectors = ((dx/length, dy/length),)
        else:
            faces = ((-half-x, -1., 0.), (x-half, 1., 0.),
                     (west-y, 0., -1.), (y-half, 0., 1.))
            nearest = max(face[0] for face in faces)
            vectors = ((u, v) for clearance, u, v in faces if clearance >= nearest-1e-6)
        return tuple((self.c*u-self.s*v, self.s*u+self.c*v) for u, v in vectors)

    def moves_outward(self, start, end):
        dx, dy = end[0]-start[0], end[1]-start[1]
        return any(dx*u + dy*v > 1e-8 for u, v in self.outward_directions(start))

    def departure_path_clear(self, points, radius, allow_initial=False, *, allow_overlap=False):
        """Check one outward departure, then require full padded clearance.

        Overlap recovery is restricted to the initial escape. An outward
        supporting direction cannot push farther through the modeled array.
        """
        if len(points) < 2:
            return False
        initially_padded = self.distance(points[0]) <= radius
        if not allow_initial or not initially_padded:
            return all(self.segment_clear(a, b, radius)
                       for a, b in zip(points, points[1:]))
        overlaps = self.raster_distance(points[0]) <= radius
        if overlaps and not allow_overlap:
            return False
        escaped = False
        previous_distance = self.distance(points[0])
        for start, end in zip(points, points[1:]):
            if escaped:
                if not self.segment_clear(start, end, radius):
                    return False
                continue
            if overlaps:
                if not self.moves_outward(start, end):
                    return False
                overlaps = self.raster_distance(end) <= radius
            elif not self.raster_segment_clear(start, end, radius):
                return False
            distance = self.distance(end)
            if distance + 1e-6 < previous_distance:
                return False
            previous_distance = distance
            escaped = distance > radius
        return escaped

    def mask(self, grid):
        ox, oy = grid['origin']
        r, width = grid['resolution'], grid['width']
        values = list(grid['data'])
        extent = self.raster_half*(abs(self.c)+abs(self.s))
        x0, x1 = (math.floor((self.center[0]+s*extent-ox)/r) for s in (-1.,1.))
        y0, y1 = (math.floor((self.center[1]+s*extent-oy)/r) for s in (-1.,1.))
        for j in range(max(0,y0),min(grid['height']-1,y1)+1):
            for i in range(max(0,x0),min(width-1,x1)+1):
                x,y = self.relative((ox+(i+.5)*r,oy+(j+.5)*r))
                if (abs(x) <= self.raster_half
                        and -self.raster_half + self.west_edge_inset <= y <= self.raster_half):
                    values[j*width+i] = 100
        return dict(grid,data=values)
