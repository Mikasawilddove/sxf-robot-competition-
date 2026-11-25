"""Measured floor and stack release planning for the full match.

The module is independent of ROS.  Its caller supplies one stopped RGB-D
observation and the arm-controller reachability predicate.
"""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
import math
from typing import Optional


class NoSite(ValueError):
    pass


@dataclass(frozen=True)
class Payload:
    object_id: str
    width_mm: float
    height_mm: float
    yaw_rad: float
    cup_from_center_mm: tuple = (0., 0.)


@dataclass(frozen=True)
class Top:
    object_id: str
    center_mm: tuple
    polygon_mm: tuple
    z_mm: float
    tilt_rad: float
    complete: bool


@dataclass(frozen=True)
class Release:
    object_id: str
    center_mm: tuple
    footprint_mm: tuple
    layer: int
    support_id: str
    support_z_mm: float
    expected_top_z_mm: float
    release_mm: tuple
    approach_mm: tuple
    support_fraction: Optional[float] = None


@dataclass(frozen=True)
class Limits:
    line_margin_mm: float
    floor_release_gap_mm: float
    stack_release_gap_mm: float
    cup_offset_mm: float
    support_z_tolerance_mm: float
    max_tilt_rad: float
    min_overlap: float
    support_inset_mm: float


def _cross(a, b, point):
    return ((b[0] - a[0]) * (point[1] - a[1])
            - (b[1] - a[1]) * (point[0] - a[0]))


def _area(points):
    return sum(a[0] * b[1] - b[0] * a[1]
               for a, b in zip(points, points[1:] + points[:1])) / 2.


def _edges(points):
    points = tuple(points)
    if _area(points) < 0.:
        points = points[::-1]
    return zip(points, points[1:] + points[:1])


def inside(points, polygon, margin_mm):
    """Require every footprint vertex to clear the inside of the score line."""
    polygon = tuple(polygon)
    if len(polygon) < 3 or abs(_area(polygon)) <= 0.:
        return False
    return all(_cross(a, b, point) > margin_mm * math.dist(a, b) + 1e-7
               for a, b in _edges(polygon) for point in points)


def square(center, width_mm, yaw_rad):
    half = width_mm / 2.
    cosine, sine = math.cos(yaw_rad), math.sin(yaw_rad)
    return tuple((center[0] + cosine * x - sine * y,
                  center[1] + sine * x + cosine * y)
                 for x, y in ((-half, -half), (half, -half),
                              (half, half), (-half, half)))


def overlap_area(polygon, clip):
    """Convex clipping of a carried footprint against a measured top."""
    path = tuple(polygon)
    for a, b in _edges(clip):
        if not path:
            return 0.
        result = []
        for p, q in zip(path[-1:] + path[:-1], path):
            distance_p, distance_q = _cross(a, b, p), _cross(a, b, q)
            if (distance_p >= 0.) != (distance_q >= 0.):
                ratio = distance_p / (distance_p - distance_q)
                result.append((p[0] + ratio * (q[0] - p[0]),
                               p[1] + ratio * (q[1] - p[1])))
            if distance_q >= 0.:
                result.append(q)
        path = tuple(result)
    return abs(_area(path))


def _overlap(a, b):
    return overlap_area(a, b) > 1e-6


def _release(payload, center, support_z, layer, support_id, gap, limits,
             approach_z, fraction=None, approach_gap=40.):
    z = support_z + payload.height_mm + limits.cup_offset_mm + gap
    xyz = (center[0] + payload.cup_from_center_mm[0],
           center[1] + payload.cup_from_center_mm[1], z)
    above = (*xyz[:2], max(z + approach_gap, approach_z))
    return Release(payload.object_id, center,
                   square(center, payload.width_mm, payload.yaw_rad),
                   layer, support_id, support_z,
                   support_z + payload.height_mm, xyz, above, fraction)


def flat(payload, *, polygon, floor_z, sites, placed, obstacles, remaining,
         limits, approach_z, reachable, depth, prefer=None, probe_priority=None):
    """Choose an inside, non-overlapping floor site, deepest first."""
    if remaining <= 0:
        raise NoSite("destination already has its assigned releases")
    floor_footprints = [*(item.footprint_mm for item in placed), *obstacles]
    prior_depth = depth(placed[-1].center_mm) if placed else math.inf
    available = []
    for center in sorted(set(map(tuple, sites)),
                         key=lambda point: (-depth(point), point)):
        if depth(center) > prior_depth:
            continue
        plan = _release(payload, center, floor_z, 1, "floor",
                        limits.floor_release_gap_mm, limits, approach_z)
        if (inside(plan.footprint_mm, polygon, limits.line_margin_mm)
                and not any(_overlap(plan.footprint_mm, occupied)
                            for occupied in floor_footprints)):
            available.append(plan)

    checked = {}
    def reachable_site(index):
        if index not in checked:
            checked[index] = reachable(available[index])
        return checked[index]

    best, capacity = None, 0
    full_sites = 0
    def following_sites(index, plan):
        candidates = [i for i in range(index+1,len(available))
                      if not _overlap(plan.footprint_mm,available[i].footprint_mm)]
        if probe_priority is not None:
            candidates.sort(key=lambda i: probe_priority(available[i]))
        return candidates

    for index, plan in enumerate(available):
        later = following_sites(index,plan) if 0 < capacity < remaining else None
        if later is not None and 1+len(later) <= capacity:
            continue
        if later is not None and capacity == 2 and not any(
                not _overlap(available[a].footprint_mm,available[b].footprint_mm)
                for a,b in combinations(later,2)):
            continue
        if not reachable_site(index):
            continue
        if later is None:
            later = following_sites(index,plan)
        count = 1
        if remaining == 3 and any(not _overlap(available[a].footprint_mm, available[b].footprint_mm)
                                  and reachable_site(a) and reachable_site(b) for a, b in combinations(later, 2)):
            count = 3
        elif remaining > 1 and any(reachable_site(i) for i in later):
            count = 2
        if count > capacity:
            best, capacity = plan, count
        if count >= remaining:
            full_sites += 1
            if prefer is None or prefer(plan):
                return plan
            if full_sites >= 3:
                break
    if best is None:
        raise NoSite("no reachable floor site keeps the full footprint inside the line")
    return best


def stack_on(payload, top, *, polygon, layer, obstacles, limits, approach_z,
             approach_gap=40.):
    """Build a stack release from a measured support, independently of IK."""
    if (not top.complete or len(top.polygon_mm) < 3 or abs(_area(top.polygon_mm)) <= 0.
            or not all(math.isfinite(v) for v in (*top.center_mm, top.z_mm, top.tilt_rad))
            or abs(top.tilt_rad) > limits.max_tilt_rad):
        return None
    footprint = square(top.center_mm, payload.width_mm, payload.yaw_rad)
    fraction = overlap_area(footprint, top.polygon_mm) / (payload.width_mm ** 2)
    if (fraction < limits.min_overlap
            or not inside(footprint, polygon, limits.line_margin_mm)
            or not inside((top.center_mm,), top.polygon_mm, limits.support_inset_mm)
            or any(_overlap(footprint, occupied) for occupied in obstacles)):
        return None
    return _release(payload, top.center_mm, top.z_mm, layer, top.object_id,
                    limits.stack_release_gap_mm, limits, approach_z, fraction, approach_gap)


def stack(payload, *, polygon, floor_z, sites, placed, obstacles, tops,
          remaining, limits, approach_z, reachable, depth):
    """Place layer one on the floor, then use a newly measured support top."""
    if remaining <= 0 or len(placed) >= 3:
        raise NoSite("stack reached its assigned layer count")
    if not placed:
        return flat(payload, polygon=polygon, floor_z=floor_z, sites=sites,
                    placed=(), obstacles=obstacles, remaining=1, limits=limits,
                    approach_z=approach_z, reachable=reachable, depth=depth)

    previous = placed[-1]
    for top in tops:
        if (top.object_id != previous.object_id
                or abs(top.z_mm - previous.expected_top_z_mm)
                > limits.support_z_tolerance_mm
                or not inside((top.center_mm,), previous.footprint_mm,
                              limits.support_inset_mm)):
            continue
        plan = stack_on(payload, top, polygon=polygon, layer=previous.layer + 1,
                        obstacles=obstacles, limits=limits, approach_z=approach_z)
        if plan is not None and reachable(plan):
            return plan
    raise NoSite("no complete, level and reachable top of the current stack")
