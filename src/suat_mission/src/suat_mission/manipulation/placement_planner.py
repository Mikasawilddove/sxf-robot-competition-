"""Per-run placement ledger; all geometry passed to flat/stack is in current arm mm."""
from dataclasses import asdict, replace
import math
import numpy as np

from .placement_modes import Limits, NoSite, Payload, Release, Top, flat, stack, inside, square, overlap_area


class PlacementPlanner:
    def __init__(self, config, geometry):
        self.config, self.geometry = config, geometry
        self.mode = config.get('placement_strategy', 'flat')
        if self.mode not in ('flat', 'stack'):
            raise ValueError('placement_strategy must be flat or stack')
        self.history = {zone: [] for zone in 'BCD'}
        self.pending = None

    @staticmethod
    def frame(observation):
        matrix = np.asarray(observation.get('map_from_arm'), dtype=float)
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise NoSite('placement needs the current camera/arm-to-map transform')
        if not np.allclose(matrix[3], [0, 0, 0, 1]) or abs(np.linalg.det(matrix[:3, :3])) < 1e-12:
            raise NoSite('invalid placement frame')
        return matrix

    def current_history(self, zone, matrix):
        items = []
        for record in self.history[zone]:
            old = record['plan']
            transform = np.linalg.inv(matrix) @ record['frame']
            def point(xy, z):
                return (transform @ [*xy, z, 1.])[:3]
            center = point(old.center_mm, old.support_z_mm)
            top = point(old.center_mm, old.expected_top_z_mm)
            items.append(replace(old, center_mm=tuple(center[:2]), support_z_mm=float(center[2]),
                expected_top_z_mm=float(top[2]),
                footprint_mm=tuple(tuple(point(p, old.support_z_mm)[:2]) for p in old.footprint_mm)))
        return items

    def choose(self, observation, object_id, label, approach_z, reachable):
        self.pending = None
        zone = observation['zone']
        polygon = observation.get('polygon_arm_mm')
        floor = observation.get('support_z_mm')
        if (not isinstance(polygon, (list, tuple)) or len(polygon) < 3
                or any(not isinstance(p, (list, tuple)) or len(p) != 2
                       or not all(type(v) in (float, int) and math.isfinite(v) for v in p) for p in polygon)
                or type(floor) not in (int, float) or not math.isfinite(floor)):
            raise NoSite('waiting for finite measured collection boundary and support height')
        matrix = self.frame(observation)
        history = self.current_history(zone, matrix)
        payload = observation.get('payload') or {}
        if payload.get('object_id') != object_id or payload.get('source') != 'observed_attached_top':
            raise NoSite('waiting for observed payload outline and suction offset')
        shift = payload.get('cup_from_center_mm')
        yaw = payload.get('yaw_rad')
        if (not isinstance(shift, (list, tuple)) or len(shift) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in (*shift, yaw))):
            raise NoSite('invalid observed payload geometry')
        values = self.geometry.values
        width = float(values['object_width_mm'][label])
        item = Payload(object_id, width, float(values['object_height_mm'][label]), float(yaw), tuple(shift))
        policy = self.config.get('placement_policy', {})
        # No simulator-only 4 mm gap is promoted to production.
        gap = policy.get('stack_release_gap_mm')
        stacking = self.mode == 'stack' and history
        if stacking and (type(gap) not in (int, float) or not math.isfinite(gap) or gap < 0):
            raise NoSite('stack_release_gap_mm has not been configured for this installation')
        limits = Limits(float(policy.get('line_margin_mm', 1.)),
                        float(values['release_bottom_clearance_mm']), float(gap or 0.),
                        self.geometry.cup_offset,
                        float(values.get('height_tolerance_mm', 12.)),
                        math.radians(float(policy.get('max_stack_tilt_deg', 5.))),
                        float(policy.get('min_support_overlap', .9)),
                        float(policy.get('support_inset_mm', 10.)))
        try:
            tops = [Top(v['object_id'], tuple(v['center_mm']), tuple(map(tuple, v['top_polygon_mm'])),
                        float(v['z_mm']), float(v['tilt_rad']), v['complete'] is True)
                    for v in observation.get('visible_stack_tops', ())]
        except (KeyError, TypeError, ValueError) as exc:
            raise NoSite('incomplete measured top observation') from exc
        stack_ids = {p.object_id for p in history} if stacking else set()
        obstacles = [tuple(map(tuple, v['top_polygon_mm'])) for v in observation.get('visible_stack_tops', ())
                     if v['object_id'] not in stack_ids]
        depth_axis = observation.get('inward_axis_arm_xy')
        if (not isinstance(depth_axis, (list, tuple)) or len(depth_axis) != 2
                or not all(math.isfinite(v) for v in depth_axis) or math.hypot(*depth_axis) < .5):
            raise NoSite('missing observed inward direction of collection zone')
        common = dict(polygon=observation['polygon_arm_mm'], floor_z=float(observation['support_z_mm']),
                      sites=observation.get('candidates_arm_mm', ()), placed=history, obstacles=obstacles,
                      remaining=max(1, int(self.config.get('each_count', 3))-len(history)), limits=limits,
                      approach_z=approach_z, reachable=reachable,
                      depth=lambda xy: sum(a*b for a, b in zip(xy, depth_axis)))
        if stacking and not self.history[zone][-1]['confirmed']:
            raise NoSite('previous release has no independent landing confirmation')
        plan = (stack(item, tops=tops, **common) if self.mode == 'stack' else flat(item, **common))
        self.pending = dict(zone=zone, plan=plan, frame=matrix.copy(), confirmed=False)
        return plan

    def fallback_release(self, observation, object_id, label, current_z, reachable):
        """Unscored release ABOVE a freshly observed collection region; never descend onto an unseen stack."""
        self.pending = None
        matrix = self.frame(observation)
        polygon = np.asarray(observation.get('polygon_arm_mm'), dtype=float)
        floor = observation.get('support_z_mm')
        if (polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3
                or not np.isfinite(polygon).all() or type(floor) not in (int, float)
                or not math.isfinite(floor)):
            raise NoSite('fallback release needs the current collection boundary and floor height')
        polygon = tuple(map(tuple, polygon))
        values = self.geometry.values
        width, height = (float(values[name][label]) for name in ('object_width_mm', 'object_height_mm'))
        gap = float(values['release_bottom_clearance_mm'])
        history = self.current_history(observation['zone'], matrix)
        occupied = [(p.footprint_mm, p.expected_top_z_mm) for p in history]
        for top in observation.get('visible_stack_tops', ()):
            outline, z = top.get('top_polygon_mm'), top.get('z_mm')
            if outline and type(z) in (int, float) and math.isfinite(z):
                occupied.append((tuple(map(tuple, outline)), z))
        payload = observation.get('payload') or {}
        shift = payload.get('cup_from_center_mm') if payload.get('object_id') == object_id else None
        shift = (tuple(shift) if isinstance(shift, (list, tuple)) and len(shift) == 2
                 and all(type(v) in (int, float) and math.isfinite(v) for v in shift) else (0., 0.))
        # Grid search here chooses an unscored release location, not a fabricated free-floor observation.
        xs, ys = zip(*polygon)
        candidates = [tuple(p[:2]) for p in observation.get('candidates_arm_mm', ())]
        candidates += [(float(x), float(y)) for x in np.arange(min(xs)+width/2., max(xs), width+10.)
                       for y in np.arange(min(ys)+width/2., max(ys), width+10.)]
        candidates.append((sum(xs)/len(xs), sum(ys)/len(ys)))
        ranked = []
        for center in set(candidates):
            if not all(math.isfinite(v) for v in center) or not inside((center,), polygon, self.geometry.cup_radius):
                continue
            outline = square(center, width, 0.)
            nearby = [(p, z) for p, z in occupied if overlap_area(outline, p) > 1e-6]
            support = max([float(floor), *(z for _, z in nearby)])
            z = max(float(current_z), support+height+self.geometry.cup_offset+gap)
            xyz = (center[0]+shift[0], center[1]+shift[1], z)
            plan = Release(object_id, center, outline, 0, 'unscored_release', support,
                           support+height, xyz, xyz, None)
            ranked.append(((len(nearby), not inside(outline, polygon, 1.), z, -center[0]), plan))
        for _, plan in sorted(ranked, key=lambda pair: pair[0]):
            if reachable(plan):
                self.pending = dict(zone=observation['zone'], plan=plan, frame=matrix.copy(),
                                    confirmed=False, fallback=True)
                return plan
        raise NoSite('no reachable release position above the observed collection region')

    def commit(self, confirmed, detection=None):
        """Called only after release; unconfirmed footprints reserve space but cannot support stacking."""
        if self.pending is None:
            return
        record, self.pending = self.pending, None
        plan = record['plan']
        if confirmed and detection is not None:
            surface = detection.surface
            polygon = surface.get('support_polygon_arm_mm')
            point = surface.get('arm_xyz_mm')
            if polygon and point:
                xy = np.asarray(polygon, float)[:, :2]
                center = tuple((xy.min(axis=0)+xy.max(axis=0))/2.)
                # Store the actual stable landing in its capture frame, not the requested XY.
                plan = replace(plan, center_mm=center, footprint_mm=tuple(map(tuple, xy)),
                               expected_top_z_mm=float(point[2]))
            plan = replace(plan, object_id=detection.object_id)
        record.update(plan=plan, confirmed=confirmed)
        self.history[record['zone']].append(record)

    def report(self):
        return {zone: [dict(plan=asdict(r['plan']), confirmed=r['confirmed'], fallback=r.get('fallback', False),
                            map_from_arm=r['frame'].tolist()) for r in records]
                for zone, records in self.history.items()}
