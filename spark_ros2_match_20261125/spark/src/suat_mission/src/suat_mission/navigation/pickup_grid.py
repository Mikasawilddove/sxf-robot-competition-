"""The observed 3 x 3 brick tops and verified cells for each recorded stop."""
import json
import math

from suat_mission.navigation.map_identity import validate_map_identity


def rotate_xy(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x - s*y, s*x + c*y


class PickupGrid:
    def __init__(self, survey, mount, geometry, points, binding):
        validate_map_identity(survey, binding)
        base_calibration = geometry.calibration_id.partition('|official-comparison:')[0]
        if mount['calibration_id'] != base_calibration:
            raise ValueError('pickup grid camera mount differs from the active RGB-D calibration')
        self.cells = survey['cell_centers_map_m']
        if set(self.cells) != {f'{i}{j}' for i in range(3) for j in range(3)}:
            raise ValueError('pickup grid requires nine surveyed cells')
        self.camera_xy = mount['camera_xy_in_base_m']
        self.arm_yaw = mount['arm_yaw_in_base_rad']
        self.translation = tuple(row[3] for row in geometry.values['camera_to_arm_mm'][:2])
        self.eligible = {}
        for station in ('Sorting_W', 'Sorting_N', 'Sorting_E', 'Sorting_S'):
            yaw = points[station][2]
            along = lambda key: sum(a*b for a,b in zip(self.cells[key], (math.cos(yaw), math.sin(yaw))))
            self.eligible[station] = {*sorted(self.cells, key=along)[:3], '11'}

    @classmethod
    def load(cls, root, file, geometry, points, binding):
        survey = json.loads((root/file).read_text(encoding='utf-8'))
        mount = json.loads((root/'data/navigation/pickup_depth_camera.json').read_text(encoding='utf-8'))
        return cls(survey, mount, geometry, points, binding)

    def arm_xy_in_base(self, arm_xy):
        x, y = ((v-t)/1000. for v,t in zip(arm_xy, self.translation))
        bx, by = rotate_xy(x,y,self.arm_yaw)
        return bx+self.camera_xy[0], by+self.camera_xy[1]

    def arm_xy_in_map(self, base_pose, arm_xy):
        x, y = rotate_xy(*self.arm_xy_in_base(arm_xy), base_pose[2])
        return x+base_pose[0], y+base_pose[1]

    def pickup_pose(self, world, yaw, arm_xy):
        x, y = rotate_xy(*self.arm_xy_in_base(arm_xy), yaw)
        return world[0]-x, world[1]-y, yaw

    def classify(self, station, base_pose, top_center):
        if (station not in self.eligible or base_pose is None or len(base_pose) != 3
                or not all(math.isfinite(v) for v in base_pose)
                or not isinstance(top_center, (tuple, list)) or len(top_center) != 3
                or not all(type(v) in (int,float) and math.isfinite(v) for v in top_center)):
            return None, False
        world = self.arm_xy_in_map(base_pose, top_center[:2])
        distance, cell = min((math.dist(world,point), key) for key,point in self.cells.items())
        if distance > .09:
            return None, False
        # Near a boundary between two allowed cells the exact ID is immaterial.
        # A plausible disallowed neighbour must never authorize a grasp.
        plausible = (key for key,point in self.cells.items()
                     if math.dist(world,point) <= distance + .025)
        return cell, all(key in self.eligible[station] for key in plausible)
