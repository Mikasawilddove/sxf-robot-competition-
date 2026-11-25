"""Prepare pick and release candidates from stationary, calibrated evidence."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

import yaml


def vector(value, size):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or not all(type(x) in (float, int) and math.isfinite(x) for x in value)):
        raise ValueError(f"expected {size} finite values")
    return tuple(value)


@dataclass(frozen=True)
class Job:
    request_id: str
    station: str
    operation: str
    object_id: str
    label: str
    calibration_id: str
    scene_id: str
    zone: str = ""
    slot: int = 0
    cup_offset_xy_mm: tuple = (0., 0.)


@dataclass(frozen=True)
class Stop:
    stamp: float
    arm_ready_stamp: float
    pose_map: tuple
    arm_pose_mm: tuple


class Geometry:
    def __init__(self, baseline):
        baseline = Path(baseline).resolve()
        sys.path.insert(0, str(baseline/"src/suat_mission/src"))
        from suat_mission.manipulation.pickup_geometry import GeometryUnavailable, ORDINARY_BLOCKS, PickupGeometry
        from suat_mission.manipulation.placement_modes import inside, square
        from suat_mission.navigation.map_identity import validate_map_identity
        from suat_mission.navigation.navigation_map import load_binding
        from suat_mission.navigation.stations import mission_stations

        self.geometry_error = GeometryUnavailable
        self.ordinary = ORDINARY_BLOCKS
        self.inside, self.square = inside, square
        self.geometry_type = PickupGeometry
        path = baseline/"src/suat_mission/config/mission_station_fit_adaptive.yaml"
        self.config = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.values = yaml.safe_load((baseline/self.config["pickup_geometry_file"]).read_text(encoding="utf-8"))
        binding = load_binding(baseline)
        stations = mission_stations(baseline,self.config,binding)
        source = json.loads((baseline/self.config["fixed_first_release_file"]).read_text(encoding="utf-8"))
        try:
            validate_map_identity(source,binding)
        except ValueError:
            self.fixed_zones = {}
        else:
            self.fixed_zones = {zone: item for zone,item in source["zones"].items()
                                if item["goal_map"] == stations.get("Collection_"+zone,{}).get("pose")}

    def prepare_release(self, job):
        if job.operation != "place" or job.slot != 0 or job.station != "Collection_"+job.zone:
            return None
        item = self.fixed_zones.get(job.zone)
        if item is None:
            return None
        center = vector(item["center_arm_mm"],2)
        footprint = self.square(center, self.values["object_width_mm"][job.label],
                                float(self.config.get("collection_payload_yaw_rad",0.)))
        x,y = (v+d for v,d in zip(center,job.cup_offset_xy_mm))
        z = (item["support_z_mm"] + self.values["object_height_mm"][job.label]
             + self.values["cup_offset_mm"] + self.values.get("release_bottom_clearance_mm",100.))
        return item, footprint, (x,y,z)

    def fixed_at_stop(self, prepared, stop):
        if prepared is None:
            return None
        item, footprint, release = prepared
        goal = item["goal_map"]
        offset = math.dist(stop.pose_map[:2],goal[:2])
        angle = abs(math.remainder(stop.pose_map[2]-goal[2],math.tau))
        margin = 1000.*offset + (max(math.hypot(*p) for p in footprint)+100.)*angle + 5.
        if offset > .03 or angle > .06 or not self.inside(footprint,item["polygon_arm_mm"],margin):
            return None
        return {"kind":"fixed_first_release","release_mm":release,
                "approach_mm":(*release[:2],max(release[2]+40.,stop.arm_pose_mm[2])),
                "support_z_mm":item["support_z_mm"]}

    def from_scene(self, job, scene):
        if job.operation == "place":
            placement = scene.get("manipulation",{}).get("placement")
            if (isinstance(placement,dict) and placement.get("zone") == job.zone
                    and placement.get("polygon_arm_mm")
                    and (placement.get("candidates_arm_mm") or placement.get("visible_tops"))):
                polygon = tuple(vector(p,2) for p in placement["polygon_arm_mm"])
                vector([placement["support_z_mm"]],1)
                if len(polygon) < 3:
                    return None
                return {"kind":"visual_placement_ready","placement":placement}
            return None

        from suat_mission.vision.perception import Detection

        matches = [item for item in scene.get("objects",())
                   if item.get("object_id") == job.object_id]
        if len(matches) != 1:
            return None
        source = matches[0]
        surface = source.get("surface") or {}
        if (source.get("label") != job.label or source.get("graspable") is not True
                or source.get("occluded_by") or surface.get("calibration_id") != job.calibration_id):
            return None
        target = Detection(job.label,source["score"],source["x"],source["y"],
                           source["width"],source["height"],job.object_id,surface,(),True)
        if not target.valid():
            return None
        evidence = surface.get("calibration_comparison")
        if not evidence or evidence.get("calibration_id") != job.calibration_id:
            return None
        mode = evidence.get("selected_source")
        points = {"official-planar":"official_point_arm_mm","dlt":"dlt_point_arm_mm",
                  "rgbd-top":"rgbd_point_arm_mm"}
        if mode not in points:
            return None
        geometry = self.geometry_type(dict(self.values,calibration_id=job.calibration_id,grasp_xy_source=mode))
        try:
            measured = geometry.point(target)
            point = vector(evidence.get(points[mode]),3)
            if not math.isclose(measured[2],point[2],abs_tol=1e-6):
                return None
            if mode == "official-planar" and evidence.get("official_edge_margin_mm",0.) < geometry.cup_radius:
                return None
            projection = (point,evidence)
            if math.hypot(*geometry.base_adjustment(target,projection=projection)) > 1.:
                return None
            contact = geometry.contact_target(target,projection=projection)
            if job.label in self.ordinary:
                if (geometry.ordinary_reach_from_controller or mode == "rgbd-top") and not all(
                        geometry.within_measured_pickup_reach(job.label,p) for p in (measured,contact)):
                    return None
                geometry.require_suction_support(target,contact,reserve_mm=float(
                    self.values.get("alignment_tolerance_mm",5.)))
            lift = float(self.values.get("lift_offset_mm",50.))
            if job.label in self.ordinary:
                lift = max(lift,self.values["object_height_mm"][job.label]
                           + self.values.get("height_tolerance_mm",12.))
            hover, contact, raised = geometry.pickup_waypoints(contact,job.label,
                approach=float(self.values.get("approach_offset_mm",40.)),lift=lift)
        except (self.geometry_error,ValueError):
            return None
        return {"kind":"grasp_candidate","calibration_source":mode,
                "hover_mm":hover,"contact_mm":contact,"lift_mm":raised}


def fresh_for_stop(scene, job, stop, now):
    capture = scene.get("stamp")
    return (scene.get("calibration_id") == job.calibration_id and scene.get("scene_id") == job.scene_id
            and type(scene.get("version")) is int and type(capture) in (int,float)
            and max(stop.stamp,stop.arm_ready_stamp) <= capture <= now
            and now-capture <= 2.)
