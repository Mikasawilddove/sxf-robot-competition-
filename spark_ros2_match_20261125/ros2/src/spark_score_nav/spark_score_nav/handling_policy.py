"""Preparation hints for arm view and release choice. Outputs are previews."""
import math

from .grasp_handoff import vector


def view_preview(geometry, state):
    """Reuse the known empty-arm endpoints without granting motion permission."""
    if state.get("arm_empty") is not True or state.get("pump_off") is not True:
        return None
    pose = vector(state["arm_pose_mm"],3)
    side = vector(geometry.values["cake_pickup_view_left_mm"],3)
    unfold = vector(geometry.config.get("arm_unfold_pose_mm",[191.74,-.30,124.09]),3)
    if math.dist(pose,side) <= 6.:
        return {"status":"already_clear","view_path_mm":[]}
    bounds = geometry.values.get("arm_bounds_mm") or [0.]
    folded = 0. < pose[0] < bounds[0] and math.hypot(*pose[:2]) < bounds[0] and pose[2] < unfold[2]
    if folded:
        path = [unfold]
    elif pose[2] < unfold[2]-6.:
        path = [(*pose[:2],unfold[2])]
    else:
        path = []
    # A recorded endpoint footprint is insufficient to authorize the sweep.
    # The preview can prepare these targets while the base is still driving.
    return {"status":"prepared_awaiting_stop","view_path_mm":[*path,side]}


def preferred_floor_candidate(geometry, job, stop, scene, seed):
    """Prioritize nearby current measurements. Historical IK is advisory."""
    if (job.slot != 0 or job.zone != seed["zone"] or job.label != seed["label"]
            or job.calibration_id != seed["calibration_id"]):
        return None
    placement = scene["manipulation"]["placement"]
    if placement.get("visible_tops") or not placement.get("candidates_arm_mm"):
        return None
    origin = seed["pose_map"]
    if (math.dist(stop.pose_map[:2],origin[:2])>.025
            or abs(math.remainder(stop.pose_map[2]-origin[2],math.tau))>.06):
        return None
    xy = min((vector(p[:2],2) for p in placement["candidates_arm_mm"]),
             key=lambda p: math.dist(p,seed["center_mm"]))
    if math.dist(xy,seed["center_mm"]) > seed["grid_pitch_mm"]/math.sqrt(2.):
        return None
    limits = geometry.values
    width = limits["object_width_mm"][job.label]
    yaw = float(geometry.config.get("collection_payload_yaw_rad",0.))
    footprint = geometry.square(xy,width,yaw)
    if not geometry.inside(footprint,placement["polygon_arm_mm"],
                           float(geometry.config.get("collection_line_margin_mm",.5))):
        return None
    z = (placement["support_z_mm"]+limits["object_height_mm"][job.label]
         +limits["cup_offset_mm"]+limits.get("release_bottom_clearance_mm",100.))
    x,y = (p+shift for p,shift in zip(xy,job.cup_offset_xy_mm))
    return {"center_mm":xy,"release_mm":(x,y,z),
            "approach_mm":(x,y,max(z+40.,stop.arm_pose_mm[2])),
            "history_role":"ordering_only","verify_in_firmware":True}
