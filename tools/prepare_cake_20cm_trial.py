"""Use recorded contacts and one live RGB-D frame to prepare a stationary cake candidate."""
import json
from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace

import cv2
import message_filters
import numpy as np
import rospy
import yaml
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image

from suat_mission.manipulation.field_grasp_geometry import FieldGraspGeometry
from suat_mission.manipulation.handeye import apply, fit_rigid
from suat_mission.manipulation.pickup_geometry import GeometryUnavailable, PickupGeometry
from suat_mission.vision.experimental_vision import ExperimentalVision


CAKE_FORWARD_SEARCH_LIMIT_MM=360.


def archived_sample(run, arm_to_camera, translation, cup_offset):
    folder=run/'manipulation'
    events=json.loads((folder/'events.json').read_text())
    plan=next(event for event in events if event['phase']=='first_frame_grasp_plan')
    trace=json.loads((folder/'arm_serial_trace.json').read_text())
    result=next(event['result'] for event in trace if event.get('event')=='POSE_RESULT'
                and event.get('stage')=='contact')
    if result['outcome']!='measured_target_reached':
        raise ValueError('no measured contact in '+str(run))
    measured=np.asarray(result['measurements'][-1]['xyz'])
    # Recover the recorded optical point by undoing the archive's coordinate conversion.
    camera=arm_to_camera@np.asarray(plan['top_arm_mm'])+translation
    return camera, measured-[0.,0.,cup_offset]


def synchronized_frame():
    frame=[]
    ready=Event()

    def capture(*messages):
        if not ready.is_set():
            frame.extend(messages)
            ready.set()

    sync=message_filters.ApproximateTimeSynchronizer([
        message_filters.Subscriber('/camera/color/image_raw',Image,queue_size=1,buff_size=2**24),
        message_filters.Subscriber('/camera/aligned_depth_to_color/image_raw',Image,queue_size=1,buff_size=2**24),
        message_filters.Subscriber('/camera/color/camera_info',CameraInfo,queue_size=1)
    ],6,.12)
    sync.registerCallback(capture)
    if not ready.wait(8):
        raise ValueError('no synchronized RGB-D frame')
    rgb,aligned,info=frame
    bridge=CvBridge()
    color=bridge.imgmsg_to_cv2(rgb,'bgr8')
    depth=bridge.imgmsg_to_cv2(aligned,'passthrough').astype(float)
    if aligned.encoding=='32FC1':
        depth*=1000.
    elif aligned.encoding!='16UC1':
        raise ValueError('unknown aligned depth unit')
    return color, depth, np.asarray(info.K).reshape(3,3)


def fit_plane(k, transform, top_z, polygon):
    polygon=np.ascontiguousarray(polygon,dtype=np.float32)
    lo,hi=polygon.min(axis=0),polygon.max(axis=0)
    pixels=np.asarray([(u,v) for u in np.linspace(lo[0],hi[0],12)
                       for v in np.linspace(lo[1],hi[1],12)
                       if cv2.pointPolygonTest(polygon,(float(u),float(v)),False)>0.])
    if len(pixels)<4 or np.any(np.ptp(pixels,axis=0)==0.):
        raise ValueError('cake top is too small for the camera-plane fit')
    rays=np.column_stack((pixels,np.ones(len(pixels))))@np.linalg.inv(k).T
    directions=rays@transform[:3,:3].T
    origin=transform[:3,3]
    points=origin+(top_z-origin[2])/directions[:,2,None]*directions
    if np.any(points[:,0] <= 0) or not np.isfinite(points).all():
        raise ValueError('invalid optical intersection with cake plane')
    kx,bx=np.polyfit(pixels[:,1],points[:,0],1)
    ky,by=np.polyfit(pixels[:,0],points[:,1],1)
    predictions=np.column_stack((kx*pixels[:,1]+bx,ky*pixels[:,0]+by))
    return [kx,bx,ky,by], float(np.linalg.norm(predictions-points[:,:2],axis=1).max())


def main():
    root=Path.cwd()
    run=Path(sys.argv[1])
    values=yaml.safe_load((root/'data/calibration/field_20261117/pickup_geometry_39_candidate_20261119.yaml').read_text())
    # This controls candidate generation only. The serial executor validates each pose.
    values['arm_bounds_mm'][1]=CAKE_FORWARD_SEARCH_LIMIT_MM
    values['cake_forward_limit_mm']=CAKE_FORWARD_SEARCH_LIMIT_MM
    arm_to_camera=np.asarray(values.pop('legacy_camera_A'))
    translation=np.asarray(values.pop('legacy_camera_B_mm'))
    source=['233854_249083','234516_006471','234647_543874','234814_326799']
    archived={suffix:archived_sample(root/'reports/runs'/('west_static_pickup_20261103_'+suffix),
                                   arm_to_camera,translation,values['cup_offset_mm'])
              for suffix in source+['203620_225047']}
    fit=fit_rigid([archived[key][0] for key in source],[archived[key][1] for key in source])
    hold_camera,hold_arm=archived['203620_225047']
    holdout=apply(fit.extrinsics,[hold_camera])[0]-hold_arm
    transform=fit.extrinsics.matrix
    values.update(camera_to_arm_mm=transform.tolist(), geometry_method='rigid_rgbd',
                  refine_translation_at_start=False,
                  calibration_id=run.name+':cake-stationary-candidate')
    field=FieldGraspGeometry(PickupGeometry(values))
    rospy.init_node('suat_cake_candidate_capture',anonymous=True)
    velocity=rospy.wait_for_message('/odom', Odometry, timeout=3).twist.twist
    if np.hypot(velocity.linear.x,velocity.linear.y)>.01 or abs(velocity.angular.z)>.03:
        raise ValueError('base is moving')
    color, depth, k=synchronized_frame()
    cv2.imwrite(str(run/'frame.png'),color)
    floor=field.floor(depth,k)
    detector=ExperimentalVision.from_template_directory(root/'src/suat_mission/assets/templates')
    candidates=[item for item in detector.detect_for_target(color,'cake') if item.label=='cake']
    if len(candidates)!=1:
        raise ValueError('exactly one cake needs to be visible')
    item=candidates[0]
    box=[item.x-item.width/2,item.y-item.height/2,item.x+item.width/2,item.y+item.height/2]
    if not (0<box[0]<box[2]<color.shape[1] and 0<box[1]<box[3]<color.shape[0]):
        raise ValueError('cake top extends outside the camera image')
    top=field.surface(depth,k,box,'cake',floor,{'phase':'observe_objects'}, {})
    point=top['grasp_point_arm_mm']
    coefficients, approximation=fit_plane(k,transform,point[2],top['top_polygon_px'])
    kx,bx,ky,by=coefficients
    contact_z=float(hold_arm[2]+values['cup_offset_mm'])
    min_margin=float(np.linalg.norm(holdout[:2])+approximation+field.geometry.cup_radius)
    size=[color.shape[1],color.shape[0]]
    live_model={'labels':['cake'],'image_size':size,'top_z_mm':point[2],
                'source_file':str(run/'thefile.txt'),'coefficients':coefficients}
    trial=PickupGeometry(dict(values,grasp_xy_source='official-planar',
        official_cake_min_margin_mm=min_margin,official_planar={
            'planes':[live_model],'physical_accuracy':'STATIONARY_CANDIDATE'}))
    options=[top]+[dict(top,**option) for option in top.get('alternate_suction_points',())]
    selected=None
    for option in options:
        if option['edge_margin_mm']<min_margin:
            continue
        try:
            detection=SimpleNamespace(label='cake',surface=option)
            if np.linalg.norm(trial.base_adjustment(detection))>1.:
                continue
            projection,_=trial.grasp_projection(detection)
            contact=[*projection[:2],contact_z]
            for offset in (0., values['approach_offset_mm'], values['lift_offset_mm']):
                trial.check_pose([*contact[:2],contact[2]+offset],pickup_label='cake')
        except GeometryUnavailable:
            continue
        selected=(option,contact)
        break
    center_u,center_v=top['grasp_pixel']
    center_contact=[float(kx*center_v+bx),float(ky*center_u+by),contact_z]
    option,contact=selected if selected is not None else (top,center_contact)
    report={'status':'STATIONARY_CANDIDATE','fit_rms_mm':fit.residual_rms_mm,
            'archived_cake_residual_mm':holdout.tolist(),'source_banana_runs':source,
            'image_size':size,'floor_z_mm':floor,'observed_top_mm':point,
            'pixel':option['grasp_pixel'],'contact_mm':contact,'center_contact_mm':center_contact,
            'reachable_supported_point':selected is not None,
            'forward_search_limit_mm':CAKE_FORWARD_SEARCH_LIMIT_MM,
            'plane_approximation_max_mm':approximation,
            'supported_edge_margin_mm':option['edge_margin_mm'],'minimum_supported_margin_mm':min_margin,
            'source_cake_contact_run':'west_static_pickup_20261103_203620_225047'}
    (run/'candidate_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    if selected is None:
        raise GeometryUnavailable('no reachable suction point with sufficient margin on this cake top')
    if abs((point[2]+values['cup_offset_mm'])-contact_z)>values['height_tolerance_mm']:
        raise GeometryUnavailable('live top height disagrees with the measured 20 cm contact height')
    values['official_cake_min_margin_mm']=min_margin
    (run/'geometry.yaml').write_text(yaml.safe_dump(values,allow_unicode=True))
    (run/'thefile.txt').write_text(' '.join(format(value,'.17g') for value in coefficients)+'\n')
    (run/'profile.yaml').write_text(yaml.safe_dump({'planes':[{'file':'thefile.txt','labels':['cake'],
        'image_size':report['image_size'],'top_z_mm':point[2]}]}))
    mission_path=root/'src/suat_mission/config/mission_full_pickup_39_candidate_20261119.yaml'
    mission=yaml.safe_load(mission_path.read_text())
    mission['pickup_geometry_file']=str(run/'geometry.yaml')
    (run/'mission.yaml').write_text(yaml.safe_dump(mission,allow_unicode=True))
    return 0


if __name__=='__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError, rospy.ROSException) as exc:
        raise SystemExit(str(exc))
