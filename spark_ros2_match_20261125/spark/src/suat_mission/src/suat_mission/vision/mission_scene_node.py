#!/usr/bin/env python3
"""Core-owned grasp observations; does not change the B-line camera adapter."""
import json
import math
from pathlib import Path
import threading
import time
import uuid
from types import SimpleNamespace

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import String

from suat_mission.vision.experimental_vision import ExperimentalVision
from suat_mission.vision.mission_overlay import MissionOverlay, draw_scene
from suat_mission.manipulation.field_grasp_geometry import FieldGraspGeometry
from suat_mission.manipulation.pickup_geometry import PickupGeometry,GeometryUnavailable,observe_payload_volume
from suat_mission.navigation.pickup_depth import floor_cells


OBSERVATION_PHASES = ('observe_objects', 'hold_view', 'observe_placement', 'verify_placement')


class SceneNode:
    def __init__(self):
        root=Path(rospy.get_param('~workspace_root'))
        filename=Path(rospy.get_param('~geometry_file'))
        self.geometry=PickupGeometry.load(filename);self.measurement=FieldGraspGeometry(self.geometry)
        mount_file = root/'data/navigation/pickup_depth_camera.json'
        self.pickup_depth_mount = None
        self.pickup_depth_base_radius = float(rospy.get_param('/move_base/global_costmap/robot_radius', .20))
        if mount_file.is_file() and self.measurement.method == 'rigid_rgbd':
            mount = json.loads(mount_file.read_text(encoding='utf-8'))
            base_id = self.geometry.calibration_id.partition('|official-comparison:')[0]
            if mount['calibration_id'] == base_id:
                self.pickup_depth_mount = mount
        self.active={};self.lock=threading.Lock();self.bridge=CvBridge()
        self.frames=threading.Condition()
        self.pending_frame=None
        self.fast_perception = rospy.get_param('~fast_perception', False)
        if self.fast_perception:
            cv2.setNumThreads(4)
            rospy.loginfo('Fast grasp perception: OpenCV threads=%d, observation period=0.20 s',
                          cv2.getNumThreads())
        self.stationary_camera_tracking=bool(rospy.get_param('~stationary_camera_tracking', False))
        if not self.stationary_camera_tracking or self.pickup_depth_mount:
            self.tf=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.tf)
        self.detector=ExperimentalVision.from_template_directory(root/'src/suat_mission/assets/templates')
        self.search_label=rospy.get_param('~target_label','clock')
        self.target_min_frames=int(rospy.get_param('~target_min_frames',3))
        self.scene_id=uuid.uuid4().hex;self.version=0;self.last=0.;self.next_id=0;self.tracks={}
        self.source_stamp=0.;self.source_frames=0
        self.last_depth_stamp = 0.
        self.last_active_stamp = None
        self.observation_stamp=0.
        self.pub=rospy.Publisher('/suat/perception/grasp_instances',String,queue_size=1)
        self.status=rospy.Publisher('/suat/perception/grasp_status',String,queue_size=1,latch=True)
        self.overlay=MissionOverlay('grasp',self.bridge,draw_scene,latest_only=self.fast_perception)
        self.active_sub=rospy.Subscriber('/suat/manipulation/active',String,self.on_active,queue_size=1)
        color=message_filters.Subscriber('/camera/color/image_raw',Image,queue_size=1,buff_size=2**24)
        depth=message_filters.Subscriber('/camera/aligned_depth_to_color/image_raw',Image,queue_size=1,buff_size=2**24)
        info=message_filters.Subscriber('/camera/color/camera_info',CameraInfo,queue_size=1)
        self.sync=message_filters.ApproximateTimeSynchronizer([color,depth,info],6,.12)
        self.sync.registerCallback(self.enqueue)
        threading.Thread(target=self.process_frames,daemon=True).start()

    def enqueue(self,color,depth,info):
        # Release the synchronizer immediately and keep only the newest unprocessed pair.
        with self.frames:
            if self.pending_frame is None or color.header.stamp > self.pending_frame[0].header.stamp:
                self.pending_frame=(color,depth,info,time.monotonic())
                self.frames.notify()

    def process_frames(self):
        while not rospy.is_shutdown():
            with self.frames:
                if self.pending_frame is None:
                    self.frames.wait(.2)
                frames=self.pending_frame
                self.pending_frame=None
            if frames is not None:
                self.frame(*frames)

    def on_active(self,msg):
        try:
            value=json.loads(msg.data)
            with self.lock:self.active=value
        except ValueError:pass

    def payload_evidence(self, depth, k, active, tool):
        hand = {'state':'unknown','evidence':'tool or calibrated view unavailable'}
        raised = None
        if self.geometry.values.get('refine_translation_at_start') and not self.measurement.frozen:
            return hand, raised
        if tool.get('state') == 'observed':
            hand = observe_payload_volume(depth,k,self.geometry,tool['reference_arm_mm'],
                active.get('label',''),active.get('object_id',''))
        if active.get('payload_cup_arm_mm'):
            try:
                raised = self.measurement.raised_payload_depth(
                    depth, k, active['payload_cup_arm_mm'], active['label'],
                    include_top=active.get('left_payload_view') is True)
                raised['object_id'] = active['object_id']
            except GeometryUnavailable:
                pass
        return hand, raised

    def associate(self,label,position,point,active,used):
        now=time.monotonic()
        fresh_for=1.5
        selected=active.get('object_id');phase=active.get('phase','')
        carrying=phase in ('lift','hold_view','transport','carrying','observe_placement','place_approach',
                           'release_height','withdraw','verify_placement')
        if carrying and selected in self.tracks and label==active.get('label') and selected not in used:
            expected=active.get('arm_pose_mm')
            if expected and math.dist(point,[expected[0],expected[1],expected[2]-self.geometry.cup_offset])<70.:
                key=selected
            else:key=None
        else:key=None
        if key is None:
            options=sorted((math.dist(position[:2],v['position'][:2]),key) for key,v in self.tracks.items()
                           if v['label']==label and key not in used and math.dist(position[:2],v['position'][:2])<.07)
            if len(options)>1 and phase=='observe_objects':
                recent=[option for option in options
                        if now-self.tracks[option[1]].get('last_seen',-math.inf)<fresh_for]
                if recent:
                    options=recent
                elif options[1][0]-options[0][0]<.01:
                    # Start a new track when neither historical ID can be
                    # recovered. The normal multi-frame gate still applies.
                    options=[]
            if len(options)>1 and options[1][0]-options[0][0]<.01:return None
            key=options[0][1] if options else None
        if key is None:
            self.next_id+=1;key=label+'-'+str(self.next_id)
            self.tracks[key]={'label':label,'position':position,'count':0}
        track=self.tracks[key]
        count=track['count']+1 if now-track.get('last_seen',now)<fresh_for else 1
        track.update(position=position,count=count,last_seen=now)
        used.add(key)
        return key

    def frame(self,color,depth_msg,info,enqueued_at=None):
        image=None
        active={}
        diagnostics=[]
        started=time.monotonic()
        cpu_started=time.thread_time()
        process_cpu_started=time.process_time()
        try:
            stamp = color.header.stamp.to_sec()
            depth_stamp = depth_msg.header.stamp.to_sec()
            with self.lock:
                active = self.active
            active_stamp = float(active.get('stamp', 0.))
            if (min(stamp, depth_stamp) < active_stamp or stamp <= self.source_stamp
                    or depth_stamp <= self.last_depth_stamp):
                return
            observing = active.get('phase') in OBSERVATION_PHASES
            first_observation = observing and active_stamp != self.last_active_stamp
            now = time.monotonic()
            interval = .20 if self.fast_perception and observing else .35
            if not first_observation and now-self.last < interval:
                return
            self.last = now
            self.last_active_stamp = active_stamp
            self.last_depth_stamp = depth_stamp
            self.source_stamp=stamp;self.source_frames+=1
            image=self.bridge.imgmsg_to_cv2(color,'bgr8')
            depth=self.bridge.imgmsg_to_cv2(depth_msg,'passthrough').astype(float)
            if depth_msg.encoding=='32FC1':depth*=1000.
            elif depth_msg.encoding!='16UC1':raise GeometryUnavailable('unknown aligned depth units')
            if depth.shape!=image.shape[:2]:raise GeometryUnavailable('RGB and aligned depth sizes differ')
            k=np.asarray(info.K,dtype=float).reshape(3,3)
            camera_model={'image_size':[image.shape[1],image.shape[0]],
                          'intrinsics':[float(k[0,0]),float(k[1,1]),float(k[0,2]),float(k[1,2])]}
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            with self.lock:
                if active is not self.active:
                    return
                tool=self.measurement.observe_tool(image,depth,k,active,hsv=hsv)
            hand={'state':'unknown','evidence':'tool or calibrated view unavailable'}
            if active.get('phase') == 'carrying' and active.get('payload_cup_arm_mm'):
                # This observation is in arm coordinates. Floor fitting, map TF
                # and template detection are needed again at the release station.
                hand, raised = self.payload_evidence(depth, k, active, tool)
                if self.publish_scene(color,active,[],tool,hand,None,None,camera_model,raised_payload=raised):
                    self.overlay.render(color,image,active,[],set(),tool,hand,None,None,None)
                return
            if active.get('phase','').startswith('calibration_view_'):
                if self.publish_scene(color,active,[],tool,hand,None,None,camera_model):
                    self.overlay.render(color,image,active,[],set(),tool,hand,None,None,None)
                return
            if active.get('locked_top') and active.get('phase') in ('approach','align_tool'):
                top={'object_id':active['object_id']}
                try:
                    surface=self.measurement.locked_top(depth,k,active['locked_top'],active['label'])
                    top.update(state='observed',surface=surface)
                except GeometryUnavailable as exc:
                    top.update(state='unknown',reason=str(exc))
                # Scene timestamp and pose epoch still apply. This depth-only
                # evidence is used for alignment, never as a detection or hold vote.
                if self.publish_scene(color,active,[],tool,hand,None,None,camera_model,target_top=top):
                    self.overlay.render(color,image,active,[],set(),tool,hand,None,top,None)
                return
            floor=self.measurement.floor(depth,k)
            if (self.stationary_camera_tracking and active.get('phase')=='observe_objects'
                    and not active.get('object_id') and self.observation_stamp!=active.get('stamp')):
                # Count the independent views from the settled side pose.
                self.tracks.clear()
                self.observation_stamp=active.get('stamp')
            objects=[];used=set()
            # A camera fixed on a stopped base is sufficient for the static test.
            position_key = 'position_camera' if self.stationary_camera_tracking else 'position_map'
            if not self.stationary_camera_tracking:
                tr=self.tf.lookup_transform('map',color.header.frame_id,color.header.stamp,rospy.Duration(.15)).transform
                q=tr.rotation
                rotation=np.array([[1-2*(q.y*q.y+q.z*q.z),2*(q.x*q.y-q.z*q.w),2*(q.x*q.z+q.y*q.w)],
                                   [2*(q.x*q.y+q.z*q.w),1-2*(q.x*q.x+q.z*q.z),2*(q.y*q.z-q.x*q.w)],
                                   [2*(q.x*q.z-q.y*q.w),2*(q.y*q.z+q.x*q.w),1-2*(q.x*q.x+q.y*q.y)]])
                translation=np.array([tr.translation.x,tr.translation.y,tr.translation.z])
            detections=self.detector.detect_for_target(image,active.get('label') or self.search_label,hsv=hsv)
            for d in detections:
                box=[d.x-d.width/2,d.y-d.height/2,d.x+d.width/2,d.y+d.height/2]
                try:surface=self.measurement.surface(depth,k,box,d.label,floor,active,tool)
                except GeometryUnavailable as exc:
                    diagnostics.append((d,box,None,str(exc)))
                    continue
                if self.geometry.values.get('official_planar'):
                    try:
                        _,comparison=self.geometry.grasp_projection(SimpleNamespace(label=d.label,surface=surface))
                        surface['calibration_comparison']=comparison
                    except GeometryUnavailable as exc:
                        surface['calibration_comparison']={'selected_source':'official-planar','error':str(exc)}
                point=surface['arm_xyz_mm']
                point_camera=(self.measurement.a@np.asarray(point)+self.measurement.b)/1000.
                position=(point_camera if self.stationary_camera_tracking else rotation@point_camera+translation).tolist()
                key=self.associate(d.label,position,point,active,used)
                if key is None:
                    diagnostics.append((d,box,None,'ambiguous object ID'))
                    continue
                obj={'object_id':key,'label':d.label,'score':d.score,'x':d.x,'y':d.y,
                    'width':d.width,'height':d.height,'surface':surface,'occluded_by':[],
                    'graspable':surface['edge_margin_mm']>=self.geometry.cup_radius,
                    'support_frames':self.tracks[key]['count'],position_key:position}
                objects.append(obj)
                diagnostics.append((d,box,obj,''))
            # Never select a lower block under a visible higher physical surface.
            for obj in objects:
                p=obj['surface']['arm_xyz_mm']
                obj['occluded_by']=[other['object_id'] for other in objects if other is not obj
                    and other['surface']['arm_xyz_mm'][2]>p[2]+50.
                    and math.dist(other['surface']['arm_xyz_mm'][:2],p[:2])<60.]
                if obj['occluded_by']:obj['graspable']=False
            placement=self.measurement.placement(image,depth,k,active,objects,floor,hsv=hsv)
            hand, raised = self.payload_evidence(depth, k, active, tool)
            change = None
            if active.get('phase') == 'hold_view' and active.get('pickup_reference'):
                try:
                    change = self.measurement.pickup_change(depth, k, active['pickup_reference'], active['label'])
                except GeometryUnavailable:
                    pass
            pickup_depth = None
            if (self.pickup_depth_mount and active.get('phase') == 'observe_objects'
                    and abs(stamp-depth_stamp) <= .06):
                try:
                    # The mounting rotation in the published optical TF does
                    # not include the measured tilt. Keep the RGB-D calibration.
                    base = self.tf.lookup_transform(
                        'odom', 'base_footprint', color.header.stamp, rospy.Duration(.03)).transform
                    mount = self.pickup_depth_mount
                    points = self.measurement.camera_points(depth, k, 4)
                    extrinsic = np.asarray(self.geometry.values['camera_to_arm_mm'])
                    cells = floor_cells(points, extrinsic, mount['camera_xy_in_base_m'],
                                        mount['arm_yaw_in_base_rad'], floor,
                                        base_radius=self.pickup_depth_base_radius)
                    q = base.rotation
                    base_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    pickup_depth = {'stamp': stamp, 'cells': cells,
                                    'odom_pose': [base.translation.x, base.translation.y, base_yaw]}
                except tf2_ros.TransformException:
                    pass  # An unavailable timed pose does not invalidate object detections.
            pickup_candidates = None
            if active.get('phase') == 'observe_objects':
                pickup_candidates = [
                    {'label':d.label, 'score':d.score, 'box_px':box, 'reason':reason,
                     'object_id':obj['object_id'] if obj else None,
                     'support_frames':obj['support_frames'] if obj else 0}
                    for d,box,obj,reason in diagnostics
                ]
            if self.publish_scene(color,active,objects,tool,hand,placement,floor,camera_model,
                                  raised_payload=raised,pickup_change=change,pickup_depth=pickup_depth,
                                  pickup_candidates=pickup_candidates,
                                  timing={'rgb_depth_skew_s':abs(stamp-depth_stamp),
                                      'queue_s':None if enqueued_at is None else started-enqueued_at,
                                      'compute_s':time.monotonic()-started,
                                      'thread_cpu_s':time.thread_time()-cpu_started,
                                      'process_cpu_s':time.process_time()-process_cpu_started,
                                      'frame_to_publish_s':rospy.Time.now().to_sec()-stamp}):
                accepted={o['object_id'] for o in objects if o['support_frames']>=self.target_min_frames}
                self.overlay.render(color,image,active,diagnostics,accepted,tool,hand,placement,None,floor)
        except Exception as exc:
            self.status.publish(String(data=json.dumps({'state':'observation_unavailable','error':str(exc)})))
            rospy.logwarn_throttle(3.,'grasp observation: %s',exc)
            if image is not None:
                self.overlay.render(color,image,active,diagnostics,set(),{},{},None,None,None,str(exc))

    def publish_scene(self,color,active,objects,tool,hand,placement,floor,camera_model,target_top=None,
                      raised_payload=None,pickup_change=None,pickup_depth=None,pickup_candidates=None,
                      timing=None):
        stamp=color.header.stamp.to_sec()
        with self.lock:
            if active is not self.active:
                return False
            self.version+=1
            calibration=self.measurement.calibration()
            payload={'scene_id':self.scene_id,'version':self.version,'stamp':stamp,
                'frame_id':color.header.frame_id,'calibration_id':self.geometry.calibration_id,
                'support_frames':min(3,self.source_frames),'objects':[o for o in objects if o['support_frames']>=self.target_min_frames],
                'manipulation':{'tool':tool,'gripper':hand,'calibration':calibration,
                    'placement':placement,'floor_z_mm':floor,'camera':camera_model,'target_top':target_top,
                    'raised_payload':raised_payload,'pickup_change':pickup_change,
                    'pickup_depth':pickup_depth,'pickup_candidates':pickup_candidates,'timing':timing}}
            self.pub.publish(String(data=json.dumps(payload)))
            self.status.publish(String(data=json.dumps({'state':'streaming','stamp':stamp,
                'instances':len(payload['objects']),'tool':tool.get('state'),
                'grasp_xy_source':self.geometry.values.get('grasp_xy_source','dlt'),
                'calibration':calibration})))
            return True


if __name__=='__main__':
    rospy.init_node('suat_mission_scene')
    SceneNode();rospy.spin()
