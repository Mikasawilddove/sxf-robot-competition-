#!/usr/bin/env python3
"""Isolated navigation output: initially no /cmd_vel publisher, explicit leased arm."""
import json
import math
import os
from copy import copy
from pathlib import Path
import threading
import time
import uuid
from collections import deque
import yaml

import rosgraph
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from suat_mission.navigation.navigation_gate import (
    NavigationGate, goal_is_free, motion_bounds_fault, navigation_clients_fault,
)
from suat_mission.navigation.path_tracker import PathTracker, angle_error, braking_speed, pose_velocity
from suat_mission.navigation.ros2_tracker import Ros2Tracker
from suat_mission.navigation.stationary_pose import stopped_pose
from suat_mission.navigation.pickup_depth import checked_advance, local_xy, POSE_RESERVE_M
from suat_mission.navigation.navigation_map import load_binding, verify_map
from suat_mission.navigation.classification_contour import ClassificationContour
from suat_mission.navigation.field_routes import StaticPlanner
from suat_mission.navigation.pickup_keepout import KEEP_OUT_FILE, PLANNING_MAP_TOPIC, PickupKeepout
from suat_mission.navigation.navigation_profiles import speed_profile, path_travel_fault
from suat_mission.navigation.corner_egress import (
    DISTANCE, SweepBlocked, anchor_check, check_rear_clearance,
    map_departure, scan_departure, sweep_observation_gap, contact_path,
)


MAX_EGRESS_SCAN_ODOM_SKEW_S = .10
SHORT_ECHO_M = .15
ECHO_RECHECK_TIMEOUT_S = 1.5
ECHO_RECHECK_SETTLE_S = .15
ECHO_RECHECK_CLEAR_SCANS = 3
TERMINAL_RECHECK_TIMEOUT_S = 1.5
RELEASE_REVERSE_BRAKING_LATENCY_S = .26
COLLECTION_NUDGE_RESERVE_M = .025
# Spark mount, both arm links and wrist offset, with envelope reserve.
# Only the empty arm is covered. Keep the central array outside the disk.



class Node:
    def __init__(self):
        self.lock = threading.RLock()
        self.mode=rospy.get_param('~mode','short')
        if self.mode not in ('short','field'):raise ValueError('unknown navigation mode')
        default_owner='/suat_field_navigation' if self.mode=='field' else '/suat_point_navigation_test'
        self.owner=rospy.get_param('~navigation_owner',default_owner)
        if self.owner not in ('/suat_field_navigation','/suat_point_navigation_test','/suat_mission'):
            raise ValueError('navigation owner must be one explicit supported client')
        self.has_armed=False
        self.input_samples={'raw':None,'smooth':None}
        self.speed_name=rospy.get_param('~speed_profile','slow')
        if self.mode=='short' and self.speed_name!='slow':raise ValueError('short mode requires slow speed')
        speed=speed_profile(self.speed_name)
        self.egress_accel=speed['accel_linear']
        self.speed=speed
        self.gate = NavigationGate(speed['linear'],speed['angular'],180. if self.mode=='field' else 60.)
        self.travel=0.
        self.previous_odom_pose=None
        self.pub = None
        self.stopping = threading.Event()
        self.scan = self.odom = self.goals = None
        self.tracking_velocity = None
        self.scan_msg = self.raw_map_grid = self.map_grid = self.egress = None
        self.local_grid=None
        self.local_grid_at=0.
        self.local_frame=None
        self.odom_at_scan = None
        self.odom_history = deque(maxlen=200)
        self.still_since = None
        self.start_odom_pose = None
        self.graph = None
        self.graph_at = self.tf_at = 0.0
        self.tf_fault = 'TF_not_received'
        self.map_fault = 'map_not_verified'
        self.binding = load_binding(Path(rospy.get_param('~workspace_root')))
        self.workspace_root = Path(rospy.get_param('~workspace_root'))
        self.keepout = None
        self.table_contour = None
        self.keepout_file = rospy.get_param('~keepout_file',KEEP_OUT_FILE)
        self.planning_map_pub = None
        self.map_xy = self.map_pose = None
        self.route = None
        if rospy.get_param('~mission_keepout',False):
            self.keepout = PickupKeepout.load(self.workspace_root,self.binding,self.keepout_file)
            self.table_contour = ClassificationContour.load(self.workspace_root,self.binding)
            self.keepout_radius = float(rospy.get_param('/move_base/global_costmap/robot_radius',.20)) + float(
                rospy.get_param('/move_base/global_costmap/footprint_padding',.02))
            if not math.isfinite(self.keepout_radius) or self.keepout_radius<=0:
                raise ValueError('invalid footprint radius for central pickup keepout')
            self.planning_map_pub = rospy.Publisher(PLANNING_MAP_TOPIC,OccupancyGrid,queue_size=1,latch=True)
        self.profile = rospy.get_param('~profile', 'UNKNOWN')
        self.path_control = self.profile == 'field_path'
        self.ros2_endpoint = os.environ.get('SUAT_ROS2_TRACKER_SOCKET') if self.path_control else None
        self.control_hz = int(os.environ.get('SUAT_PATH_CONTROL_HZ', '20')) if self.ros2_endpoint else 20
        if self.control_hz not in (20, 30, 40):
            raise ValueError('path control frequency must be 20, 30 or 40 Hz')
        self.fast_handoff = bool(self.ros2_endpoint and os.environ.get('SUAT_FAST_HANDOFF')=='true')
        self.last_motion_at = time.monotonic()
        if self.path_control and (self.speed_name != 'fast' or self.mode != 'field'):
            raise ValueError('the field path controller uses the fixed fast profile')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.state_pub = rospy.Publisher('/suat/navigation/state', String, queue_size=1, latch=True)
        self.subs = [
            rospy.Subscriber('/suat/navigation/heartbeat', String, self.heartbeat, queue_size=1),
            rospy.Subscriber('/odom', Odometry, self.on_odom, queue_size=1),
            rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1),
            rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)]
        if not self.path_control:
            self.subs.extend([
                rospy.Subscriber('/move_base/status', GoalStatusArray, self.on_goals, queue_size=1),
                rospy.Subscriber('/suat/navigation/raw_cmd_vel', Twist, self.command, 'raw', queue_size=1),
                rospy.Subscriber('/suat/navigation/smoothed_cmd_vel', Twist, self.command, 'smooth', queue_size=1)])
        self.services = [rospy.Service('~arm', Trigger, self.arm),
                         rospy.Service('~follow_path', Trigger, self.follow_path),
                         rospy.Service('~stop', Trigger, self.stop),
                         rospy.Service('~release', Trigger, self.release)]
        if not self.path_control:
            self.services.append(rospy.Service('~begin_a_egress', Trigger, self.begin_a_egress))
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.monitor = threading.Thread(target=self.monitor_health, daemon=True)
        self.worker.start()
        self.monitor.start()
        rospy.on_shutdown(self.shutdown)

    def command(self, msg, source):
        # A loaded nodelet registers publishers under the manager process name.
        expected = '/move_base' if source == 'raw' else '/suat_navigation_nodelet_manager'
        header = getattr(msg, '_connection_header', {}) or {}
        with self.lock:
            values=(msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
            if (header.get('callerid')==expected and header.get('latching')!='1'
                    and all(math.isfinite(value) for value in values)):
                self.input_samples[source]=values
            else:
                # None means never received. An invalid input must remain a
                # drain failure until a valid zero arrives from its owner.
                self.input_samples[source]=(float('nan'),)*6
            if self.gate.state == 'ARMED' and header.get('callerid') != expected:
                self.gate.stop('unexpected_' + source + '_publisher')
                return
            if getattr(self,'egress',None) and self.egress['status'] in ('WAIT_HEARTBEAT','ACTIVE'):
                return  # The gate supplies the straight departure command itself.
            self.gate.command(source, (msg.linear.x, msg.linear.y, msg.linear.z,
                                      msg.angular.x, msg.angular.y, msg.angular.z), time.monotonic(),
                              header.get('latching') == '1')

    def heartbeat(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                accepted=self.gate.heartbeat(value.get('token'), value.get('sequence'), time.monotonic(),
                                    (getattr(msg, '_connection_header', {}) or {}).get('latching') == '1')
                if accepted and getattr(self,'egress',None) and self.egress['status']=='WAIT_HEARTBEAT':
                    self.egress['status']='ACTIVE'
        except (ValueError, AttributeError, TypeError):
            pass  # Invalid heartbeats never renew a lease.

    def on_scan(self, msg):
        with self.lock:
            self.scan = (time.monotonic(), msg.header.stamp.to_sec(), msg.header.frame_id)
            self.scan_msg = msg
            self.odom_at_scan = self.odom

    def on_odom(self, msg):
        now = time.monotonic()
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        with self.lock:
            previous = self.odom
            self.odom = (now, msg.header.stamp.to_sec(), msg.header.frame_id, v, w, p.x, p.y, yaw)
            self.tracking_velocity = None
            if previous is not None and previous[2] == self.odom[2]:
                interval = self.odom[1] - previous[1]
                if previous[1] > 0. and .015 <= interval <= .25:
                    measured = pose_velocity(previous[5:8], self.odom[5:8], interval)
                    if all(math.isfinite(rate) for rate in measured):
                        self.tracking_velocity = measured
            self.odom_history.append(self.odom)
            if self.gate.state == 'ARMED' and self.start_odom_pose is not None:
                if self.mode=='short':
                    fault = motion_bounds_fault(self.start_odom_pose, self.odom[5:8])
                else:
                    fault,self.travel=path_travel_fault(self.previous_odom_pose,self.odom[5:8],self.travel)
                    self.previous_odom_pose=self.odom[5:8]
                if fault:
                    self.gate.stop(fault)
            if math.isfinite(v) and math.isfinite(w) and abs(v) < .015 and abs(w) < .03:
                if self.still_since is None:
                    self.still_since = now
            else:
                self.still_since = None

    def on_goals(self, msg):
        with self.lock:
            self.goals = (time.monotonic(), any(s.status in (0, 1, 6, 7) for s in msg.status_list))

    def on_map(self, msg):
        try:
            raw_grid = grid = verify_map(msg, self.binding)
            if self.keepout is not None:
                if self.table_contour is not None:
                    raw_grid=grid=self.table_contour.apply(grid)
                grid=self.keepout.mask(grid)
                info=copy(msg.info)
                info.resolution,info.width,info.height=grid['resolution'],grid['width'],grid['height']
                planning=OccupancyGrid(header=msg.header,info=info,data=grid['data'])
                self.planning_map_pub.publish(planning)
            fault = None
        except Exception as exc:
            fault = 'map_binding_failed:' + str(exc)
        with self.lock:
            self.map_fault = fault
            if not fault:
                self.raw_map_grid, self.map_grid = raw_grid, grid
            if fault:
                self.gate.stop(fault)

    def monitor_health(self):
        master = rosgraph.Master(rospy.get_name())
        while not self.stopping.is_set() and not rospy.is_shutdown():
            try:
                pubs, subs, _ = master.getSystemState()
                transform = self.buffer.lookup_transform('map', 'base_footprint', rospy.Time(0))
                age = rospy.Time.now().to_sec() - transform.header.stamp.to_sec()
                fault = None if -1.1 <= age <= .5 else 'stale_map_TF'
                with self.lock:
                    self.graph = (dict(pubs), dict(subs))
                    self.graph_at = self.tf_at = time.monotonic()
                    self.tf_fault = fault
                    p=transform.transform.translation
                    q=transform.transform.rotation
                    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    self.map_xy=(p.x,p.y)
                    self.map_pose=(p.x,p.y,yaw)
            except Exception:
                pass  # The output thread stops on monitor expiry even if this thread blocks.
            self.stopping.wait(.1)

    def health(self, require_still=False, require_idle=False):
        now, ros_now = time.monotonic(), rospy.Time.now().to_sec()
        if self.graph is None or now - self.graph_at > .7:
            return 'graph_check_expired'
        pubs, subs = self.graph
        others = [n for n in pubs.get('/cmd_vel', []) if n != rospy.get_name()]
        if others:
            return 'other_cmd_vel_publishers:' + ','.join(others)
        if '/spark_base_server' not in subs.get('/cmd_vel', []):
            return 'base_driver_not_subscribed'
        if not self.path_control:
            if pubs.get('/suat/navigation/raw_cmd_vel', []) != ['/move_base']:
                return 'raw_navigation_owner_mismatch'
            if pubs.get('/suat/navigation/smoothed_cmd_vel', []) != ['/suat_navigation_nodelet_manager']:
                return 'smoother_owner_mismatch'
        if pubs.get('/map', []) != ['/map_server'] or self.map_fault:
            return self.map_fault or 'map_owner_mismatch'
        if self.keepout is not None and (pubs.get(PLANNING_MAP_TOPIC,[]) != [rospy.get_name()]
                                         or '/move_base' not in subs.get(PLANNING_MAP_TOPIC,[])):
            return 'central_pickup_keepout_map_not_connected'
        clients_fault = navigation_clients_fault(pubs,self.owner)
        if clients_fault:
            return clients_fault
        streams = [('odom', self.odom, 'odom')]
        # The formal path controller uses lidar through AMCL and the planning
        # map.  A missing or self-occluded scan is not an execution obstacle and
        # therefore cannot revoke an already accepted route.
        if not self.path_control:
            streams.insert(0, ('scan', self.scan, 'laser_frame'))
        for name, item, frame in streams:
            if item is None or now-item[0] > .4 or not -.1 <= ros_now-item[1] <= .5 or item[2].lstrip('/') != frame:
                return 'stale_or_invalid_' + name
        if not all(math.isfinite(v) for v in self.odom[3:]):
            return 'invalid_odometry_velocity'
        if abs(self.odom[3]) > self.gate.MAX_V+.04 or abs(self.odom[4]) > self.gate.MAX_W+.15:
            return 'odometry_exceeds_configured_speed'
        if self.tf_fault or now-self.tf_at > .5:
            return self.tf_fault or 'TF_check_expired'
        if not self.path_control:
            if self.goals is None or now-self.goals[0] > 1.0:
                return 'move_base_status_expired'
            if require_idle and self.goals[1]:
                return 'existing_active_goal'
        if require_still:
            still = (self.pose_stop(now) is not None if self.fast_handoff
                     else self.still_since is not None and now-self.still_since>=.5)
            if not still:
                return 'base_not_stationary'
        return None

    def pose_stop(self, now):
        return stopped_pose(self.odom_history,now,self.last_motion_at)

    def inputs_clear(self):
        # A fresh stack has no previous command to drain. After its first lease,
        # retain independently observed raw/smoothed zeros through the handoff.
        if self.path_control:
            return True
        if not self.has_armed:
            return all(values is None or all(abs(value)<=1e-8 for value in values)
                       for values in self.input_samples.values())
        return all(values is not None and all(abs(value)<=1e-8 for value in values)
                   for values in self.input_samples.values())

    def owner_request(self, request):
        return (getattr(request,'_connection_header',{}) or {}).get('callerid')==self.owner

    def arm(self, request):
        with self.lock:
            was_disarmed = self.gate.state == 'DISARMED'
            try:
                if self.path_control or not self.owner_request(request):
                    raise ValueError('external velocity input is disabled for this navigation owner/profile')
                if not self.inputs_clear():raise ValueError('previous navigation inputs are not zero')
                token = self.gate.arm(time.monotonic(), self.health(True, True))
                self.start_odom_pose = self.odom[5:8]
                self.previous_odom_pose=self.start_odom_pose
                self.travel=0.
                self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1, latch=False)
                self.has_armed=True
                return TriggerResponse(True, json.dumps({'token':token,'linear_cap_mps':self.gate.lease_v,
                                                        'angular_cap_radps':self.gate.lease_w}))
            except Exception as exc:
                if was_disarmed and self.gate.state == 'ARMED':
                    self.gate.stop('output_publisher_creation_failed')
                return TriggerResponse(False, str(exc))

    def stop(self, _):
        with self.lock:
            self.gate.stop('explicit_stop')
            if self.pub is not None:
                self.pub.publish(Twist())
            self.close_ros2_route()
        return TriggerResponse(True, 'Output stopped and latched; only the owning client cancels its goal.')

    def egress_scan_pose(self):
        if self.scan is None or not self.odom_history:
            raise ValueError('起步扫描或里程计尚未收到')
        stamp=self.scan[1]
        history=[o for o in self.odom_history if o[2].lstrip('/')=='odom' and math.isfinite(o[1])]
        for left,right in zip(history,history[1:]):
            if left[1]<=stamp<=right[1] and 0<right[1]-left[1]<=.20:
                t=(stamp-left[1])/(right[1]-left[1])
                yaw_delta=math.atan2(math.sin(right[7]-left[7]),math.cos(right[7]-left[7]))
                self.odom_at_scan=(right[0],stamp,'odom',
                    left[3]+t*(right[3]-left[3]),left[4]+t*(right[4]-left[4]),
                    left[5]+t*(right[5]-left[5]),left[6]+t*(right[6]-left[6]),left[7]+t*yaw_delta)
                return self.odom_at_scan[5:8]
        nearest=min(history,key=lambda o:abs(o[1]-stamp)) if history else None
        if nearest is None or abs(nearest[1]-stamp)>MAX_EGRESS_SCAN_ODOM_SKEW_S:
            raise ValueError('起步扫描与里程计时间未对齐: skew='+str(None if nearest is None else stamp-nearest[1]))
        self.odom_at_scan=nearest
        return nearest[5:8]

    def on_local_map(self,msg):
        q=msg.info.origin.orientation
        angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if msg.header.frame_id.lstrip('/') not in ('map','odom') or abs(angle)>1e-5:
            return
        with self.lock:
            self.local_frame=msg.header.frame_id.lstrip('/')
            self.local_grid={'resolution':msg.info.resolution,'width':msg.info.width,'height':msg.info.height,
                'origin':[msg.info.origin.position.x,msg.info.origin.position.y],
                'data':[100 if v==100 else -1 if v<0 else 0 for v in msg.data]}
            self.local_grid_at=time.monotonic()

    def on_local_update(self,msg):
        with self.lock:
            g=self.local_grid
            if g is None or msg.header.frame_id.lstrip('/')!=self.local_frame:return
            if msg.x+msg.width>g['width'] or msg.y+msg.height>g['height']:return
            for j in range(msg.height):
                for i in range(msg.width):
                    v=msg.data[j*msg.width+i]
                    g['data'][(msg.y+j)*g['width']+msg.x+i]=100 if v==100 else -1 if v<0 else 0
            self.local_grid_at=time.monotonic()

    def begin_a_egress(self, request):
        """Recover initial wall contact along a live recorded-goal path prefix."""
        with self.lock:
            started_here=False
            try:
                if self.path_control or self.mode!='field' or not self.owner_request(request):
                    raise ValueError('only the field owner may start A departure')
                if not self.inputs_clear():raise ValueError('previous navigation inputs are not zero')
                fault=self.health(True,True)
                if fault:raise ValueError(fault)
                if self.map_grid is None or self.scan_msg is None:raise ValueError('map or scan unavailable')
                transform=self.buffer.lookup_transform('map','base_footprint',rospy.Time(0)).transform
                q=transform.rotation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                pose=[transform.translation.x,transform.translation.y,yaw]
                prefix=rospy.get_param('~path_prefix_target',None)
                radius=float(rospy.get_param('/move_base/global_costmap/robot_radius',.20))+float(
                    rospy.get_param('/move_base/global_costmap/footprint_padding',.02))
                if prefix is not None:
                    if len(prefix)!=3 or not all(math.isfinite(v) for v in prefix):
                        raise ValueError('path prefix requires an explicit finite target')
                    if math.dist(pose[:2],prefix[:2])>.65:
                        raise ValueError('path prefix exceeds 65cm')
                    planned=contact_path(self.map_grid,pose,[prefix[:2]],radius)
                    if not planned['escaped_initial_overlap']:
                        raise ValueError('prefix does not reach a clear handoff footprint')
                    if self.local_grid is None or time.monotonic()-self.local_grid_at>1.5:
                        raise ValueError('live local costmap missing for contact recovery')
                    planned.update(start=pose,end=prefix,execution_mode='AUTOMATIC_GOAL_PATH_PREFIX')
                else:
                    anchor=yaml.safe_load((self.workspace_root/'data/waypoints/start_pose_A.yaml').read_text())['pose']
                    anchor_check(pose,anchor)
                    planned=map_departure(self.map_grid,pose,radius)
                laser=self.buffer.lookup_transform('base_footprint','laser_frame',rospy.Time(0)).transform
                q=laser.rotation
                laser_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                laser_pose=(laser.translation.x,laser.translation.y,laser_yaw)
                checked=scan_departure(self.scan_msg,radius,DISTANCE,laser_pose,report_block=prefix is not None)
                reference_pose=self.egress_scan_pose()
                token=self.gate.arm(time.monotonic(),None)
                started_here=True
                self.start_odom_pose=self.odom[5:8]
                self.previous_odom_pose=self.start_odom_pose
                self.travel=0.
                egress_id=uuid.uuid4().hex
                self.egress={'id':egress_id,'status':'WAIT_HEARTBEAT','started':time.monotonic(),
                             'origin':self.start_odom_pose,'distance':0.,'radius':radius,
                             'laser_pose':laser_pose,'rear_points':checked['rear_points'],
                             'rear_reference_pose':reference_pose,'contact_walls':checked['contact_walls'],'error':None,
                             'echo_hold':None,'validated_echo_keys':set(),'forward_pause_count':0,'rear_pause_count':0,
                             'last_forward_block':None,'last_rear_block':None,
                             'last_echo_coverage':None,
                             'nonzero_velocity_published':False,
                             'command_v':0.,'command_at':time.monotonic()}
                if prefix is not None:
                    ox,oy,oa=self.start_odom_pose
                    a=oa-pose[2]; c,s=math.cos(a),math.sin(a)
                    dx,dy=prefix[0]-pose[0],prefix[1]-pose[1]
                    self.egress['target_odom']=[ox+c*dx-s*dy,oy+s*dx+c*dy]
                    self.egress['target_map']=list(prefix)
                    self.egress['command_w']=0.
                    self.egress['map_origin']=pose
                    self.egress['local_frame']=self.local_frame
                    g=self.local_grid
                    ref=set() # Only the original saved-map wall component is exempt.
                    # The obstacle layer clears the robot's footprint, including
                    # original wall cells. Preserve those walls from the saved
                    # map so their reappearance is not a new false obstruction.
                    cached={};contact_path(self.map_grid,pose,[prefix[:2]],radius,_cache=cached)
                    mg=self.map_grid;mr=mg['resolution'];mx,my=mg['origin']
                    for i,j in cached['walls']:
                        px,py=mx+(i+.5)*mr,my+(j+.5)*mr
                        if self.local_frame=='odom':
                            px,py=ox+c*(px-pose[0])-s*(py-pose[1]),oy+s*(px-pose[0])+c*(py-pose[1])
                        ref.add((math.floor((px-g['origin'][0])/g['resolution']),
                                 math.floor((py-g['origin'][1])/g['resolution'])))
                    self.egress['wall_reference']=(*g['origin'],g['resolution'],ref)
                    origin=pose if self.local_frame=='map' else self.start_odom_pose
                    target=prefix if self.local_frame=='map' else self.egress['target_odom']
                    contact_path(g,origin,[target],radius,self.egress['wall_reference'],static_contact=True)
                self.pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1,latch=False)
                # Internal departure does not create upstream planner commands;
                # preserve whether an earlier external lease needs draining.
                return TriggerResponse(True,json.dumps({'token':token,'egress_id':egress_id,'plan':planned}))
            except Exception as exc:
                if started_here and self.gate.state=='ARMED':self.gate.stop('a_egress_start_failed')
                if started_here and self.pub is not None:
                    self.pub.publish(Twist());self.pub.unregister();self.pub=None
                return TriggerResponse(False,str(exc))

    def saved_map_footprints(self, radius, keepout_radius):
        if keepout_radius < radius:
            return ((self.raw_map_grid, radius), (self.map_grid, keepout_radius))
        return ((self.map_grid, radius),)

    def close_ros2_route(self):
        if self.route and isinstance(self.route['tracker'], Ros2Tracker):
            self.route['tracker'].close()

    def _verify_short_reverse(self, laser_pose, radius, remaining, now, *, self_return_radius=0.):
        if (self.scan is None or now-self.scan[0] > .30
                or not -.10 <= rospy.Time.now().to_sec()-self.scan[1] <= .35
                or self.scan[2].lstrip('/') != 'laser_frame'):
            raise ValueError('short reverse requires fresh rear laser coverage')
        scan_departure(self.scan_msg, radius, remaining+.025, laser_pose, initial_walls=[],
                       self_return_radius=self_return_radius)

    def _rear_laser_pose(self):
        laser = self.buffer.lookup_transform('base_footprint', 'laser_frame', rospy.Time(0)).transform
        q = laser.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return -laser.translation.x, -laser.translation.y, yaw+math.pi

    def _collection_nudge_corridor(self, origin, goal, distance, footprints, keepout_radius):
        heading = origin[2]
        axis = (math.cos(heading), math.sin(heading))
        goal[:] = [origin[0]+axis[0]*distance, origin[1]+axis[1]*distance, heading]
        length = distance + math.copysign(COLLECTION_NUDGE_RESERVE_M, distance)
        endpoint = (origin[0]+axis[0]*length, origin[1]+axis[1]*length)
        if (any(not StaticPlanner(grid, radius+POSE_RESERVE_M).segment_free(origin, endpoint)
                for grid,radius in footprints)
                or (self.keepout and not self.keepout.segment_clear(
                    origin, endpoint, keepout_radius+POSE_RESERVE_M))):
            raise ValueError('collection correction lacks straight braking clearance')

    def follow_path(self, request):
        with self.lock:
            tracker = None
            try:
                if not self.path_control or not self.owner_request(request):
                    raise ValueError('only the field path owner can start a route')
                fault=self.health(True,True)
                if fault:
                    raise ValueError(fault)
                if self.gate.state!='DISARMED':
                    raise ValueError('previous route has not released control')
                spec=rospy.get_param('~route_request')
                points,goal=spec['points'],spec['goal']
                xy,angle=spec['xy_tolerance'],spec['yaw_tolerance']
                departure_heading = spec.get('departure_heading_rad')
                if (not 1<=len(points)<=2000 or len(goal)!=3
                        or any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in points)
                        or not all(math.isfinite(v) for v in goal)
                        or departure_heading is not None and not math.isfinite(departure_heading)
                        or not .005<=xy<=.08 or not .04<=angle<=.15
                        or math.dist(points[-1],goal[:2])>1e-5
                        or math.dist(points[0],self.map_pose[:2])>.035
                        or sum(math.dist(a,b) for a,b in zip(points,points[1:]))>8.):
                    raise ValueError('invalid or stale verified navigation path')
                now=time.monotonic()
                footprint_padding = float(rospy.get_param('/move_base/global_costmap/footprint_padding',.02))
                chassis_radius = float(rospy.get_param('/move_base/global_costmap/robot_radius',.20))
                radius = chassis_radius + footprint_padding
                if not math.isfinite(radius) or not 0. < chassis_radius <= radius:
                    raise ValueError('invalid competition footprint')
                base_radius = radius
                loaded_radius = spec.get('loaded_radius_m')
                if loaded_radius is not None:
                    if (type(loaded_radius) not in (int, float) or not math.isfinite(loaded_radius)
                            or loaded_radius < radius or spec['contact_end']):
                        raise ValueError('invalid loaded path footprint')
                    radius = loaded_radius
                keepout_radius = radius
                if loaded_radius is not None and self.keepout is not None:
                    keepout_radius = self.keepout.radius_for_payload(base_radius, radius,
                        spec.get('payload_lowest_overhang_mm'))
                fixed_arm_transport = spec.get('fixed_arm_transport') is True
                if fixed_arm_transport:
                    if (loaded_radius is None or self.keepout is None or spec.get('reverse_short')
                            or 'pickup_depth' in spec):
                        raise ValueError('invalid fixed arm transport footprint')
                    keepout_radius = base_radius
                    actual_points = [self.map_pose[:2], *points]
                    walls_checker = StaticPlanner(self.raw_map_grid, radius=radius)
                    for a,b in zip(actual_points, actual_points[1:]):
                        if not self.keepout.raster_segment_clear(a,b,radius):
                            raise ValueError('fixed arm path crosses the physical pickup array')
                        if not walls_checker.segment_free(a,b):
                            raise ValueError('fixed arm path overlaps saved-map obstacles')
                west_arrival = spec.get('west_arrival', False)
                if west_arrival and (self.keepout is None or not self.keepout.uses_measured_pickup_face(goal)
                                     or self.keepout.raster_distance(goal) <= keepout_radius):
                    raise ValueError('pickup station goal lacks measured brick clearance')
                pickup_terminal_margin = (min(POSE_RESERVE_M,
                    .5 * (self.keepout.raster_distance(goal) - keepout_radius)) if west_arrival else 0.)
                origin=self.map_pose
                odom=self.odom[5:8]
                contact_end=None
                walls={}
                footprints = self.saved_map_footprints(radius, keepout_radius)
                keepout_exit = spec.get('keepout_departure_end')
                depth_advance = None
                if 'pickup_depth' in spec:
                    view = spec['pickup_depth']
                    if (self.keepout is None or keepout_exit or west_arrival or spec['contact_end']
                            or len(points) != 2 or not isinstance(view,dict)):
                        raise ValueError('pickup depth evidence requires one direct path from the stopped pose')
                    if 'odom_pose' in view:
                        # Preserve the requested distance in the newest map
                        # estimate. The depth check still binds to the exposure
                        # odometry and verifies the full new sweep.
                        length = math.dist(points[0],goal[:2])
                        x,y,heading=origin
                        goal=[x+length*math.cos(heading),y+length*math.sin(heading),heading]
                        points=[origin[:2],goal[:2]]
                    elif math.dist(points[0],origin[:2]) > .005:
                        raise ValueError('pickup depth route start changed after planning')
                    depth_advance = checked_advance(
                        view, origin, goal, rospy.Time.now().to_sec(),
                        self.raw_map_grid, self.keepout, radius,
                        base_radius-footprint_padding, odom_pose=list(odom))
                    footprints = ((self.raw_map_grid, radius),)
                elif keepout_exit is not None:
                    if (self.keepout is None or len(keepout_exit) != 2 or len(points) < 2
                            or math.dist(keepout_exit, points[1]) > 1e-5
                            or math.dist(origin[:2], keepout_exit) > .60
                            or not self.keepout.departure_path_clear([origin, keepout_exit],
                                    keepout_radius, allow_initial=True, allow_overlap=True)
                            or not StaticPlanner(self.raw_map_grid, radius=radius).segment_free(origin, keepout_exit)):
                        raise ValueError('central departure does not clear the saved-map footprint')
                    footprints = ((self.raw_map_grid, radius),)
                elif (self.keepout is not None and self.keepout.uses_measured_pickup_face(origin)
                        and self.keepout.distance(origin) <= keepout_radius):
                    segments = [origin[:2], *points[1:]]
                    if (self.keepout.uses_measured_pickup_face(goal)
                            and self.keepout.distance(goal) <= keepout_radius):
                        clear = (self.keepout.raster_distance(origin) > keepout_radius
                                 and all(self.keepout.raster_segment_clear(a, b, keepout_radius)
                                         for a, b in zip(segments, segments[1:])))
                    else:
                        clear = self.keepout.departure_path_clear(
                            segments, keepout_radius, allow_initial=True)
                    if not clear:
                        raise ValueError('path does not clear the measured brick edge from the actual pose')
                    footprints = ((self.raw_map_grid, radius),)
                if any(not goal_is_free(grid,*origin[:2],radius=map_radius)
                       for grid,map_radius in footprints):
                    contact_end=spec['contact_end']
                    if len(contact_end)!=2 or math.dist(origin[:2],contact_end)>.65:
                        raise ValueError('no bounded contact prefix')
                    proof=contact_path(self.map_grid,origin,[contact_end],radius,_cache=walls)
                    if not proof['escaped_initial_overlap']:
                        raise ValueError('path prefix does not clear original wall contact')
                tracker_args = (points,goal[2],xy,angle,self.speed,contact_end or keepout_exit)
                collection_yaw_only = spec.get('collection_yaw_only') is True
                if collection_yaw_only and (loaded_radius is None or contact_end or keepout_exit
                        or math.dist(origin[:2],goal[:2]) > xy
                        or any(math.dist(p,goal[:2]) > 1e-6 for p in points)):
                    raise ValueError('collection view requires a verified loaded pivot')
                reverse = None
                release_reverse = spec.get('release_reverse') is True
                nudge = spec.get('collection_nudge_m')
                collection_nudge = None
                if nudge is not None:
                    if (type(nudge) not in (int,float) or not .02 <= abs(nudge) <= .10
                            or loaded_radius is None or len(points)!=2 or contact_end or keepout_exit
                            or depth_advance is not None or spec.get('reverse_short')
                            or abs(angle_error(goal[2],origin[2]))>.06
                            or abs(math.dist(points[0],goal[:2])-abs(nudge))>.005):
                        raise ValueError('collection correction requires a straight local target')
                    self._collection_nudge_corridor(origin, goal, nudge, footprints, keepout_radius)
                    rear_laser = self._rear_laser_pose() if nudge < 0. else None
                    if rear_laser is not None:
                        try:
                            self._verify_short_reverse(rear_laser,radius,abs(nudge),now,
                                                       self_return_radius=chassis_radius)
                        except ValueError as exc:
                            raise ValueError('collection correction rear clearance unavailable: '+str(exc)) from exc
                    collection_nudge = dict(distance=nudge, tolerance=xy, laser_pose=rear_laser,
                                            chassis_radius=chassis_radius, command_speed=0., braking=False)
                reverse_self_return_radius = chassis_radius if release_reverse else 0.
                stow_after_m = spec.get('reverse_stow_after_m')
                if release_reverse and (spec.get('reverse_short') is not True or loaded_radius is None):
                    raise ValueError('release reverse requires the extended arm footprint and a straight rear route')
                if spec.get('reverse_short') is True:
                    distance, lateral = local_xy(origin, goal)
                    if (len(points)!=2 or not -.12 <= distance <= -.015
                            or abs(lateral)>.005 or abs(angle_error(goal[2],origin[2]))>.06
                            or contact_end or keepout_exit or depth_advance is not None):
                        raise ValueError('short reverse requires a straight, rear-facing local segment')
                    if stow_after_m is not None and (not release_reverse
                            or type(stow_after_m) not in (int,float) or not 0. <= stow_after_m < -distance):
                        raise ValueError('reverse stow distance is outside the verified rear route')
                    laser_pose=self._rear_laser_pose()
                    maximum = spec.get('release_reverse_braking_reserve_m',.025) if release_reverse else .025
                    if type(maximum) not in (int,float) or not .025 <= maximum <= .30:
                        raise ValueError('invalid post-release braking reserve')
                    reserves = [maximum] + [r for r in (.20,.10,.025) if r < maximum]
                    checkers = [StaticPlanner(g,r) for g,r in footprints]
                    for reserve in reserves:
                        endpoint = (goal[0]-reserve*math.cos(origin[2]),
                                    goal[1]-reserve*math.sin(origin[2]))
                        if (any(not c.segment_free(origin,endpoint) for c in checkers)
                                or (self.keepout and not self.keepout.segment_clear(origin,endpoint,keepout_radius))):
                            last_error = 'reverse path or braking reserve overlaps the map footprint'
                            continue
                        try:
                            self._verify_short_reverse(laser_pose,radius,-distance+reserve-.025,now,
                                                       self_return_radius=reverse_self_return_radius)
                        except ValueError as exc:
                            last_error = str(exc)
                            continue
                        break
                    else:
                        raise ValueError(last_error)
                    reverse=(-distance, laser_pose, reserve)
                    speed=dict(self.speed, linear=self.speed['linear'] if release_reverse
                               else min(self.speed['linear'],.08), angular=.30)
                    tracker_points = [points[0],endpoint] if reserve>.025 else points
                    tracker_args=(tracker_points,goal[2]+math.pi,xy,angle,speed,None)
                    departure_heading=None
                options = dict(capture_at_goal_tolerance=west_arrival or collection_yaw_only,
                               departure_heading=departure_heading)
                if collection_nudge is None:
                    if self.ros2_endpoint:
                        tracker = Ros2Tracker(self.ros2_endpoint,*tracker_args,**options)
                    else:
                        tracker = PathTracker(*tracker_args,**options)
                token=self.gate.arm(now)
                self.last_motion_at = now
                try:
                    self.pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1,latch=False)
                except Exception:
                    self.gate.stop('output_publisher_creation_failed')
                    raise
                self.start_odom_pose=self.previous_odom_pose=odom
                self.travel=0.
                self.route={'id':uuid.uuid4().hex,'status':'ACTIVE','error':None,'at':now,
                            'tracker':tracker,'radius':radius,'origin':origin,'odom_origin':odom,
                            'central_keepout_radius_m':keepout_radius,
                            'fixed_arm_transport':fixed_arm_transport,
                            'west_arrival':west_arrival,
                            'pickup_terminal_margin_m':pickup_terminal_margin,
                            'pickup_depth_advance_m':depth_advance,
                            'short_reverse':reverse,
                            'collection_nudge':collection_nudge,
                            'collection_yaw_only':collection_yaw_only,
                            'release_reverse':release_reverse,'reverse_stow_after_m':stow_after_m,
                            'reverse_braking':None,
                            'release_reverse_reserve_m':reverse[2] if release_reverse else None,
                            'reverse_self_return_radius_m':reverse_self_return_radius,
                            'arm_transit_ready': False,
                            'keepout_departure':keepout_exit is not None,
                            'walls':walls,
                            'contact':contact_end is not None,'moving':False,'peak_mps':0.,
                            'reversals':0,'last_turn':0,'peak_radps':0.,
                            'control_cycles':0,'control_cpu_s':0.,'max_cycle_gap_s':0.,
                            'feedback_received_at':None,
                            'feedback_timing':{'samples':0,'reused_samples':0,'odom_age_sum_s':0.,
                                               'odom_age_max_s':0.,'ros2_step_rtt_sum_s':0.,
                                               'ros2_step_rtt_max_s':0.},
                            'first_control':True,'moving_turn_s':0.,'turn_only_s':0.}
                return TriggerResponse(True,json.dumps({'token':token,'route_id':self.route['id'],
                                                        'applied_goal':goal,
                                                        'applied_radius_m': radius,
                                                        'central_keepout_radius_m': keepout_radius}))
            except Exception as exc:
                if isinstance(tracker, Ros2Tracker):
                    tracker.close()
                return TriggerResponse(False,str(exc))

    def local_point(self, point, map_pose, odom_pose):
        if self.local_frame=='map':
            return tuple(point[:2])
        dx,dy=point[0]-map_pose[0],point[1]-map_pose[1]
        rotation=odom_pose[2]-map_pose[2]
        c,s=math.cos(rotation),math.sin(rotation)
        return (odom_pose[0]+c*dx-s*dy,odom_pose[1]+s*dx+c*dy)

    def _collection_nudge_output(self, route, now, dt):
        nudge = route['collection_nudge']
        odom = self.odom[5:8]
        start = route['odom_origin']
        direction = math.copysign(1., nudge['distance'])
        length = abs(nudge['distance'])
        travel, lateral = local_xy(start, odom)
        progress = direction*travel
        room = length + COLLECTION_NUDGE_RESERVE_M - progress
        if (room < 0. or progress < -POSE_RESERVE_M or abs(lateral)>POSE_RESERVE_M
                or abs(angle_error(odom[2],start[2]))>.07):
            raise ValueError('collection correction left its verified straight corridor')
        velocity = (self.tracking_velocity or self.odom[3:5])[0]
        decel = self.speed['accel_linear']
        latency = RELEASE_REVERSE_BRAKING_LATENCY_S
        route['peak_mps'] = max(route['peak_mps'], abs(velocity))
        if progress >= length-nudge['tolerance']:
            nudge['braking'] = True
        if nudge['laser_pose'] is not None:
            scan_room = room
            if nudge['braking']:
                scan_room = min(room, .025+abs(velocity)*latency+velocity*velocity/(2.*decel))
            self._verify_short_reverse(nudge['laser_pose'],route['radius'],max(0.,scan_room-.025),now,
                                       self_return_radius=nudge['chassis_radius'])
        if nudge['braking']:
            if self.pose_stop(now) is not None:
                route.update(status='COMPLETED', collection_nudge_stop_m=travel)
                self.gate.stop('collection_correction_stopped')
                return 0.,0.
            return self.gate.departure_output(now,0.)
        if abs(velocity)>braking_speed(room,decel,latency)+.01:
            raise ValueError('collection correction exceeds its verified braking distance')
        v = min(.08, self.speed['linear'], nudge['command_speed']+decel*dt,
                braking_speed(length-progress,decel,latency))
        nudge['command_speed'] = v
        v,w = self.gate.departure_output(now,direction*v,reverse=direction<0.)
        route['moving'] |= abs(v)>0.
        return v,w

    def route_output(self, now):
        route=self.route
        if not route or route['status']!='ACTIVE':
            return 0.,0.
        try:
            fault=self.health()
            if self.gate.state!='ARMED' or fault:
                raise ValueError(fault or self.gate.reason)
            if self.gate.sequence<0:
                return self.gate.departure_output(now,0.)
            pose=self.map_pose
            radius=route['radius']
            route['contact'] = route['contact'] and not goal_is_free(
                self.map_grid,*pose[:2],radius=radius)
            tracker=route['tracker']
            measured_v,measured_w=self.odom[3:5]
            gap=now-route['at']
            dt=min(.10,gap)
            route['at']=now
            if not route['first_control']:
                route['max_cycle_gap_s']=max(route['max_cycle_gap_s'],gap)
            route['first_control']=False
            if route.get('collection_nudge') is not None:
                return self._collection_nudge_output(route,now,dt)
            if (route.get('collection_yaw_only')
                    and math.dist(self.odom[5:7], route['odom_origin'][:2]) > .015):
                raise ValueError('collection pivot moved outside its verified position')
            clearance = None
            keepout_radius = route['central_keepout_radius_m']
            if route.get('fixed_arm_transport') and self.keepout.raster_distance(pose) <= radius:
                raise ValueError('fixed arm transport reached the physical pickup array')
            if route['keepout_departure'] and self.keepout.distance(pose) > keepout_radius:
                route['keepout_departure'] = False
                route['keepout_departure_completed_at'] = now
            leaving_keepout = route['keepout_departure']
            if route['west_arrival'] and not leaving_keepout and (tracker.near_goal or math.dist(pose[:2], tracker.points[-1]) <= .16):
                if self.keepout.raster_distance(pose) <= keepout_radius:
                    raise ValueError('pickup station stopped inside the measured footprint')
                clearance = self.keepout.pickup_forward_clearance(
                    pose, keepout_radius + route['pickup_terminal_margin_m'])
            advance = route.get('pickup_depth_advance_m')
            if advance is not None:
                travelled, lateral = local_xy(route['odom_origin'], self.odom[5:8])
                if (abs(lateral) > POSE_RESERVE_M or travelled >= advance
                        or abs(angle_error(self.odom[7], route['odom_origin'][2])) > .14):
                    raise ValueError('pickup motion left its verified straight approach')
                clearance = advance - max(0., travelled)
            control_v,control_w=self.tracking_velocity or (measured_v,measured_w)
            reverse = route['short_reverse']
            release_reverse = route['release_reverse']
            reverse_speed_cap = .08
            if reverse:
                distance, laser_pose, reserve = reverse
                progress, lateral = local_xy(route['odom_origin'], self.odom[5:8])
                if (abs(lateral)>.015 or -progress>distance+reserve
                        or abs(angle_error(self.odom[7],route['odom_origin'][2]))>.14):
                    raise ValueError('short reverse left its verified rear corridor')
                clearance=max(0.,distance+reserve+progress)
                pose=(*pose[:2],pose[2]+math.pi)
                control_v=-control_v
                scan_sweep = clearance
                if release_reverse:
                    decel = self.speed['accel_linear']
                    latency = RELEASE_REVERSE_BRAKING_LATENCY_S
                    verified_speed = braking_speed(clearance,decel,latency)
                    route['peak_mps']=max(route['peak_mps'],abs(control_v))
                    recovery = route['reverse_braking']
                    if reserve>.025 and -progress>=distance and recovery != 'target_settling':
                        route['reverse_braking'] = recovery = 'target_settling'
                        route['reverse_brake_at'] = now
                        self.last_motion_at = now
                    if recovery == 'target_settling':
                        speed = abs(control_v)
                        scan_sweep = min(clearance, .025 + speed*latency + speed*speed/(2.*decel))
                try:
                    self._verify_short_reverse(laser_pose,radius,max(0.,scan_sweep-.025),now,
                                               self_return_radius=route['reverse_self_return_radius_m'])
                except SweepBlocked as exc:
                    route['reverse_obstacle'] = {'point_in_reverse_frame':exc.point,
                                                 'scan_sweep_m':max(.025,scan_sweep)}
                    raise
                if release_reverse:
                    if recovery == 'target_settling':
                        tracker.v = tracker.w = 0.
                        route['arm_transit_ready'] = False
                        if self.pose_stop(now) is not None:
                            # The local straight-corridor heading bound above
                            # already applies. Do not turn to correct map yaw.
                            route.update(status='COMPLETED',release_reverse_stop_m=-progress)
                            self.gate.stop('release_reverse_stopped')
                            self.close_ros2_route()
                            return 0.,0.
                        return self.gate.departure_output(now,0.)
                    if control_v > verified_speed+.01 and recovery != 'settling':
                        if recovery == 'slow_finish' or route['reverse_stow_after_m'] is not None:
                            raise ValueError('release reverse exceeds its verified braking distance')
                        route['reverse_braking'] = recovery = 'settling'
                        route['reverse_brake_at'] = now
                        self.last_motion_at = now
                    if recovery == 'settling':
                        tracker.v = tracker.w = 0.
                        route['arm_transit_ready'] = False
                        if self.pose_stop(now) is None:
                            return self.gate.departure_output(now,0.)
                        route['reverse_braking'] = recovery = 'slow_finish'
                        route['reverse_resume_at'] = now
                    speed_distance = clearance if reserve>.025 else max(0.,distance+progress)
                    reverse_speed_cap = min(self.speed['linear'],braking_speed(speed_distance,decel,latency))
                    if recovery == 'slow_finish':
                        reverse_speed_cap = min(reverse_speed_cap,.08)
            started=time.monotonic()
            v,w=tracker.command(pose,control_w,dt,route['contact'] or leaving_keepout,measured_v=control_v,
                                forward_clearance=clearance)
            if route.get('collection_yaw_only') and abs(v) > 1e-6:
                raise ValueError('collection pivot requested a translation')
            if self.ros2_endpoint:
                rtt=time.monotonic()-started
                received=self.odom[0]
                age=max(0.,now-received)
                timing=route['feedback_timing']
                timing['samples']+=1
                timing['reused_samples']+=int(received==route['feedback_received_at'])
                timing['odom_age_sum_s']+=age
                timing['odom_age_max_s']=max(timing['odom_age_max_s'],age)
                timing['ros2_step_rtt_sum_s']+=rtt
                timing['ros2_step_rtt_max_s']=max(timing['ros2_step_rtt_max_s'],rtt)
                route['feedback_received_at']=received
            if leaving_keepout:
                ahead = (pose[0]+.03*math.cos(pose[2]), pose[1]+.03*math.sin(pose[2]))
                if not self.keepout.moves_outward(pose, ahead):
                    tracker.v = v = 0.  # Rotate toward the planned exit before translating.
            if release_reverse:
                tracker.v = v = min(v, reverse_speed_cap)
                if v == 0.:
                    tracker.w = w = 0.
            if self.fast_handoff:
                arrived = (tracker.arrived(pose,0.,0.) and self.pose_stop(now) is not None)
            else:
                arrived = tracker.arrived(pose,measured_v,measured_w)
            if arrived:
                route['status']='COMPLETED'
                self.gate.stop('path_arrived')
                self.close_ros2_route()
                return 0.,0.
            v,w=self.gate.departure_output(now,-v if reverse else v,angular=w,reverse=bool(reverse),
                                           reverse_limit=self.speed['linear'] if release_reverse else .08)
            if self.gate.state=='ARMED':
                self.gate.reason='field_path'
            route['moving']|=abs(v)>0. or abs(w)>0.
            # The arm can join an already executing route. This flag never changes base commands.
            if release_reverse:
                stow_after_m = route['reverse_stow_after_m']
                route['arm_transit_ready'] = (stow_after_m is not None and v < 0.
                                              and control_v > .015 and -progress >= stow_after_m)
            else:
                route['arm_transit_ready'] = abs(v) > 0. and not route['contact'] and not leaving_keepout
            route['peak_mps']=max(route['peak_mps'],abs(measured_v))
            route['peak_radps']=max(route['peak_radps'],abs(measured_w))
            if abs(measured_w)>.05:
                key='moving_turn_s' if abs(measured_v)>.015 else 'turn_only_s'
                route[key]+=dt
                sign=1 if measured_w>0. else -1
                route['reversals']+=int(route['last_turn']==-sign)
                route['last_turn']=sign
            return v,w
        except Exception as exc:
            route.update(status='FAILED',error=str(exc),failed_at=now)
            self.gate.stop('field_path_control_fault')
            self.close_ros2_route()
            return 0.,0.

    def pause_for_near_echo(self, state, blocks, now, scan_pose):
        scan_stamp = self.scan[1]
        for block in blocks:
            state['last_' + block.side + '_block'] = dict(
                block.point, beam_count=block.beam_count, scan_stamp_s=scan_stamp,
                forward_distance_m=state['distance'], odom_pose=list(self.odom[5:8]))
        if any(block.beam_count > 1 for block in blocks):
            raise ValueError('起步扫掠同帧检测到多个阻挡点')
        for block in blocks:
            if block.point['range_m'] > SHORT_ECHO_M:
                raise block

        hold = state['echo_hold']
        if hold is None:
            hold = {'since': now, 'last_scan_stamp': -float('inf'), 'clear_scans': 0,
                    'points_odom': set(), 'sides': set(), 'beam_keys': set()}
            state['echo_hold'] = hold
        for block in blocks:
            hold['beam_keys'].add(round(block.point['bearing_rad'],2))
            if block.side not in hold['sides']:
                hold['sides'].add(block.side)
                state[block.side + '_pause_count'] += 1
            x, y = block.point['base_xy_m']
            ox, oy, yaw = scan_pose
            c, s = math.cos(yaw), math.sin(yaw)
            hold['points_odom'].add((ox + c*x - s*y, oy + s*x + c*y))
        state['last_echo_coverage'] = {'clear_scans': hold['clear_scans'], 'max_gap_m': None}
        state.update(command_v=0., command_at=now)

    def echo_hold_cleared(self, state, now, scan_pose, distance):
        hold = state['echo_hold']
        if hold is None:
            return True

        state.update(command_v=0., command_at=now)
        scan_stamp = self.scan[1]
        if scan_stamp <= hold['last_scan_stamp']:
            return False

        hold['last_scan_stamp'] = scan_stamp
        stationary_scan = (
            self.scan[0] - hold['since'] >= ECHO_RECHECK_SETTLE_S
            and self.still_since is not None and self.still_since <= self.scan[0]
            and abs(self.odom_at_scan[3]) <= .005 and abs(self.odom_at_scan[4]) <= .02
            and abs(self.odom[3]) <= .005 and abs(self.odom[4]) <= .02
        )
        gap = None
        if stationary_scan:
            ox, oy, yaw = scan_pose
            c, s = math.cos(yaw), math.sin(yaw)
            laser_x, laser_y, laser_yaw = state['laser_pose']
            bearings = []
            for px, py in hold['points_odom']:
                dx, dy = px - ox, py - oy
                lx, ly = c*dx + s*dy - laser_x, -s*dx + c*dy - laser_y
                bearings.append(math.atan2(ly, lx) - laser_yaw)
            gap = sweep_observation_gap(self.scan_msg, bearings, state['radius'],
                                        distance, state['laser_pose'],
                                        initial_walls=state['contact_walls'],
                                        reference_pose=state['rear_reference_pose'], current_pose=scan_pose)
        if gap is not None:
            hold['clear_scans'] += 1
            if hold['clear_scans'] >= ECHO_RECHECK_CLEAR_SCANS:
                state['validated_echo_keys'].update(hold['beam_keys'])
                state['echo_hold'] = None
        else:
            hold['clear_scans'] = 0
        state['last_echo_coverage'] = {'clear_scans': hold['clear_scans'], 'max_gap_m': gap}
        # Even the scan that completes confirmation receives a zero command.
        return False

    def update_a_egress(self, now):
        state=self.egress
        if not state or state['status'] not in ('WAIT_HEARTBEAT','ACTIVE'):
            return
        if self.gate.state!='ARMED':
            state.update(status='FAILED',error=self.gate.reason);return
        if now-state['started']>25.:
            state.update(status='FAILED',error='A起步超时');self.gate.stop('a_egress_timeout');return
        if state['status']=='WAIT_HEARTBEAT':return
        try:
            x0,y0,yaw0=state['origin'];x,y,yaw=self.odom[5:8]
            if state.get('target_odom') is not None:
                tx,ty=state['target_odom']; dx,dy=tx-x,ty-y
                remaining=math.hypot(dx,dy)
                state['distance']=math.hypot(x-x0,y-y0)
                if remaining<=.020:
                    state['status']='COMPLETED';state['command_w']=0.
                    self.gate.stop('goal_path_prefix_completed');return
                if self.local_grid is None or now-self.local_grid_at>1.5 or self.local_frame!=state['local_frame']:
                    raise ValueError('live local obstacle map expired during contact recovery')
                if self.local_frame=='odom':
                    origin=state['origin'];current=[x,y];target=[tx,ty]
                else:
                    tr=self.buffer.lookup_transform('map','base_footprint',rospy.Time(0)).transform
                    origin=state['map_origin'];current=[tr.translation.x,tr.translation.y];target=state['target_map'][:2]
                contact_path(self.local_grid,origin,[current,target],state['radius'],state['wall_reference'],static_contact=True)
                tr=self.buffer.lookup_transform('map','base_footprint',rospy.Time(0)).transform
                contact_path(self.map_grid,state['map_origin'],
                    [[tr.translation.x,tr.translation.y],state['target_map'][:2]],state['radius'])
                error=math.atan2(math.sin(math.atan2(dy,dx)-yaw),math.cos(math.atan2(dy,dx)-yaw))
                turn_limit = self.gate.MAX_W
                state['command_w']=max(-turn_limit,min(turn_limit,1.2*error))
                desired=0. if abs(error)>.15 else min(self.gate.MAX_V,.8*remaining)
                dt=max(0.,min(.1,now-state['command_at']))
                state['command_v']=min(desired,state['command_v']+self.egress_accel*dt)
                state['command_at']=now
                return
            dx,dy=x-x0,y-y0
            forward=dx*math.cos(yaw0)+dy*math.sin(yaw0)
            sideways=-dx*math.sin(yaw0)+dy*math.cos(yaw0)
            turn=abs(math.atan2(math.sin(yaw-yaw0),math.cos(yaw-yaw0)))
            state['distance']=forward
            if forward<-.01 or abs(sideways)>.04 or turn>.10:
                raise ValueError('A起步未保持向前直行')
            if forward>=DISTANCE:
                state['status']='COMPLETED';self.gate.stop('a_egress_completed');return
            hold = state['echo_hold']
            if hold is not None and now - hold['since'] >= ECHO_RECHECK_TIMEOUT_S:
                raise ValueError('起步扫掠近点复核超时')
            remaining = DISTANCE - max(0., forward)
            scan_pose = self.egress_scan_pose()
            checked = scan_departure(self.scan_msg, state['radius'], remaining,
                                     state['laser_pose'], report_block=True,
                                     initial_walls=state['contact_walls'],
                                     reference_pose=state['rear_reference_pose'], current_pose=scan_pose)
            blocks = []
            blocks.extend(checked['forward_blocks'])
            try:
                check_rear_clearance(state['rear_points'], checked['rear_points'],
                                     state['rear_reference_pose'], scan_pose,
                                     state['radius'], rear_beams=checked['rear_beams'])
            except SweepBlocked as block:
                blocks.extend(getattr(block,'blocks',[block]))
            # A confirmed isolated echo is reusable only while fresh adjacent rays
            # still bound its blind width. Solid/new obstacles are never masked.
            blocks=[block for block in blocks if not (
                block.beam_count==1 and block.point['range_m']<=SHORT_ECHO_M
                and round(block.point['bearing_rad'],2) in state['validated_echo_keys']
                and sweep_observation_gap(self.scan_msg,[block.point['bearing_rad']],
                    state['radius'],remaining,state['laser_pose'],
                    initial_walls=state['contact_walls'],
                    reference_pose=state['rear_reference_pose'],current_pose=scan_pose) is not None)]
            if blocks:
                self.pause_for_near_echo(state, blocks, now, scan_pose)
            if not self.echo_hold_cleared(state, now, scan_pose, remaining):
                return
            dt=max(0.,min(.1,now-state['command_at']))
            state['command_v']=min(self.gate.MAX_V,.8*remaining,state['command_v']+self.egress_accel*dt)
            state['command_at']=now
        except Exception as exc:
            state.update(status='FAILED',error=str(exc));self.gate.stop('a_egress_blocked')

    def release(self, request):
        with self.lock:
            try:
                if not self.owner_request(request):raise ValueError('only configured navigation owner may release')
                fault = self.health(True, True)
                if fault:
                    raise ValueError(fault)
                if not self.inputs_clear():raise ValueError('previous navigation inputs are not zero')
                self.gate.release(True, True)
                self.close_ros2_route()
                if self.pub is not None:
                    self.pub.publish(Twist())
                    self.pub.unregister()
                    self.pub = None
                return TriggerResponse(True, 'Released; a new explicit arm is required.')
            except Exception as exc:
                return TriggerResponse(False, str(exc))

    def loop(self):
        count = 0
        period = 1. / self.control_hz
        status_every = self.control_hz // 5
        while not self.stopping.wait(period) and not rospy.is_shutdown():
            with self.lock:
                if self.path_control:
                    active = self.route if self.route and self.route['status']=='ACTIVE' else None
                    cpu_started = time.thread_time()
                    v,w=self.route_output(time.monotonic())
                    if active is not None:
                        active['control_cycles']+=1
                        active['control_cpu_s']+=time.thread_time()-cpu_started
                else:
                    self.update_a_egress(time.monotonic())
                    if self.egress and self.egress['status'] in ('WAIT_HEARTBEAT','ACTIVE'):
                        v,w=self.gate.departure_output(time.monotonic(),self.egress['command_v'],self.health(),angular=self.egress.get('command_w',0.))
                    else:
                        v,w=self.gate.output(time.monotonic(), self.health())
                if not self.path_control and self.keepout is not None and self.gate.state=='ARMED' and self.map_xy is not None:
                    # The swept center stays within this radius for the next
                    # output/TF cycle and the configured braking distance.
                    speed=max(abs(v),abs(self.odom[3]))
                    reach=speed*(.15+time.monotonic()-self.tf_at)+speed*speed/(2*self.egress_accel)
                    if (not all(math.isfinite(p) for p in self.map_xy)
                            or self.keepout.distance(self.map_xy)<=self.keepout_radius+reach):
                        self.gate.stop('central_pickup_keepout_swept_footprint')
                        v=w=0.
                if self.pub is not None:
                    msg = Twist()
                    msg.linear.x, msg.angular.z = v, w
                    if v or w:
                        self.last_motion_at = time.monotonic()
                    self.pub.publish(msg)
                    if v > 0. and self.egress and self.egress['status'] == 'ACTIVE':
                        self.egress['nonzero_velocity_published'] = True
                if count % status_every == 0:
                    self.state_pub.publish(String(data=json.dumps({
                        'state': self.gate.state, 'reason': self.gate.reason,
                        'profile': self.profile,
                        'mode':self.mode,'speed_profile':self.speed_name,'travel_m':self.travel,
                        'owner':self.owner,'inputs_clear':self.inputs_clear(),
                        'workspace_root':str(Path(__file__).resolve().parents[5]),
                        'mission_keepout':self.keepout is not None,
                        'keepout_file':self.keepout_file,
                        'active_goal':(
                            self.route is not None and self.route.get('status') == 'ACTIVE'
                            if self.path_control
                            else None if self.goals is None else self.goals[1]),
                        'continuous_station_heading': True,
                        'tracking_runtime': 'ros2-jazzy' if self.ros2_endpoint else 'ros1-noetic',
                        'control_hz': self.control_hz,
                        'fast_handoff': self.fast_handoff,
                        'stationary_pose_evidence': self.pose_stop(time.monotonic()) if self.fast_handoff else None,
                        'execution_obstacle_policy': 'fixed_map_plan_only',
                        'loaded_footprint_routes': self.path_control,
                        'health': self.health(), 'route': None if self.route is None else {
                            key:self.route.get(key) for key in ('id','status','error','moving','arm_transit_ready','peak_mps',
                                'reversals','radius','central_keepout_radius_m','peak_radps',
                                'control_cycles','control_cpu_s','max_cycle_gap_s',
                                'moving_turn_s','turn_only_s','keepout_departure_completed_at',
                                'feedback_timing','reverse_braking','reverse_brake_at','reverse_resume_at',
                                'release_reverse_reserve_m','release_reverse_stop_m','reverse_obstacle',
                                'reverse_self_return_radius_m','collection_nudge_stop_m',
                                'pickup_terminal_margin_m')},
                        'egress':None if self.egress is None else {
                            'id':self.egress['id'], 'status':self.egress['status'], 'distance_m':self.egress['distance'],
                             'error':self.egress['error'],
                             'path_prefix_target_map':self.egress.get('target_map'),
                             'forward_waiting':'forward' in (self.egress['echo_hold'] or {}).get('sides', ()),
                             'rear_waiting':'rear' in (self.egress['echo_hold'] or {}).get('sides', ()),
                             'forward_pause_count':self.egress['forward_pause_count'],
                             'rear_pause_count':self.egress['rear_pause_count'],
                             'last_forward_block':self.egress['last_forward_block'],
                             'last_rear_block':self.egress['last_rear_block'],
                             'last_echo_coverage':self.egress['last_echo_coverage'],
                             'nonzero_velocity_published':self.egress['nonzero_velocity_published']},
                         'linear_cap_mps': self.gate.MAX_V,
                        'angular_cap_radps': self.gate.MAX_W,
                        'lease_linear_cap_mps':self.gate.lease_v,
                        'lease_angular_cap_radps':self.gate.lease_w})))
            count += 1

    def shutdown(self):
        self.stopping.set()
        with self.lock:
            self.gate.stop('shutdown')
            self.close_ros2_route()
            if self.pub is not None:
                self.pub.publish(Twist())
                time.sleep(.1)
                self.pub.unregister()


if __name__ == '__main__':
    rospy.init_node('suat_navigation_gate')
    Node()
    rospy.spin()
