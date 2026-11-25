#!/usr/bin/env python3
"""Map-bound long-distance points and routes. Planning is the default."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import threading
import time

import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction,MoveBaseGoal
from nav_msgs.msg import OccupancyGrid,Odometry
from nav_msgs.srv import GetPlan
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger
import tf2_ros

from suat_mission.navigation.navigation_map import load_binding,verify_map
from suat_mission.navigation.classification_contour import ClassificationContour
from suat_mission.navigation.navigation_gate import blocked_footprint_cell, goal_check_radius, goal_is_free
from suat_mission.navigation.navigation_budget import NavigationBudget
from suat_mission.navigation.navigation_profiles import (
    CONTROLLER_HZ, configured_global_planner, LOCAL_PLANNER_PLUGIN, PLANNER_NAMESPACE,
    speed_profile,leg_timeout,path_travel_fault,planner_speed_limits,
    local_planner_settings, planner_profile_matches, settings_match,
)
from suat_mission.navigation.navigation_test_geometry import arrival_error,arrival_confirmed
from suat_mission.navigation.field_routes import validate_route,StaticPlanner
from suat_mission.navigation.navigation_executor import NavigationExecutor
from suat_mission.contracts import ActionContext
from suat_mission.navigation.corner_egress import contact_path,contact_handoffs,handoff_backtrack_m
from suat_mission.navigation.pickup_keepout import (
    KEEP_OUT_FILE, PLANNING_MAP_TOPIC, PickupKeepout, is_pickup_station,
    pickup_stage_candidates,
)
from suat_mission.navigation.path_tracker import angle_error, goal_approach_candidates, heading_departure, rounded_path
from suat_mission.navigation.pickup_depth import checked_advance
from suat_mission.navigation.stationary_pose import current_stop
from suat_mission.navigation.stations import PICKUP_TRACKING_TOLERANCE_M


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def terminal_braking(commands, odometry, stationary):
    """Use the final decreasing command ramp and the confirmed stop in odom."""
    if not stationary or not commands or not odometry:
        return {}
    times = [row[0] for row in odometry]
    stopped = odometry[-1]
    result = {}
    for axis, title in ((1, 'linear'), (2, 'angular')):
        last_moving = next((i for i in range(len(commands)-1, -1, -1)
                            if abs(commands[i][axis]) > 1e-6), None)
        if last_moving is None or last_moving + 1 == len(commands):
            continue
        zero = last_moving + 1
        if not times[0] <= commands[zero][0] <= times[-1]:
            continue
        ramp = zero
        while ramp > 0 and abs(commands[ramp-1][axis]) > abs(commands[ramp][axis]) + 1e-6:
            ramp -= 1

        def from_command(index):
            first = max(0, bisect_right(times, commands[index][0])-1)
            if axis == 1:
                return sum(math.dist(a[4:6], b[4:6])
                           for a,b in zip(odometry[first:],odometry[first+1:]))
            return abs(angle_error(stopped[6], odometry[first][6]))

        unit = 'm' if axis == 1 else 'rad'
        result[title] = {'deceleration_started_at':commands[ramp][0],
                         'zero_command_at':commands[zero][0],
                         'ramp_to_stop_'+unit:from_command(ramp),
                         'zero_to_stop_'+unit:from_command(zero)}
    return result


class NavigationPlanError(ValueError):
    """Keep the rejected planner output available to the normal run recorder."""
    STATION_ERRORS = frozenset((
        'goal body footprint is blocked on selected map', 'no complete live plan',
        'one leg exceeds 8 m', 'pickup endpoint lacks stopping clearance from the brick array',
        'pickup view adjustment lacks a clear short approach',
        'live planner returned a partial path', 'live path crosses central pickup keepout',
        'live path body overlaps occupied or unknown saved map cells',
        'start or goal body overlaps central pickup keepout',
        'goal body overlaps central pickup keepout',
        'fixed arm goal overlaps the physical pickup array',
        'fixed arm path crosses the physical pickup array',
        'no clear staging pose behind the original recorded pickup point',
        'no clear automatic departure connection to the recorded goal',
        'no whole-body path on saved map',
    ))

    def __init__(self, message, plan):
        super().__init__(message)
        self.plan = plan


class Navigator:
    PLAN_DETOUR_ERRORS = frozenset((
        'live path crosses central pickup keepout',
        'fixed arm path crosses the physical pickup array',
        'live path body overlaps occupied or unknown saved map cells',
        'no complete live plan', 'live planner returned a partial path',
        'no clear connector between endpoint and nearby grid centers',
        'no whole-body path on saved map',
    ))
    A_DEPARTURE_LIMIT_S = NavigationBudget().departure

    def __init__(self,root,speed,owner=None,health_check=None,planner_mode=None,keepout_file=KEEP_OUT_FILE,
                 *,comparison=False,trace_directory=None):
        from geometry_msgs.msg import Twist

        self.owner=owner or rospy.get_name()
        self.health_check=health_check
        self.planner_mode=planner_mode
        self.global_planner=None if planner_mode is None else configured_global_planner(
            root, 'rollout' if comparison else planner_mode)
        self.binding=load_binding(root);self.speed=speed
        self.keepout_file=keepout_file
        self.keepout=PickupKeepout.load(root,self.binding,keepout_file) if self.owner=='/suat_mission' else None
        self.table_contour=ClassificationContour.load(root,self.binding) if self.keepout is not None else None
        footprint=rospy.get_param('/move_base/global_costmap/footprint','[]')
        if footprint not in (None,'','[]',[]):raise ValueError('field validator requires a circular footprint')
        self.footprint_padding = float(rospy.get_param('/move_base/global_costmap/footprint_padding', .02))
        self.radius = float(rospy.get_param('/move_base/global_costmap/robot_radius', .20)) + self.footprint_padding
        if not math.isfinite(self.radius) or self.radius<=0:raise ValueError('invalid configured body radius')
        self.buffer=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.buffer)
        self.lock=threading.RLock();self.odom=None;self.state=None;self.state_at=0.
        self.output_stats=None
        self.trace_directory=Path(trace_directory)/'navigation' if trace_directory else None
        self.motion_trace=None
        self.route_preview=None
        self.route_preview_worker=None
        self.route_preview_status=None
        self.closed=False
        self.subs=[rospy.Subscriber('/odom',Odometry,self.on_odom,queue_size=1),
                   rospy.Subscriber('/cmd_vel',Twist,self.on_output,queue_size=20),
                   rospy.Subscriber('/suat/navigation/state',String,self.on_state,queue_size=1)]
        self.nav=None

    def on_odom(self,msg):
        now=time.monotonic()
        with self.lock:
            self.odom=(now,msg)
            if self.motion_trace is not None:
                p,q=msg.pose.pose.position,msg.pose.pose.orientation
                twist=msg.twist.twist
                sample=(now,msg.header.stamp.to_sec(),twist.linear.x,twist.angular.z,p.x,p.y,yaw(q))
                if all(map(math.isfinite,sample)):
                    self.motion_trace['odometry'].append(sample)

    def on_output(self,msg):
        now=time.monotonic()
        with self.lock:
            if self.output_stats is not None:
                count,last,gap=self.output_stats
                self.output_stats=(count+1,now,max(gap,now-last))
            if self.motion_trace is not None:
                sample=(now,msg.linear.x,msg.angular.z)
                if all(map(math.isfinite,sample)):
                    self.motion_trace['cmd_vel'].append(sample)

    def last_pose(self):
        try:
            return self.pose()
        except (ValueError,rospy.ROSException,tf2_ros.TransformException):
            return None

    def on_state(self,msg):
        try:
            value=json.loads(msg.data)
            with self.lock:self.state,self.state_at=value,time.monotonic()
        except ValueError:pass

    def pose(self):
        tr=self.buffer.lookup_transform('map','base_footprint',rospy.Time(0),rospy.Duration(2))
        if not -1.1<=(rospy.Time.now()-tr.header.stamp).to_sec()<=.5:
            raise ValueError('stale map pose')
        p,q=tr.transform.translation,tr.transform.rotation
        return [p.x,p.y,yaw(q)]

    def measured(self):
        with self.lock:
            if self.odom is None or time.monotonic()-self.odom[0]>.4:raise ValueError('odometry expired')
            at,msg=self.odom
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            return [p.x,p.y,yaw(q)],msg.twist.twist.linear.x,msg.twist.twist.angular.z,time.monotonic()-at

    def grid(self, *, include_keepout=True):
        topic=PLANNING_MAP_TOPIC if include_keepout and self.keepout is not None else '/map'
        contour=getattr(self,'table_contour',None)
        binding=contour.binding if contour is not None and topic==PLANNING_MAP_TOPIC else self.binding
        grid=verify_map(rospy.wait_for_message(topic,OccupancyGrid,timeout=4),binding)
        return contour.apply(grid) if contour is not None and topic=='/map' else grid

    @staticmethod
    def stamped(pose):
        msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=rospy.Time.now()
        msg.pose.position.x,msg.pose.position.y=pose[:2]
        msg.pose.orientation.z=math.sin(pose[2]/2);msg.pose.orientation.w=math.cos(pose[2]/2)
        return msg

    def radius_with_payload(self, outer_radius_mm):
        if outer_radius_mm is None:
            return self.radius
        return max(self.radius, outer_radius_mm / 1000. + self.footprint_padding)

    def prepare_route(self, goal, deadline, *, pickup_station, payload_outer_radius_mm=None,
                      payload_lowest_overhang_mm=None):
        """Plan in the background during arm motion. Commit still checks fresh maps."""
        if self.planner_mode != 'path' or self.closed or time.monotonic()>=deadline:
            return
        if self.route_preview_worker is not None and self.route_preview_worker.is_alive():
            return
        key=(tuple(goal),pickup_station,payload_outer_radius_mm,payload_lowest_overhang_mm)
        with self.lock:
            self.route_preview=None
            self.route_preview_status=dict(goal=list(goal),status='planning')

        def preview():
            started=time.monotonic()
            try:
                plan=self.plan(self.pose(),goal,self.grid(),pickup_station=pickup_station,
                               payload_outer_radius_mm=payload_outer_radius_mm,
                               payload_lowest_overhang_mm=payload_lowest_overhang_mm,
                               align_goal_yaw=True,saved_map_only=True)
            except (ValueError,rospy.ROSException,tf2_ros.TransformException) as exc:
                with self.lock:
                    self.route_preview_status=dict(goal=list(goal),status='rejected',reason=str(exc))
                return
            if plan['contact_handoff'] or plan['keepout_departure_end']:
                with self.lock:
                    self.route_preview_status=dict(goal=list(goal),status='rejected',
                                                   reason='departure connector requires a fresh route')
                return
            with self.lock:
                if not self.closed and time.monotonic()<deadline:
                    self.route_preview=(key,plan,time.monotonic()-started)
                    self.route_preview_status=dict(goal=list(goal),status='ready')

        self.route_preview_worker=threading.Thread(target=preview,daemon=True)
        self.route_preview_worker.start()

    def plan(self,start,goal,grid,*,pickup_approach=False,pickup_station=False,pickup_view_grid=None,
             payload_outer_radius_mm=None, payload_lowest_overhang_mm=None,
             align_goal_yaw=False, pickup_depth=None, saved_map_only=False,
             fixed_arm_transport=False):
        radius = self.radius
        evidence={'start_pose':list(start),'goal_pose':list(goal),'frame_id':'map',
                  'body_radius_m':radius,'max_leg_length_m':8.,'planning_attempts':[],
                  'planner_policy':'shortest_valid_contact_handoff_fix03'}
        if not saved_map_only:
            evidence['route_preview_status'] = getattr(self,'route_preview_status',None)
        def reject(message):
            evidence['error']=message
            raise NavigationPlanError(message,evidence)
        if payload_outer_radius_mm is not None:
            if (type(payload_outer_radius_mm) not in (int, float)
                    or not math.isfinite(payload_outer_radius_mm) or payload_outer_radius_mm <= 0.):
                reject('left carry outer radius unavailable')
            if self.planner_mode != 'path':
                reject('loaded footprint requires the field path controller')
            radius = self.radius_with_payload(payload_outer_radius_mm)
            evidence['body_radius_m'] = radius
        keepout_radius = (self.keepout.radius_for_payload(self.radius, radius, payload_lowest_overhang_mm)
                          if self.keepout is not None and payload_outer_radius_mm is not None else radius)
        if fixed_arm_transport:
            if payload_outer_radius_mm is None or self.keepout is None or pickup_depth is not None:
                reject('fixed arm transport requires the extended footprint and the pickup array geometry')
            keepout_radius = self.radius
        evidence['central_keepout_radius_m'] = keepout_radius
        if (len(start)!=3 or len(goal)!=3 or
                not all(math.isfinite(v) for v in list(start)+list(goal))):
            reject('invalid navigation pose')
        if fixed_arm_transport:
            if self.keepout.raster_distance(start) <= radius:
                reject('fixed arm start overlaps the physical pickup array')
            if self.keepout.raster_distance(goal) <= radius:
                reject('fixed arm goal overlaps the physical pickup array')
        if pickup_depth is not None:
            if self.planner_mode != 'path' or self.keepout is None or pickup_view_grid is None:
                reject('pickup depth advance requires the field path controller and saved obstacle map')
            try:
                length = checked_advance(
                    pickup_depth, start, goal, rospy.Time.now().to_sec(), pickup_view_grid,
                    self.keepout, radius, self.radius-self.footprint_padding,
                    odom_pose=self.measured()[0] if 'odom_pose' in pickup_depth else None)
            except ValueError as exc:
                reject(str(exc))
            distance = math.dist(start[:2], goal[:2])
            result = dict(evidence, path_xy=[list(start[:2]), list(goal[:2])],
                          path_length_m=distance, timeout_s=leg_timeout(distance,self.speed),
                          saved_map_body_clear=True, contact_handoff=None,
                          pickup_depth_view=pickup_depth,
                          pickup_depth_advance={'frame_stamp': pickup_depth['stamp'], 'verified_m': length,
                              'depth_clearance_checked': self.keepout.check_pickup_depth_clearance})
            if payload_outer_radius_mm is not None:
                result['payload_outer_radius_mm'] = payload_outer_radius_mm
                if payload_lowest_overhang_mm is not None:
                    result['payload_lowest_overhang_mm'] = payload_lowest_overhang_mm
            return result
        start_keepout_overlap = (self.keepout is not None
                                 and self.keepout.distance(start) <= keepout_radius)
        path_keepout = self.planner_mode == 'path' and self.keepout is not None
        measured_goal = (path_keepout and (pickup_station or pickup_view_grid is not None)
                         and self.keepout.uses_measured_pickup_face(goal))
        measured_origin = (path_keepout and start_keepout_overlap
                           and self.keepout.uses_measured_pickup_face(start))
        footprint_in_array = start_keepout_overlap and self.keepout.raster_distance(start) <= keepout_radius
        # Separate the saved walls from the planning padding at a loaded stop.
        # Use the existing outward connector when the physical array is clear.
        loaded_padded_departure = (payload_outer_radius_mm is not None and keepout_radius < radius
                                   and start_keepout_overlap and not footprint_in_array
                                   and not pickup_station)
        center_departure = ((footprint_in_array or loaded_padded_departure
                            or (measured_origin and self.keepout.has_measured_faces))
                            and path_keepout
                            and pickup_view_grid is None and not pickup_approach)
        raw_grid = (self.grid(include_keepout=False)
                    if keepout_radius < radius or measured_goal or measured_origin or center_departure else None)
        # Use the measured face for the terminal connector and the saved wall map
        # at the full footprint. Ordinary transit still uses the padded envelope.
        if center_departure or measured_origin or (measured_goal and pickup_view_grid is not None):
            grid = raw_grid
        pickup_raw_grid = (raw_grid if measured_goal else grid) if pickup_station else None
        grid_radius = radius if grid is raw_grid else keepout_radius
        goal_keepout_overlap = (not pickup_station and self.keepout is not None and
                                (self.keepout.raster_distance(goal) <= keepout_radius
                                 if pickup_view_grid is not None
                                 else self.keepout.distance(goal) <= keepout_radius))
        if goal_keepout_overlap:
            reject('goal body overlaps central pickup keepout')
        if footprint_in_array and not center_departure:
            reject('start body overlaps the physical central pickup array')
        evidence['initial_keepout_departure'] = bool(start_keepout_overlap)
        start_clear = (goal_is_free(grid,*start[:2],radius=grid_radius)
                       and (raw_grid is None or goal_is_free(raw_grid,*start[:2],radius=radius)))
        if saved_map_only and (not start_clear or start_keepout_overlap):
            reject('pickup preview requires a clear non-overlapping start')
        if center_departure and not start_clear:
            evidence['start_blocking_cell'] = blocked_footprint_cell(raw_grid, *start[:2], radius)
            reject('central egress blocked by a wall or an obstacle on the saved map')
        if payload_outer_radius_mm is not None and not start_clear:
            evidence['start_blocking_cell'] = (
                blocked_footprint_cell(raw_grid, *start[:2], radius) if raw_grid is not None else None
            ) or blocked_footprint_cell(grid, *start[:2], grid_radius)
            reject('start footprint is blocked with the left payload')
        goal_radius = grid_radius if raw_grid is not None else goal_check_radius(radius)
        if pickup_view_grid is not None:
            if (not start_clear or math.dist(start[:2],goal[:2]) > .05
                    or self.keepout is None or not self.keepout.pickup_approach_clear(
                        start,goal,keepout_radius if measured_goal else goal_check_radius(radius,precise_pickup=True))):
                reject('pickup view adjustment lacks a clear short approach')
            if not goal_is_free(pickup_view_grid,*goal[:2],radius=max(radius, goal_radius)):
                reject('goal body footprint is blocked on selected map')
            # The raw walls use the station reserve and the central array
            # uses its analytic reserve. Keep the whole body clear in the
            # rasterized planning grid all the way to the endpoint.
            goal_radius=radius
        if pickup_approach or pickup_station:
            if self.keepout is None or not self.keepout.precise_pickup:
                reject('pickup endpoint requires the matching keepout profile')
            goal_radius=goal_check_radius(radius,precise_pickup=True)
            central_goal_radius = keepout_radius if measured_goal else goal_radius
            if pickup_station and self.keepout.raster_distance(goal) <= central_goal_radius:
                reject('pickup endpoint lacks stopping clearance from the brick array')
            if pickup_approach and self.keepout.distance(goal)<=goal_radius:
                reject('pickup endpoint lacks stopping clearance from the brick array')
        if pickup_approach:
            if not start_clear or math.dist(start[:2],goal[:2])>.101:
                reject('pickup approach requires a clear start and a correction within 10 cm')
            if (not StaticPlanner(grid,radius=radius).segment_free(start,goal)
                    or not self.keepout.segment_clear(start,goal,radius)):
                reject('direct pickup approach intersects the floor obstacles or brick clearance')
        goal_grid = pickup_raw_grid if pickup_station else grid
        if (not goal_is_free(goal_grid,*goal[:2],radius=goal_radius)
                or (raw_grid is not None and not goal_is_free(raw_grid,*goal[:2],radius=radius))):
            reject('goal body footprint is blocked on selected map')
        checker = StaticPlanner(grid,radius=grid_radius)
        actual_checker = StaticPlanner(raw_grid,radius=radius) if raw_grid is not None else checker
        pickup_checker = (StaticPlanner(pickup_raw_grid, radius=radius)
                          if pickup_raw_grid is not None else actual_checker)
        station_approach = None
        if pickup_station and align_goal_yaw and math.dist(start[:2],goal[:2]) > .12:
            reserve = goal_check_radius(radius, precise_pickup=True)
            for candidate in pickup_stage_candidates(goal):
                if (goal_is_free(grid, *candidate[:2], radius=reserve)
                        and self.keepout.distance(candidate) > reserve
                        and pickup_checker.segment_free(candidate, goal)
                        and self.keepout.raster_segment_clear(candidate,goal,keepout_radius)):
                    station_approach = candidate
                    break
            evidence['recorded_pickup_staging'] = (None if station_approach is None
                                                   else list(station_approach))
            if station_approach is None:
                reject('no clear staging pose behind the original recorded pickup point')
        elif align_goal_yaw and not pickup_approach and math.dist(start[:2],goal[:2]) > .20:
            bearing = math.atan2(goal[1]-start[1],goal[0]-start[0])
            aligned = (abs(angle_error(bearing,start[2]))<=.10
                       and abs(angle_error(bearing,goal[2]))<=.10)
            candidates = ([start] if aligned and start_clear and not start_keepout_overlap else [])
            for candidate in [*candidates,*goal_approach_candidates(goal)]:
                if (checker.segment_free(candidate,goal)
                        and (raw_grid is None or actual_checker.segment_free(candidate,goal))
                        and (self.keepout is None
                             or self.keepout.segment_clear(candidate,goal,keepout_radius))):
                    station_approach = candidate
                    break
            evidence['aligned_goal_approach'] = (None if station_approach is None
                                                 else list(station_approach))
        def live_points(a,b):
            attempt={'planner_start':list(a),'planner_goal':list(b)}
            evidence['planning_attempts'].append(attempt)
            rospy.wait_for_service('/move_base/make_plan',timeout=3)
            path=rospy.ServiceProxy('/move_base/make_plan',GetPlan)(self.stamped(a),self.stamped(b),0.).plan
            attempt.update(planner_frame_id=path.header.frame_id,
                           pose_frame_ids=sorted({p.header.frame_id for p in path.poses}),
                           planner_point_count=len(path.poses))
            points=[(p.pose.position.x,p.pose.position.y) for p in path.poses]
            attempt['path_xy']=[[v if math.isfinite(v) else None for v in p] for p in points]
            if path.header.frame_id not in ('','map') or any(
                    p.header.frame_id not in ('','map') for p in path.poses):
                raise ValueError('live planner returned a path outside map frame')
            if not all(math.isfinite(v) for p in points for v in p):
                raise ValueError('live planner returned nonfinite path coordinates')
            attempt['planner_path_length_m']=sum(math.dist(p,q) for p,q in zip(points,points[1:]))
            if len(points)<2:
                raise ValueError('no complete live plan')
            if math.dist(points[0],a[:2])>.10 or math.dist(points[-1],b[:2])>.05:
                raise ValueError('live planner returned a partial path')
            return [tuple(a[:2])]+points+[tuple(b[:2])],attempt
        def station_points(a,b):
            if station_approach is None:
                return live_points(a,b)
            if math.dist(a[:2],station_approach[:2]) <= .05:
                attempt={'planner_start':list(a),'planner_goal':list(goal),
                         'recorded_pickup_staging':list(station_approach)}
                evidence['planning_attempts'].append(attempt)
                return [tuple(a[:2]), tuple(goal[:2])],attempt
            points,attempt=live_points(a,station_approach)
            attempt['aligned_goal_approach']=list(station_approach)
            return points+[tuple(goal[:2])],attempt

        def fixed_points():
            """Find a saved-map detour when the global plan cuts across padding."""
            end=station_approach or goal
            attempt={'planner':'saved_map_detour','planner_start':list(start),'planner_goal':list(end)}
            evidence['planning_attempts'].append(attempt)
            def extra_clear(x, y, _):
                return ((raw_grid is None or goal_is_free(raw_grid, x, y, radius))
                        and (not fixed_arm_transport or self.keepout.raster_distance((x, y)) > radius))

            static=StaticPlanner(grid,radius=grid_radius,keepout=self.keepout,
                extra_clear=extra_clear if raw_grid is not None or fixed_arm_transport else None)
            prefix=[]
            origin=start
            if start_keepout_overlap:
                # A last pickup leg can end within the padding. Begin with a
                # swept, outward-only segment back to the padded route.
                if center_departure:
                    headings = [math.atan2(v, u) for u, v in self.keepout.outward_directions(start)]
                    angles = (h+delta for delta in (0., math.pi/4, -math.pi/4) for h in headings)
                    distances = (.08, .12, .18, .24, .32, .42, .54)
                else:
                    heading = math.atan2(start[1]-self.keepout.center[1],start[0]-self.keepout.center[0])
                    angles = (heading+delta for delta in (0., math.pi/4, -math.pi/4, math.pi/2, -math.pi/2))
                    distances = (.08, .12, .18)
                for a in angles:
                    for distance in distances:
                        p=(start[0]+distance*math.cos(a),start[1]+distance*math.sin(a))
                        if (self.keepout.departure_path_clear(
                                [start,p], keepout_radius, allow_initial=True, allow_overlap=center_departure)
                                and checker.segment_free(start,p)
                                and actual_checker.segment_free(start,p)
                                and (not fixed_arm_transport or self.keepout.raster_segment_clear(start,p,radius))):
                            try:
                                path=static.plan(p,end)
                            except ValueError:
                                continue
                            if center_departure:
                                attempt['keepout_departure_end'] = list(p)
                            return [tuple(start[:2]), *path],attempt
                raise ValueError('no saved-map route out of pickup padding')
            return static.plan(origin,end),attempt
        def checked(points,handoff,attempt):
            route=[tuple(start[:2])]
            for point in [*points,tuple(goal[:2])]:
                if math.dist(route[-1],point)>1e-6:
                    route.append(point)
            points=route if len(route)>1 else route*2
            segments=[math.dist(a,b) for a,b in zip(points,points[1:])]
            length=sum(segments)
            attempt.update(path_xy=points,path_length_m=length,
                           largest_segment_m=max(segments,default=0.),
                           contact_handoff=handoff)
            if length>8:
                raise ValueError('one leg exceeds 8 m')
            if pickup_approach and length>min(.17,math.dist(start[:2],goal[:2])+.05):
                raise ValueError('pickup alignment requires a short local path')
            pairs = list(zip(points, points[1:]))
            if fixed_arm_transport and any(
                    not self.keepout.raster_segment_clear(a,b,radius) for a,b in pairs):
                raise ValueError('fixed arm path crosses the physical pickup array')
            if self.keepout is None:
                keepout_clear = True
            elif pickup_station:
                approach_points = points[:-1]
                keepout_clear = (
                    (len(approach_points) == 1 or self.keepout.departure_path_clear(
                        approach_points, keepout_radius,
                        allow_initial=start_keepout_overlap, allow_overlap=center_departure))
                    and self.keepout.raster_segment_clear(*pairs[-1],keepout_radius)
                    and pickup_checker.segment_free(*pairs[-1])
                )
            elif pickup_view_grid is not None:
                keepout_clear = all(
                    self.keepout.pickup_approach_clear(a, b, keepout_radius)
                    for a, b in pairs
                )
            else:
                keepout_clear = self.keepout.departure_path_clear(
                    points, keepout_radius, allow_initial=start_keepout_overlap,
                    allow_overlap=center_departure)
            if not keepout_clear:
                raise ValueError('live path crosses central pickup keepout')
            if pickup_station:
                body_clear = (all(checker.segment_free(a,b) for a,b in pairs[:-1])
                              and all(pickup_checker.segment_free(a,b) for a,b in pairs))
            else:
                body_clear = all(checker.segment_free(a,b) and
                                 (raw_grid is None or actual_checker.segment_free(a,b))
                                 for a,b in pairs)
            recovery=None
            if not body_clear:
                if start_clear:
                    raise ValueError('live path body overlaps occupied or unknown saved map cells')
                recovery=contact_path(grid,start,points,radius)
                if not recovery['initial_wall_overlap'] or not recovery['escaped_initial_overlap']:
                    raise ValueError('live goal path does not escape the initial wall overlap')
            def curve_clear(a,b):
                return (checker.segment_free(a,b) and (raw_grid is None or actual_checker.segment_free(a,b))
                        and (self.keepout is None or self.keepout.segment_clear(a,b,keepout_radius))
                        and (not fixed_arm_transport or self.keepout.raster_segment_clear(a,b,radius)))

            if (attempt.get('planner') != 'arm_motion_preview' and self.planner_mode == 'path' and len(points) > 2
                    and not pickup_approach and pickup_view_grid is None):
                refined, corners = rounded_path(points, curve_clear,
                    keep_first=bool(handoff or start_keepout_overlap),
                    keep_last=bool(station_approach or pickup_station))
                if refined != points and len(refined) <= 2000:
                    refined_length = sum(math.dist(a,b) for a,b in zip(refined,refined[1:]))
                    if refined_length <= 8.:
                        points, length = refined, refined_length
                        attempt.update(rounded_corners=corners, refined_path_length_m=length)
            departure_heading = None
            if self.planner_mode == 'path' and align_goal_yaw and not pickup_approach and pickup_view_grid is None:
                refined, departure_heading, mode = heading_departure(
                    points, start[2], curve_clear, protected=bool(handoff or recovery or start_keepout_overlap))
                refined_length = sum(math.dist(a,b) for a,b in zip(refined,refined[1:]))
                if refined_length <= 8. and len(refined) <= 2000:
                    points, length = refined, refined_length
                else:
                    _, departure_heading, mode = heading_departure(points, start[2], curve_clear, protected=True)
                attempt['departure_mode'] = mode
            attempt['accepted']=True
            return {'path_length_m':length,'path_xy':points,'timeout_s':leg_timeout(length,self.speed),
                    'saved_map_body_clear':body_clear,'initial_contact_recovery':recovery,
                    'contact_handoff':handoff,
                    'departure_heading_rad':departure_heading,
                    'keepout_departure_end':attempt.get('keepout_departure_end')}
        plan=None
        if (not saved_map_only and align_goal_yaw and start_clear and not start_keepout_overlap
                and pickup_view_grid is None and getattr(self,'route_preview',None) is not None):
            key=(tuple(goal),pickup_station,payload_outer_radius_mm,payload_lowest_overhang_mm)
            with self.lock:
                if self.route_preview is not None and self.route_preview[0][:2] == key[:2]:
                    _,previous,preview_s=self.route_preview
                    self.route_preview=None
                else:
                    previous=None
            if previous is not None:
                origin=previous['start_pose']
                if (math.dist(origin[:2],start[:2])<=.02
                        and abs(angle_error(origin[2],start[2]))<=.12):
                    attempt={'planner':'arm_motion_preview','background_seconds':preview_s}
                    evidence['planning_attempts'].append(attempt)
                    try:
                        # Check the complete connector and footprint against the current map.
                        plan=checked(previous['path_xy'][1:],None,attempt)
                        evidence['route_preview_status']=dict(status='reused',goal=list(goal))
                    except ValueError as exc:
                        attempt['error']=str(exc)
                        evidence['route_preview_status']=dict(status='fresh_check_rejected',reason=str(exc))
                else:
                    evidence['route_preview_status']=dict(status='start_pose_changed',goal=list(goal))
        if plan is None and not start_clear:
            options=contact_handoffs(grid,start,goal,radius)
            for _,candidate,_ in options[:6]:
                attempt=None
                try:
                    tail,attempt=station_points(candidate,goal)
                    if not all(checker.segment_free(a,b) for a,b in zip(tail,tail[1:])):
                        raise ValueError('handoff path body overlaps occupied or unknown saved map cells')
                    plan=checked(tail,candidate,attempt)
                    if self.planner_mode == 'path':
                        backtrack = handoff_backtrack_m(start,tail)
                        attempt['handoff_backtrack_m'] = backtrack
                        if backtrack > .5*grid['resolution']:
                            end = station_approach or goal
                            detour = {'planner':'saved_map_handoff_tail',
                                      'planner_start':list(candidate),'planner_goal':list(end)}
                            evidence['planning_attempts'].append(detour)
                            try:
                                static = StaticPlanner(grid,radius=grid_radius,keepout=self.keepout,
                                    extra_clear=(lambda x,y,_: goal_is_free(raw_grid,x,y,radius))
                                    if raw_grid is not None else None)
                                replacement = static.plan(candidate,end) + [tuple(goal[:2])]
                                detour['handoff_backtrack_m'] = handoff_backtrack_m(start,replacement)
                                if detour['handoff_backtrack_m'] > .5*grid['resolution']:
                                    raise ValueError('saved map tail still returns toward the start')
                                plan = checked(replacement,candidate,detour)
                                attempt['selected'] = False
                                detour['selected'] = True
                            except ValueError as exc:
                                detour['error'] = str(exc)
                    break
                except (ValueError,rospy.ROSException,rospy.ServiceException) as exc:
                    if attempt is None and evidence['planning_attempts']:
                        attempt=evidence['planning_attempts'][-1]
                    if attempt is not None:attempt['error']=str(exc)
            else:
                errors=[p.get('error') for p in evidence['planning_attempts']]
                reject('one leg exceeds 8 m' if 'one leg exceeds 8 m' in errors else
                       'no clear automatic departure connection to the recorded goal')
        elif plan is None:
            try:
                if saved_map_only:
                    points,attempt=fixed_points()
                elif measured_goal and math.dist(start[:2],goal[:2])<=.05:
                    attempt={'planner_start':list(start),'planner_goal':list(goal)}
                    evidence['planning_attempts'].append(attempt)
                    points=[start[:2],goal[:2]]
                elif center_departure or (measured_origin and not measured_goal):
                    # The global planner sees the rasterized array and can
                    # reject this analytic-clear start before it offers a path.
                    points, attempt = fixed_points()
                elif math.dist(start[:2],goal[:2])<=.05:
                    attempt={'planner_start':list(start),'planner_goal':list(goal)}
                    evidence['planning_attempts'].append(attempt)
                    points=[start[:2],goal[:2]]
                else:
                    points,attempt=station_points(start,goal)
                plan=checked(points,None,attempt)
            except (ValueError,rospy.ROSException,rospy.ServiceException) as exc:
                if evidence['planning_attempts']:
                    evidence['planning_attempts'][-1]['error']=str(exc)
                # Sensor/ownership faults still propagate; this fallback is
                # only for a geometric rejection from the complete planner.
                if not isinstance(exc,ValueError) or str(exc) not in self.PLAN_DETOUR_ERRORS:
                    reject(str(exc))
                try:
                    points,attempt=fixed_points()
                    plan=checked(points,None,attempt)
                except ValueError as detour:
                    evidence['planning_attempts'][-1]['error']=str(detour)
                    reject(str(exc))
        plan.update(start_pose=list(start),goal_pose=list(goal),
                    planner_policy=evidence['planner_policy'],
                    planning_attempts=evidence['planning_attempts'],pickup_approach=pickup_approach,
                    pickup_station=pickup_station, body_radius_m=radius, central_keepout_radius_m=keepout_radius)
        if 'route_preview_status' in evidence:
            plan['route_preview_status']=evidence['route_preview_status']
        if measured_goal or measured_origin:
            edge = 'measured_pickup_edge' if self.keepout.has_measured_faces else 'measured_west_edge'
            plan[edge] = {'arrival': measured_goal, 'departure': measured_origin}
        if payload_outer_radius_mm is not None:
            plan['payload_outer_radius_mm'] = payload_outer_radius_mm
            if fixed_arm_transport:
                plan['fixed_arm_transport'] = True
            elif keepout_radius < radius:
                plan['payload_lowest_overhang_mm'] = payload_lowest_overhang_mm
        return plan

    def connect_control(self):
        profile=speed_profile(self.speed)
        for name in ('arm','stop','release'):rospy.wait_for_service('/suat_navigation_gate/'+name,timeout=3)
        until=time.monotonic()+3.
        while time.monotonic()<until and not rospy.is_shutdown():
            with self.lock:
                state=dict(self.state or {})
                fresh=self.state is not None and time.monotonic()-self.state_at<=.7
            if (fresh and state.get('health') is None
                    and state.get('active_goal') is False
                    and state.get('inputs_clear') is True
                    and state.get('state') in ('DISARMED','LATCHED')):
                break
            time.sleep(.05)
        with self.lock:
            if self.state is None or time.monotonic()-self.state_at>.7:raise ValueError('fresh output state missing')
            if self.state.get('owner')!=self.owner:
                raise ValueError('navigation output belongs to another owner')
            if self.keepout is not None and self.state.get('mission_keepout') is not True:
                raise ValueError('mission navigation requires the central pickup keepout')
            if self.keepout is not None and self.state.get('keepout_file',KEEP_OUT_FILE)!=self.keepout_file:
                raise ValueError('navigation gate is using a different pickup keepout')
            if self.owner=='/suat_mission' and not {'lease_linear_cap_mps','lease_angular_cap_radps'}<=self.state.keys():
                raise ValueError('mission navigation requires output lease limits')
            if (self.state.get('health') is not None or self.state.get('active_goal') is not False
                    or self.state.get('inputs_clear') is not True
                    or self.state.get('state') not in ('DISARMED','LATCHED')):
                raise ValueError('navigation gate is not healthy, idle and drained')
            if self.state.get('mode')!='field' or self.state.get('speed_profile')!=self.speed:
                raise ValueError('start field navigation with the same speed profile first')
            if self.state.get('linear_cap_mps')!=profile['linear'] or self.state.get('angular_cap_radps')!=profile['angular']:
                raise ValueError('output speed profile mismatch')
            if self.planner_mode=='path':
                if (self.state.get('profile')!='field_path'
                        or rospy.get_param('/move_base/base_global_planner',None)!=self.global_planner):
                    raise ValueError('fixed path controller or global planner mismatch')
                self.connected=True
                return
        # Detect partial speed edits before any lease can be opened.
        limits=planner_speed_limits(self.speed)
        live=rospy.get_param(PLANNER_NAMESPACE,{})
        if self.planner_mode is not None:
            actual_global=rospy.get_param('/move_base/base_global_planner',None)
            if actual_global!=self.global_planner:
                raise ValueError('global planner mismatch: expected %s, got %s' % (self.global_planner,actual_global))
            if (rospy.get_param('/move_base/base_local_planner',None)!=LOCAL_PLANNER_PLUGIN
                    or rospy.get_param('/move_base/controller_frequency',None)!=CONTROLLER_HZ
                    or not planner_profile_matches(live,self.planner_mode)):
                raise ValueError('active ROS navigation does not match the selected local planner profile')
        if not settings_match(live,limits):
            raise ValueError('planner limits differ from the selected speed profile')
        params={'/suat_navigation_smoother/speed_lim_v':profile['linear'],
                '/suat_navigation_smoother/speed_lim_w':profile['angular']}
        if any(abs(float(rospy.get_param(k,float('nan')))-v)>1e-8 or not math.isfinite(float(rospy.get_param(k,float('nan')))) for k,v in params.items()):
            raise ValueError('planner/smoother limits differ from selected speed')
        if self.nav is None:
            self.nav=actionlib.SimpleActionClient('/move_base',MoveBaseAction)
        if not self.nav.wait_for_server(rospy.Duration(3)):raise ValueError('navigation server unavailable')
        self.connected=True

    def depart_a(self, context=None):
        """Lease the existing output gate for the recorded-goal path prefix."""
        io=RosNavigationTransport(self)
        report={'passed':False,'motion_command_sent':False,'output_released':False}
        started=prepared=False
        at=io.now()
        end=context.deadline if context is not None else at+self.A_DEPARTURE_LIMIT_S+self.executor_stop_budget()
        try:
            if io.now()+self.executor_stop_budget()>=end:
                raise ValueError('insufficient original leg budget for contact recovery')
            io.ready()
            if not io.settle(min(end,io.now()+self.executor_stop_budget())) or not io.release():
                raise ValueError('departure output handoff is not stopped and released')
            prepared=True;io.prepare_heartbeat()
            rospy.wait_for_service('/suat_navigation_gate/begin_a_egress',timeout=3)
            if io.now()+self.executor_stop_budget()>=end:
                raise ValueError('departure deadline reached before the gate request')
            result=io.service('begin_a_egress')
            if not result.success:raise ValueError(result.message)
            response=json.loads(result.message)
            token=response['token'];egress_id=response['egress_id']
            report['plan']=response.get('plan')
            started=True;report['motion_command_sent']=True
            io.start_heartbeat(token)
            deadline = io.now() + self.A_DEPARTURE_LIMIT_S
            if context is not None:
                deadline = min(deadline, context.deadline-self.executor_stop_budget())
            while io.now()<deadline and not io.shutdown():
                if self.health_check:self.health_check()
                with self.lock:
                    state=dict(self.state or {});age=io.now()-self.state_at
                if age>.7:raise ValueError('departure gate state expired')
                egress=state.get('egress') or {}
                if egress.get('id')!=egress_id:
                    io.sleep(.05);continue
                report['distance_m']=egress.get('distance_m')
                for key in ('forward_pause_count', 'rear_pause_count', 'last_forward_block',
                            'last_rear_block', 'last_echo_coverage', 'nonzero_velocity_published'):
                    if key in egress:
                        report[key] = egress[key]
                if egress.get('status')=='COMPLETED':
                    break
                if egress.get('status')=='FAILED':
                    raise ValueError(egress.get('error') or 'departure gate stopped')
                io.sleep(.05)
            else:raise ValueError('departure deadline reached')
            report['passed']=True
        except (Exception,KeyboardInterrupt) as exc:
            report['error']=str(exc) or type(exc).__name__
        finally:
            if started:
                try:
                    report['stop_requested']=bool(io.stop())
                except Exception as exc:
                    report['stop_error']=str(exc)
            if prepared:
                try:io.stop_heartbeat()
                except Exception as exc:report['heartbeat_error']=str(exc)
            if started:
                try:
                    report['output_released']=bool(io.settle(min(end,io.now()+self.executor_stop_budget())) and io.release())
                except Exception as exc:
                    report['cleanup_error']=str(exc)
                report['passed']=bool(report['passed'] and report.get('stop_requested')
                                      and report['output_released'] and not report.get('heartbeat_error'))
        report.update(elapsed_s=io.now()-at,actual_pose=self.last_pose())
        return report

    @staticmethod
    def executor_stop_budget():
        return NavigationExecutor.STOP_BUDGET

    def can_try_next_station(self, report, context):
        if (report.get('passed') or not report.get('output_released')
                or time.monotonic()+self.executor_stop_budget()>=context.deadline
                or any(report.get(key) for key in ('stop_error','release_error','heartbeat_error'))):
            return False
        if self.planner_mode=='path':
            # A completed stop/release is a recoverable navigation result.  The
            # mission owns the task and replans from the fresh pose; the output
            # gate does not decide that the competition task is over.
            return bool(report.get('stationary'))
        if report.get('candidate_unreachable'):
            return True
        error=report.get('error')
        if error in ('no navigation progress for 20 seconds','navigation deadline reached'):
            return True
        if report.get('action_terminal_state')==4 and report.get('action_terminal_error'):
            return error==report['action_terminal_error']
        return not error and report.get('action_terminal_state') in (3,4)

    def wait_for_transport_replan(self, report, deadline):
        """Retry from the next fresh map pose using the fixed competition map."""
        if not report.get('stationary') or not report.get('output_released'):
            return False
        if time.monotonic() + self.executor_stop_budget() >= deadline:
            return False
        if self.health_check:
            self.health_check()
        return True

    def execute_leg(self,item,plan,cancel_distance=None,context=None,phase='coarse',
                    xy_tolerance=.08,yaw_tolerance=.12,align_path=False,station_approach=False,
                    budget=None, arm_work=None):
        if station_approach and (context is None or align_path or cancel_distance is not None):
            raise ValueError('station approach needs a mission deadline and an ordinary navigation leg')
        if self.planner_mode=='path':
            if cancel_distance is not None:
                raise ValueError('distance-cancel trials use the diagnostic entry')
            if station_approach:
                xy_tolerance = (PICKUP_TRACKING_TOLERANCE_M
                                if is_pickup_station(self.keepout,item['name']) else .04)
                if is_pickup_station(self.keepout,item['name']) and self.keepout.has_measured_faces:
                    xy_tolerance = .025
                yaw_tolerance = .07
            return self.follow_path(item,plan,context,xy_tolerance,yaw_tolerance,
                                    arm_work=arm_work)
        if align_path and cancel_distance is not None:
            raise ValueError('entry alignment and distance cancellation require separate trials')
        started=time.monotonic()
        budget=budget or NavigationBudget()
        prefix_report=None
        grid=self.grid();start=self.pose()
        pickup_approach=plan.get('pickup_approach',False)
        if pickup_approach and (phase!='align' or context is None or align_path
                                or station_approach or cancel_distance is not None):
            raise ValueError('pickup approach requires one bounded alignment leg')
        start_clear=goal_is_free(grid,*start[:2],radius=self.radius)
        target=plan.get('contact_handoff')
        if not start_clear:
            if target is None:
                raise ValueError('No clear handoff point on the live recorded-goal path within 60cm')
            context=context or ActionContext(self.owner,'field-'+str(time.monotonic()),
                'navigate',item['name'],0,time.monotonic()+float(plan['timeout_s'])+NavigationExecutor.STOP_BUDGET)
            rospy.set_param('/suat_navigation_gate/path_prefix_target',target)
            try:
                departure_context=budget.stage(context,'departure',time.monotonic()) if station_approach else context
                prefix_report=self.depart_a(departure_context)
            finally:
                if rospy.has_param('/suat_navigation_gate/path_prefix_target'):
                    rospy.delete_param('/suat_navigation_gate/path_prefix_target')
            if not prefix_report['passed']:
                return dict(prefix_report,name=item['name'],goal=list(item['pose']),
                    motion_goal_sent=prefix_report.get('motion_command_sent',False),
                    arrival_confirmed=False,error='recorded-goal path prefix failed: '+prefix_report.get('error',''),
                    phase='departure',first_failure_stage='departure',elapsed_s=time.monotonic()-started,
                    actual_pose=prefix_report['actual_pose'])
        if target is not None:
            if self.health_check:
                self.health_check()
            start, grid = self.pose(), self.grid()
            # Join the verified route at its planned handoff. The actual pose
            # can differ slightly because departure stops on measured odometry.
            joins_route = (math.dist(start[:2], target[:2]) <= .05
                           and StaticPlanner(grid,radius=self.radius).segment_free(start, target)
                           and (self.keepout is None or
                                self.keepout.segment_clear(start, target, self.radius)))
            if not joins_route:
                return dict(name=item['name'], goal=list(item['pose']), passed=False,
                            arrival_confirmed=False, first_failure_stage='departure_handoff',
                            initial_contact_prefix=prefix_report, actual_pose=start,
                            motion_goal_sent=bool(prefix_report), output_released=bool(prefix_report),
                            error='stopped pose cannot join the verified departure route')
            path = [start[:2], *plan['path_xy'][1:]]
            plan = dict(plan, start_pose=list(start), path_xy=path, contact_handoff=None,
                        path_length_m=sum(math.dist(a, b) for a,b in zip(path, path[1:])))
        if not hasattr(self,'executor'):
            self.executor=NavigationExecutor(RosNavigationTransport(self))
        entry_report=None
        if align_path and phase=='coarse':
            start=self.pose()
            if math.dist(start[:2],item['pose'][:2])>xy_tolerance:
                points=plan['path_xy']
                forward=next((point for point in points if math.dist(start[:2],point)>=.20),points[-1])
                heading=math.atan2(forward[1]-start[1],forward[0]-start[0])
                error=abs(math.atan2(math.sin(heading-start[2]),math.cos(heading-start[2])))
                if error>yaw_tolerance:
                    # Turning and travel consume the original leg's one budget.
                    context=context or ActionContext(self.owner,'field-'+str(time.monotonic()),
                        'navigate',item['name'],0,time.monotonic()+float(plan['timeout_s'])+NavigationExecutor.STOP_BUDGET)
                    entry={'name':item['name']+'__path_heading','pose':[start[0],start[1],heading]}
                    entry_plan=self.plan(start,entry['pose'],self.grid())
                    entry_report=self.executor.execute(entry,entry_plan,context=context,phase='align',
                        xy_tolerance=xy_tolerance,yaw_tolerance=yaw_tolerance)
                    if not entry_report['passed']:
                        return dict(entry_report,name=item['name'],goal=list(item['pose']),phase=phase,
                                    passed=False,arrival_confirmed=False,error='path entry alignment failed',
                                    entry_alignment=entry_report)
                    try:
                        plan=self.plan(self.pose(),item['pose'],self.grid())
                    except (Exception,KeyboardInterrupt) as exc:
                        return dict(entry_report,name=item['name'],goal=list(item['pose']),phase=phase,
                                    passed=False,arrival_confirmed=False,
                                    error='plan after entry turn failed: '+(str(exc) or type(exc).__name__),
                                    entry_alignment=entry_report)
        if station_approach:
            # Apply terminal tolerances before sending the real station goal.
            xy_tolerance = (PICKUP_TRACKING_TOLERANCE_M
                            if is_pickup_station(self.keepout,item['name']) else .04)
            yaw_tolerance = .07
        report=self.executor.execute(item,plan,context=context,phase=phase,
            xy_tolerance=xy_tolerance,yaw_tolerance=yaw_tolerance,cancel_distance=cancel_distance,
            handoff_released=prefix_report is not None)
        if station_approach and report.get('actual_pose'):
            report['final_error_m'],report['final_yaw_error_rad']=arrival_error(item['pose'],report['actual_pose'])
        if prefix_report is not None:
            report['initial_contact_prefix']=prefix_report
            report['motion_goal_sent']|=prefix_report['motion_command_sent']
        if entry_report is not None:
            report['entry_alignment']=entry_report
            report['motion_goal_sent']|=entry_report['motion_goal_sent']
        report['leg_elapsed_s']=time.monotonic()-started
        if not report['passed']:
            report.setdefault('first_failure_stage',report.get('failure_stage',report['phase']))
            if not report.get('actual_pose'):
                report['actual_pose']=self.last_pose()
        return report

    def follow_path(self,item,plan,context,xy,yaw_tolerance,*,arm_work=None):
        plan = dict(plan)
        pickup_depth = plan.pop('pickup_depth_view', None)
        io=RosNavigationTransport(self)
        started=io.now()
        stop_budget=self.executor_stop_budget()
        end=context.deadline if context is not None else started+plan['timeout_s']+stop_budget
        motion_end=min(end-stop_budget,started+plan['timeout_s'])
        report=dict(name=item['name'],goal=list(item['pose']),plan=plan,phase='path',
                    passed=False,arrival_confirmed=False,motion_goal_sent=False,
                    output_lease_opened=False,output_released=False,stationary=False)
        route={}
        completed=False
        arm_worker = None
        arm_cancel = threading.Event()
        arm_error = []
        arm_times = {}

        def move_arm_in_transit():
            try:
                arm_work(arm_cancel, end)
            except Exception as exc:
                arm_error.append(str(exc) or type(exc).__name__)
            else:
                arm_times['arm_transit_finished_at'] = io.now()

        pickup_edge = plan.get('measured_pickup_edge',plan.get('measured_west_edge',{}))
        west_arrival = bool(pickup_edge.get('arrival'))
        parameter='/suat_navigation_gate/route_request'
        loaded = 'payload_outer_radius_mm' in plan
        try:
            io.ready()
            if loaded:
                with self.lock:
                    if not (self.state or {}).get('loaded_footprint_routes'):
                        raise RuntimeError('navigation gate lacks loaded footprint support')
            io.prepare_heartbeat()
            if io.now()>=motion_end:
                raise TimeoutError('navigation deadline reached before opening path')
            if self.health_check:
                self.health_check()
            request=dict(points=plan['path_xy'],goal=list(item['pose']),
                contact_end=(plan['contact_handoff'][:2] if plan['contact_handoff'] else []),
                xy_tolerance=xy,yaw_tolerance=yaw_tolerance, west_arrival=west_arrival)
            if plan.get('departure_heading_rad') is not None:
                request['departure_heading_rad'] = plan['departure_heading_rad']
            if plan.get('reverse_short'):
                request['reverse_short'] = True
            if 'collection_nudge_m' in plan:
                request['collection_nudge_m'] = plan['collection_nudge_m']
            if plan.get('collection_yaw_only'):
                request['collection_yaw_only'] = True
            if plan.get('release_reverse'):
                request['release_reverse'] = True
                request['release_reverse_braking_reserve_m'] = plan['release_reverse_braking_reserve_m']
                if plan.get('reverse_stow_after_m') is not None:
                    request['reverse_stow_after_m'] = plan['reverse_stow_after_m']
            if plan.get('keepout_departure_end'):
                request['keepout_departure_end'] = plan['keepout_departure_end']
            if pickup_depth is not None:
                request['pickup_depth'] = pickup_depth
            if loaded:
                request['loaded_radius_m'] = plan['body_radius_m']
                if 'payload_lowest_overhang_mm' in plan:
                    request['payload_lowest_overhang_mm'] = plan['payload_lowest_overhang_mm']
                if plan.get('fixed_arm_transport'):
                    request['fixed_arm_transport'] = True
            rospy.set_param(parameter,request)
            with self.lock:
                self.output_stats=(0,io.now(),0.)
                if self.trace_directory is not None:
                    self.motion_trace={'cmd_vel':[], 'odometry':[]}
            self.path_transport=io
            try:
                result=io.service('follow_path')
                if not result.success:
                    raise RuntimeError(result.message)
                report['output_lease_opened']=True
                response=json.loads(result.message)
                if (pickup_depth is not None or 'collection_nudge_m' in plan) and response.get('applied_goal') is not None:
                    report['goal']=response['applied_goal']
                if loaded and (response.get('applied_radius_m', 0.) < plan['body_radius_m']
                               or response.get('central_keepout_radius_m', 0.) < plan['central_keepout_radius_m']):
                    raise RuntimeError('navigation gate did not apply the loaded footprint')
            finally:
                rospy.delete_param(parameter)
            if self.health_check:
                self.health_check()
            io.start_heartbeat(response['token'])
            while not io.shutdown() and io.now()<motion_end:
                if self.health_check:
                    self.health_check()
                with self.lock:
                    state=dict(self.state or {})
                    age=io.now()-self.state_at
                if age>.7:
                    raise RuntimeError('path controller feedback expired')
                current=state.get('route') or {}
                if current.get('id')==response['route_id']:
                    route=current
                    if route['status']=='COMPLETED':
                        completed=True
                        break
                    if route['status']=='FAILED':
                        raise RuntimeError(route['error'])
                    if arm_error:
                        raise RuntimeError('arm transit failed: '+arm_error[0])
                    if arm_work is not None and arm_worker is None and route.get('arm_transit_ready'):
                        arm_times['arm_transit_started_at'] = io.now()
                        arm_worker = threading.Thread(target=move_arm_in_transit, daemon=True)
                        arm_worker.start()
                io.sleep(.05)
            if not completed:
                raise TimeoutError('navigation deadline reached')
        except (Exception,KeyboardInterrupt) as exc:
            report['error']=str(exc) or type(exc).__name__
            report['timed_out']=isinstance(exc,TimeoutError)
        finally:
            if not completed:
                arm_cancel.set()
            self.path_transport=None
            if report['output_lease_opened']:
                report['stop_started_at'] = io.now()
                try:
                    if not io.stop():
                        raise RuntimeError('path stop was not acknowledged')
                except Exception as exc:
                    report['stop_error']=str(exc)
                finally:
                    io.stop_heartbeat()
                try:
                    report['stationary']=io.settle(min(end,io.now()+stop_budget))
                    if io.stationary_evidence is not None:
                        report['stationary_pose_evidence'] = io.stationary_evidence
                    report['output_released']=report['stationary'] and io.release()
                except Exception as exc:
                    report['release_error']=str(exc)
            else:
                io.stop_heartbeat()
            if arm_worker is not None:
                if not report['output_released']:
                    arm_cancel.set()
                join_budget = end-io.now() if completed and report['output_released'] else 3.
                arm_worker.join(timeout=max(0., join_budget))
                if arm_worker.is_alive():
                    arm_cancel.set()
                    report['arm_transit_error'] = 'arm worker did not finish before the handoff deadline'
                elif arm_error:
                    report['arm_transit_error'] = arm_error[0]
                report.update(arm_times)
        report['actual_pose']=self.last_pose()
        if report['actual_pose'] is not None:
            final_error,final_yaw=arrival_error(report['goal'],report['actual_pose'])
            report.update(final_error_m=final_error,final_yaw_error_rad=final_yaw)
            report['arrival_confirmed']=completed and final_error<=xy and final_yaw<=yaw_tolerance
            if plan.get('release_reverse') and route.get('release_reverse_stop_m') is not None:
                report['release_reverse_stop_m']=route['release_reverse_stop_m']
                report['arrival_confirmed']=completed
            if 'collection_nudge_m' in plan and route.get('collection_nudge_stop_m') is not None:
                report['collection_nudge_stop_m'] = route['collection_nudge_stop_m']
                report['arrival_confirmed'] = completed
            if west_arrival and self.keepout.raster_distance(report['actual_pose']) <= plan['central_keepout_radius_m']:
                report.update(arrival_confirmed=False, error='pickup station stopped inside the measured footprint')
        report['passed']=(report['arrival_confirmed'] and report['output_released']
                          and not report.get('stop_error') and not report.get('arm_transit_error'))
        if not report['passed']:
            report.setdefault('error', report.get('arm_transit_error')
                              or 'arrival, stationary odometry or output release was not confirmed')
            report['first_failure_stage']='path'
        with self.lock:
            output=self.output_stats
            report['travel_m']=(self.state or {}).get('travel_m') if report['output_lease_opened'] else 0.
            self.output_stats=None
            trace=self.motion_trace
            self.motion_trace=None
        report.update(route=route,motion_goal_sent=bool(route.get('moving')),
                      output_messages=output[0] if output else 0,
                      output_max_gap_s=output[2] if output else None,
                      odom_turn_reversals=route.get('reversals',0),
                      odom_peak_mps=route.get('peak_mps',0.),
                      leg_elapsed_s=io.now()-started)
        if trace is not None:
            braking=terminal_braking(trace['cmd_vel'],trace['odometry'],report['stationary'])
            path=self.trace_directory/(str(time.monotonic_ns())+'.json')
            trace.update(station=item['name'],route_id=route.get('id'),goal_map=report['goal'],
                         start_map=plan['start_pose'],stop_map=report['actual_pose'],
                         stationary=report['stationary'],braking=braking,
                         measured_peak_mps=max((abs(row[2]) for row in trace['odometry']),default=None),
                         measured_peak_radps=max((abs(row[3]) for row in trace['odometry']),default=None),
                         cmd_vel_columns=['monotonic_s','v_mps','w_radps'],
                         odometry_columns=['monotonic_s','stamp_s','v_mps','w_radps','x_m','y_m','yaw_rad'])
            try:
                path.parent.mkdir(parents=True,exist_ok=True)
                path.write_text(json.dumps(trace,allow_nan=False)+'\n',encoding='utf-8')
                report.update(motion_trace=str(path), terminal_braking=braking)
            except (OSError,ValueError) as exc:
                report['motion_trace_error']=str(exc)
        return report

    def cancel(self):
        io=getattr(self,'path_transport',None)
        if io is not None:
            io.stop()
        if hasattr(self,'executor'):
            self.executor.cancel()

    def close(self):
        with self.lock:
            self.closed=True
            self.route_preview=None
        self.cancel()
        for subscription in self.subs:
            subscription.unregister()


class RosNavigationTransport:
    """ROS action/parameters/gate/sensors owned by one shared executor."""
    ACTIVE=(0,1,6,7)

    def __init__(self,navigator):
        self.navigator=navigator
        self.generation=None
        self.terminal=None
        self.sent=False
        self.heartbeat=None
        self.heartbeat_quit=threading.Event()
        self.worker=None
        self.stationary_evidence=None

    def now(self):return time.monotonic()
    def sleep(self,duration):time.sleep(duration)
    def shutdown(self):return rospy.is_shutdown()

    def ready(self):
        node=self.navigator
        if getattr(node,'health_check',None):node.health_check()
        if not getattr(node,'connected',node.nav is not None):node.connect_control()
        with node.lock:
            if node.state is None or self.now()-node.state_at>.7:
                raise ValueError('fresh navigation gate state missing')
            if node.state.get('owner')!=node.owner:
                raise ValueError('navigation output belongs to another owner')
            if node.state.get('state')=='ARMED':
                raise ValueError('navigation output is already leased')

    @staticmethod
    def service(name):
        return rospy.ServiceProxy('/suat_navigation_gate/'+name,Trigger)()

    def stop(self):return bool(self.service('stop').success)

    def cancel_owned(self):
        if self.sent and self.navigator.nav.get_state() in self.ACTIVE:
            self.navigator.nav.cancel_goal()

    def settle(self,deadline):
        self.stationary_evidence=None
        still_since=None
        while self.now()<deadline and not self.shutdown():
            node=self.navigator
            with node.lock:
                pose,linear,angular,age=node.measured()
                state=dict(node.state or {})
                fast_handoff = state.get('fast_handoff') is True
                stamp=node.odom[1].header.stamp.to_sec() if fast_handoff else None
                now=self.now()
                state_age=now-node.state_at
            idle=(not self.sent or node.nav.get_state() not in self.ACTIVE)
            stationary=(all(math.isfinite(v) for v in (linear,angular,age)) and
                        0<=age<=.4 and abs(linear)<.015 and abs(angular)<.03)
            ready=(state_age<=.7 and state.get('owner')==node.owner and
                   state.get('state') in ('DISARMED','LATCHED') and state.get('health') is None and
                   state.get('inputs_clear') is True and state.get('active_goal') is False and idle)
            if fast_handoff:
                proof = state.get('stationary_pose_evidence')
                if ready and current_stop(proof,now,pose,stamp,age):
                    self.stationary_evidence=proof
                    return True
            elif stationary and ready:
                if still_since is None:still_since=self.now()
                if self.now()-still_since>=.5:return True
            else:still_since=None
            self.sleep(.05)
        return False

    def configure(self,xy,yaw_tolerance):
        changes={'xy_goal_tolerance':xy,'yaw_goal_tolerance':yaw_tolerance}
        mode=self.navigator.planner_mode
        actual=rospy.get_param(PLANNER_NAMESPACE,{})
        if not settings_match(actual,changes):
            from dynamic_reconfigure.client import Client

            actual=Client(PLANNER_NAMESPACE,timeout=2.).update_configuration(changes)
        expected = dict(changes, **planner_speed_limits(self.navigator.speed))
        if mode is not None:
            expected.update(local_planner_settings(mode))
        if not settings_match(actual, expected):
            raise ValueError('local planner did not confirm the fixed profile and goal tolerances')
        return actual

    def arm(self):
        result=self.service('arm')
        if not result.success:raise ValueError('output disabled: '+result.message)
        response=json.loads(result.message)
        profile=speed_profile(self.navigator.speed)
        if (response.get('linear_cap_mps')!=profile['linear']
                or response.get('angular_cap_radps')!=profile['angular']):
            self.stop()
            raise ValueError('navigation gate did not confirm the selected motion limits')
        return response['token']

    def prepare_heartbeat(self):
        if self.heartbeat is None:
            self.heartbeat=rospy.Publisher('/suat/navigation/heartbeat',String,queue_size=1,latch=False)
        deadline=self.now()+3.
        while not self.heartbeat.get_num_connections() and self.now()<deadline and not self.shutdown():
            self.sleep(.05)
        if not self.heartbeat.get_num_connections():raise ValueError('heartbeat not connected')

    def start_heartbeat(self,token):
        self.prepare_heartbeat()
        self.heartbeat_quit.clear()
        def renew():
            sequence=0
            while not self.heartbeat_quit.is_set() and not self.shutdown():
                self.heartbeat.publish(String(data=json.dumps({'token':token,'sequence':sequence})))
                sequence+=1
                self.heartbeat_quit.wait(.1)
        self.worker=threading.Thread(target=renew,daemon=True)
        self.worker.start()

    def stop_heartbeat(self):
        self.heartbeat_quit.set()
        if self.worker:self.worker.join(timeout=.5)
        if self.heartbeat:self.heartbeat.unregister()
        self.worker=self.heartbeat=None

    def send_goal(self,pose,generation):
        if getattr(self.navigator,'health_check',None):self.navigator.health_check()
        self.generation=generation
        self.terminal=None
        goal=MoveBaseGoal();goal.target_pose=self.navigator.stamped(pose)
        def finished(status,result):
            if generation==self.generation:self.terminal=status
        self.sent=True
        with self.navigator.lock:
            self.navigator.output_stats=(0,self.now(),0.)
        self.navigator.nav.send_goal(goal,done_cb=finished)

    def sample(self):
        node=self.navigator
        if getattr(node,'health_check',None):node.health_check()
        odom,linear,angular,age=node.measured()
        pose=node.pose()
        with node.lock:
            state=dict(node.state or {})
            state_age=self.now()-node.state_at
            output=getattr(node,'output_stats',None)
        status=self.terminal if self.terminal is not None else node.nav.get_state()
        status_text=node.nav.get_goal_status_text() if self.terminal is not None else ''
        return {'generation':self.generation,'status':status,'pose':pose,'odom_pose':odom,
                'linear':linear,'angular':angular,'age':age,'gate_state':state.get('state'),
                'gate_age':state_age,'gate_reason':state.get('reason'),'gate_health':state.get('health'),
                'status_text':status_text, 'output_messages':output[0] if output is not None else 0,
                'output_max_gap_s':max(output[2],self.now()-output[1]) if output is not None else None}

    def release(self):
        return bool(self.service('release').success)
