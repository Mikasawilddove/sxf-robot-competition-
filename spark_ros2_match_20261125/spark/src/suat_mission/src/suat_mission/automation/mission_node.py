#!/usr/bin/env python3
"""ROS 1 adapter. Motion is locked until configuration and feedback are verified."""
import math
import json
import base64
from collections import deque
import io
from dataclasses import asdict, replace
import os
from pathlib import Path
import threading
import time
import uuid
from urllib.parse import quote, urlencode

import actionlib
import rospy
import tf2_ros
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseActionResult
from swiftpro.msg import position, status
from vision_msgs.msg import Detection2DArray

from suat_mission.manipulation.calibration import PlanarCalibration
from suat_mission.vision.board_recognition import BoardReader
from suat_mission.automation.mission import (
    Mission, MissionConfig, MissionDeadlineReached, MissionError, PICKUP_FRAME_EXPIRED,
)
from suat_mission.vision.perception import COCO_IDS, Detection, OBJECTS, select_target
from suat_mission.contracts import ActionResult, Outcome
from suat_mission.observations import decode_scene, decode_placement
from suat_mission.automation.run_gate import RunGate
from suat_mission.navigation.navigation_ros import Navigator, NavigationPlanError, RosNavigationTransport
from suat_mission.automation.scope import scope_from_config
from suat_mission.automation.readiness import inspect_config, validate_board_configuration
from suat_mission.automation.run_record import RunRecorder, file_identity
from suat_mission.navigation.navigation_map import load_binding
from suat_mission.automation.resource_binding import validate_waypoint_binding
from suat_mission.navigation.map_identity import map_identity
from suat_mission.navigation.pickup_keepout import is_pickup_station
from suat_mission.navigation.stations import (
    PICKUP_OBSERVATION_TOLERANCE_M, SORTING, coarse_observation_arrival,
    pickup_observation_ready, recoverable_navigation_target,
)


class RosRobot:
    def __init__(self, permitted=lambda: True, config=None):
        self.config = config
        self.stop_event = threading.Event()
        self.command_lock = threading.RLock()
        self.nav_active = False
        self.permitted = permitted
        self.cv = threading.Condition()
        self.frames = []
        self.frame_seq = 0
        self.last_stamp = None
        self.board_observations = []
        self.observation_seq = 0
        self.feedback = {"arrived": (None, 0, 0.0), "attached": (None, 0, 0.0)}
        self.deadline = float('inf')
        self.holding = False
        self.latest_scene = None
        self.selected_scene = None
        self.scene_seq = 0
        self.placement_pending = None
        self.placement_result = None
        self.active_context = None
        self._load_config()
        direct = self._param('execution_backend') == 'serial_rgbd'
        self.arm = None if direct else rospy.Publisher('/position_write_topic', position, queue_size=1)
        self.pump = None if direct else rospy.Publisher('/pump_topic', status, queue_size=1)
        self._navigator = None
        self.placement_request = rospy.Publisher('/suat/placement/request', String, queue_size=1, latch=False)
        self.subs = [rospy.Subscriber('/objects', Detection2DArray, self._detections, queue_size=1),
                     rospy.Subscriber(self._param('instances_topic','/suat/perception/instances'), String, self._instances, queue_size=1),
                     rospy.Subscriber('/suat/placement/result', String, self._placement, queue_size=10),
                     rospy.Subscriber(self._param('arm_arrived_topic'), Bool, self._feedback, 'arrived', queue_size=10),
                     rospy.Subscriber(self._param('object_attached_topic'), Bool, self._feedback, 'attached', queue_size=10)]

    def _param(self, name, default=None):
        config = getattr(self, 'config', None)
        return config.get(name, default) if config is not None else rospy.get_param('~' + name, default)

    def _load_config(self):
        if self._param('hardware_ready', False) is not True:
            raise ValueError('hardware_ready is false: complete and verify the on-site configuration')
        if self._param('board_slots_confirmed', False) is not True:
            raise ValueError('camera orientation and board slots have not been confirmed')
        if self._param('calibration_verified', False) is not True:
            raise ValueError('calibration has not been verified')
        for gate in ('identity_source_verified', 'feedback_source_verified', 'placement_source_verified',
                     'control_chain_verified'):
            if self._param(gate, False) is not True:
                raise ValueError(gate + ' is false: independent on-site verification required')
        self.calibration_id = self._param('calibration_id', '')
        if not isinstance(self.calibration_id, str) or not self.calibration_id.strip():
            raise ValueError('missing calibration_id')
        zones = self._param('board_slots')
        if len(zones) != 3 or set(zones) != {'B', 'C', 'D'}:
            raise ValueError('invalid board slots')
        if self._param('board_axis', 'x') not in ('x', 'y'):
            raise ValueError('board_axis must be x or y')
        validate_board_configuration(self.config if self.config is not None else rospy.get_param('~', {}))
        self.map_binding = load_binding(Path(__file__).resolve().parents[5])
        self.waypoint_map_identity = validate_waypoint_binding(
            self.config if self.config is not None else rospy.get_param('~', {}), self.map_binding)
        self.scope = scope_from_config({'mission_scope': self._param('mission_scope', 'full'),
                                        'sorting_points': self._param('sorting_points', ['Sorting_N', 'Sorting_W'])})
        self.points = self._param('waypoints', {})
        for name in self.scope.required_points:
            p = self.points.get(name)
            if not isinstance(p, (list, tuple)) or len(p) != 3 or not all(math.isfinite(float(v)) for v in p):
                raise ValueError('missing or invalid waypoint: ' + name)
        paths = self._param('calibration_files', {})
        self.calibrations = {}
        for label in self.scope.labels:
            if not paths.get(label):
                raise ValueError('missing verified calibration file for ' + label)
            with open(os.path.expanduser(paths[label]), 'r') as f:
                self.calibrations[label] = PlanarCalibration.from_values(f.read().split())
        self.bounds = self._bounds('arm_bounds', 4)
        self.z_bounds = self._bounds('arm_z_bounds', 2)
        if self.bounds[0] >= self.bounds[1] or self.bounds[2] >= self.bounds[3] or self.z_bounds[0] >= self.z_bounds[1]:
            raise ValueError('invalid arm bounds')
        self.grasp_z = self._param('grasp_z', {})
        if any(k not in self.grasp_z for k in self.scope.labels):
            raise ValueError('each block class requires a verified grasp height')
        self.approach = float(self._param('approach_offset', 0))
        self.lift = float(self._param('lift_offset', 0))
        if not all(math.isfinite(v) and v > 0 for v in (self.approach, self.lift)):
            raise ValueError('approach and lift offsets must be positive and verified')
        self.drops = self._param('drop_poses', {})
        for zone in self.scope.delivery_zones:
            if zone not in self.drops:
                raise ValueError('missing drop pose for zone ' + zone)
            self._check_pose(self.drops[zone])
        self.nav_timeout = float(self._param('navigation_timeout', 60.0))
        self.feedback_timeout = float(self._param('feedback_timeout', 15.0))
        self.observation_timeout = float(self._param('observation_timeout', 5.0))
        if not all(math.isfinite(v) and v > 0 for v in
                   (self.nav_timeout, self.feedback_timeout, self.observation_timeout)):
            raise ValueError('timeouts must be positive')

    def _bounds(self, name, size):
        value = self._param(name, [])
        if len(value) != size or not all(math.isfinite(float(x)) for x in value):
            raise ValueError('invalid parameter ' + name)
        return tuple(float(x) for x in value)

    def _check_pose(self, xyz):
        if len(xyz) != 3 or not all(math.isfinite(float(x)) for x in xyz):
            raise ValueError('invalid arm pose')
        x, y, z = map(float, xyz)
        if not (self.bounds[0] <= x <= self.bounds[1] and self.bounds[2] <= y <= self.bounds[3]
                and self.z_bounds[0] <= z <= self.z_bounds[1]):
            raise ValueError('arm pose outside configured limits')

    def _feedback(self, msg, name):
        with self.cv:
            self.feedback[name] = (bool(msg.data), self.feedback[name][1] + 1, time.monotonic())
            self.cv.notify_all()

    def set_deadline(self, value):
        self.deadline = value

    def _get_navigator(self):
        if self._navigator is None:
            # Use the same canonical workspace as preparation and map recording.
            root = Path(__file__).resolve().parents[5]
            self._navigator = Navigator(root, self._param('navigation_speed', 'fast'),
                                        owner='/suat_mission', health_check=self._ensure_running,
                                        planner_mode=self._param('navigation_planner_mode') or None,
                                        keepout_file=self._param('navigation_keepout_file',
                                            'data/navigation/central_pickup_keepout.json'),
                                        trace_directory=self._param('run_directory'))
        return self._navigator

    def prepare_navigation(self):
        """Read map/action/gate readiness before Enter, without opening output."""
        navigator = self._get_navigator()
        navigator.grid()
        navigator.connect_control()

    def preflight(self, preparing=False):
        """Require live independent feedback and connected output drivers."""
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            if preparing:
                if (self.stop_event.is_set() or rospy.is_shutdown()
                        or not getattr(self, 'preparation_permitted', lambda: True)()):
                    raise MissionError('preparation was stopped')
            else:
                self._ensure_running()
            with self.cv:
                arrived = self.feedback['arrived']
                attached = self.feedback['attached']
            fresh = lambda item: item[0] is not None and time.monotonic() - item[2] < 2.0
            if (fresh(arrived) and fresh(attached) and arrived[0] is True and attached[0] is False
                    and self.arm.get_num_connections() and self.pump.get_num_connections()):
                return
            time.sleep(0.1)
        raise MissionError('preflight requires live independent arm-arrived and empty-gripper feedback plus connected drivers')

    def _detections(self, msg):
        # Preserve source-clock and ROS connection facts; reception is not a new image stamp.
        stamp = msg.header.stamp.to_nsec()
        received = rospy.Time.now().to_nsec()
        header = getattr(msg, '_connection_header', {}) or {}
        image_topic = self._param('board_image_topic', '')
        image_uri = ('ros-image://' + quote(image_topic, safe='/') + '?' + urlencode(
            {'stamp_ns': stamp, 'frame_id': msg.header.frame_id})) if image_topic else ''
        detected = []
        for obj in msg.detections:
            for hypothesis in obj.results:
                label = COCO_IDS.get(hypothesis.id)
                if label:
                    detected.append(Detection(label, hypothesis.score, obj.bbox.center.x, obj.bbox.center.y,
                                              obj.bbox.size_x, obj.bbox.size_y))
        with self.cv:
            self.observation_seq += 1
            self.board_observations.append((self.observation_seq, dict(
                detections=detected, stamp_ns=stamp, received_ros_ns=received,
                frame_id=msg.header.frame_id, publisher=header.get('callerid'),
                detection_topic=header.get('topic', '/objects'), image_source_uri=image_uri,
                image_source_basis='configured_image_topic_and_original_image_header', image_archived=False,
                declared_detector_source=self._param('board_detector_source', ''),
                declared_score_semantics=self._param('board_score_semantics', ''))))
            self.board_observations = self.board_observations[-100:]
            age = (received-stamp) / 1.e9
            if (stamp > 0 and 0 <= age <= float(self._param('observation_max_age', 2.0))
                    and (self.last_stamp is None or stamp > self.last_stamp)):
                self.last_stamp = stamp
                self.frame_seq += 1
                self.frames.append((self.frame_seq, detected))
                self.frames = self.frames[-100:]
            self.cv.notify_all()

    def _collect(self, count, timeout):
        if count <= 0:
            raise ValueError('frame count must be positive')
        with self.cv:
            after = self.frame_seq
            deadline = time.monotonic() + timeout
            while True:
                self._ensure_running()
                frames = [f for seq, f in self.frames if seq > after]
                if len(frames) >= count:
                    return frames[:count]
                remain = deadline - time.monotonic()
                if remain <= 0:
                    raise MissionError('timed out waiting for fresh detection frames')
                self.cv.wait(min(remain, 0.1))

    def _ensure_running(self, check_attachment=True):
        if time.monotonic() >= self.deadline:
            raise MissionDeadlineReached('competition deadline reached')
        if self.is_stopped():
            raise MissionError('stop requested')
        if self.active_context is not None and time.monotonic() >= self.active_context.deadline:
            raise MissionError('action deadline reached')
        if self.holding and check_attachment:
            with self.cv:
                attached, _, observed_at = self.feedback['attached']
            if attached is not True or time.monotonic() - observed_at > 2.0:
                raise MissionError('object attachment lost or feedback is stale')

    @staticmethod
    def _crop(frame, roi):
        if not roi:
            return frame
        if len(roi) != 4 or roi[0] >= roi[2] or roi[1] >= roi[3]:
            raise ValueError('invalid image ROI')
        return [d for d in frame if roi[0] <= d.x <= roi[2] and roi[1] <= d.y <= roi[3]]

    def read_board_frames(self):
        frames = self._collect(int(self._param('board_frames', 8)), float(self._param('board_timeout', 12.0)))
        roi = self._param('board_roi', [])
        return [self._crop(frame, roi) for frame in frames]

    def read_board_mapping(self, *, run_id):
        """Read this run's board through the geometry/direction/freshness decision seam."""
        config = self.config if self.config is not None else rospy.get_param('~', {})
        count = self._param('board_frames', 8)
        timeout = float(self._param('board_timeout', 12.0))
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('board_timeout must be finite and positive')
        with self.cv:
            after = self.observation_seq
            started_ns = rospy.Time.now().to_nsec()
        reader = BoardReader.from_config(run_id, config, started_ns=started_ns)
        transport, interrupted = [], None
        end = time.monotonic() + timeout
        try:
            while len(transport) < count:
                with self.cv:
                    self._ensure_running()
                    frames = [(seq, frame) for seq, frame in self.board_observations if seq > after]
                    if not frames:
                        remaining = end-time.monotonic()
                        if remaining <= 0:
                            break
                        self.cv.wait(min(remaining, .1))
                        continue
                for seq, frame in frames[:count-len(transport)]:
                    after = seq
                    publisher_matches = frame['publisher'] == self._param('board_detector_publisher')
                    reader.observe(frame['detections'], run_id=run_id, stamp_ns=frame['stamp_ns'],
                        now_ns=rospy.Time.now().to_nsec(), frame_id=frame['frame_id'],
                        image_id=frame['image_source_uri'],
                        source=frame['declared_detector_source'] if publisher_matches else 'unverified_publisher',
                        score_semantics=frame['declared_score_semantics'])
                    transport.append(dict({key: value for key, value in frame.items() if key != 'detections'},
                                          publisher_matches=publisher_matches))
        except MissionError as exc:
            interrupted = exc
        result = reader.result(now_ns=rospy.Time.now().to_nsec())
        result.evidence.update(transport_frames=transport,
            collection_complete=len(transport) == count,
            collection_interruption=str(interrupted) if interrupted else None,
            original_image_archive='SOURCE_URI_ONLY_NO_ORIGINAL_IMAGE_PIXELS_SAVED')
        sink = getattr(self, 'board_evidence_sink', None)
        if sink is not None:
            sink(asdict(result))
        if interrupted is not None:
            raise interrupted
        return result

    def _instances(self, msg):
        try:
            scene = decode_scene(msg.data, time.monotonic(), rospy.Time.now().to_sec(),
                                 float(self._param('observation_max_age', 2.0)), self.calibration_id,
                                 int(self._param('target_min_frames', 3)))
            with self.cv:
                if (self.latest_scene is not None and scene.scene_id == self.latest_scene.scene_id
                        and (scene.version <= self.latest_scene.version or
                             scene.source_stamp <= self.latest_scene.source_stamp)):
                    return
                self.latest_scene = scene
                self.scene_seq += 1
                self.cv.notify_all()
        except (ValueError, TypeError, KeyError) as exc:
            rospy.logwarn_throttle(5.0, 'Rejected instance observation: %s', exc)

    def detect_objects(self):
        # Class/proximity tracks from /objects cannot stand in for physical identity.
        with self.cv:
            after = self.scene_seq
            end = time.monotonic() + self.observation_timeout
            while time.monotonic() < end:
                self._ensure_running()
                if self.scene_seq > after:
                    self.selected_scene = self.latest_scene
                    return self.latest_scene
                self.cv.wait(min(.1, max(0.0, end - time.monotonic())))
        raise MissionError('no fresh physical-instance snapshot; identity producer is not implemented/verified')

    def _placement(self, msg):
        with self.cv:
            if self.placement_pending is None or self.placement_result is not None:
                return
            context, zone = self.placement_pending
            try:
                self.placement_result = decode_placement(msg.data, context, zone)
                self.cv.notify_all()
            except (ValueError, TypeError, KeyError):
                return

    def _output(self, function, *args):
        # Stop and command emission share a lock: an old worker cannot emit after stop returns.
        with self.command_lock:
            self._ensure_running()
            function(*args)

    def _execute(self, context, action, function):
        if context.action != action:
            raise MissionError('incorrect action context')
        self.active_context = context
        try:
            self._ensure_running()
            result = function()
            self._ensure_running()
            if isinstance(result, ActionResult):
                return result
            return ActionResult(context, Outcome.CONFIRMED if result else Outcome.UNKNOWN,
                                'adapter: ' + action + ' independent feedback transition verified'
                                if result else 'adapter completion was not verified')
        finally:
            self.active_context = None

    def _wait_feedback(self, name, expected, after, timeout, require_transition=False):
        deadline = time.monotonic() + timeout
        saw_opposite = not require_transition
        with self.cv:
            while time.monotonic() < deadline:
                self._ensure_running(check_attachment=not (name == 'attached' and expected is False))
                value, seq, _ = self.feedback[name]
                if seq > after:
                    if value != expected:
                        saw_opposite = True
                    elif saw_opposite:
                        return True
                self.cv.wait(min(0.1, max(0.0, deadline - time.monotonic())))
        return False

    def _move_arm(self, xyz):
        self._ensure_running()
        self._check_pose(xyz)
        with self.cv:
            seq = self.feedback['arrived'][1]
        self._output(self.arm.publish, position(*map(float, xyz)))
        # An arrival topic must show movement (false) and then fresh arrival (true).
        if not self._wait_feedback('arrived', True, seq, self.feedback_timeout, True):
            raise MissionError('arm motion was not independently verified')

    def pick(self, target, label, context):
        if not target.object_id or target.object_id != context.object_id:
            raise MissionError('pick target identity mismatch')
        scene = self.selected_scene
        if scene is None or scene.version != context.scene_version or target not in scene.detections:
            raise MissionError('pick target scene is missing or mismatched')
        if not 0 <= time.monotonic() - scene.observed_at <= float(self._param('observation_max_age', 2.0)):
            return self._execute(context, 'pick', lambda: ActionResult(
                context, Outcome.UNREACHABLE, PICKUP_FRAME_EXPIRED))
        return self._execute(context, 'pick', lambda: self._pick(target, label))

    def _pick(self, target, label):
        if self.holding:
            raise MissionError('already holding a block')
        with self.cv:
            attached, _, observed_at = self.feedback['attached']
        if attached is not False or time.monotonic() - observed_at > 2.0:
            raise MissionError('fresh independent no-object feedback required before grasp')
        x, y = self.calibrations[label].project(target.x, target.y, self.bounds)
        z = float(self.grasp_z[label])
        for pose in ((x, y, z + self.approach), (x, y, z), (x, y, z + self.lift)):
            self._check_pose(pose)
        self._move_arm((x, y, z + self.approach))
        self._move_arm((x, y, z))
        with self.cv:
            seq = self.feedback['attached'][1]
        self._ensure_running()
        self._output(self.pump.publish, status(1))
        if not self._wait_feedback('attached', True, seq, self.feedback_timeout):
            raise MissionError('suction was not independently verified')
        self.holding = True
        self._move_arm((x, y, z + self.lift))
        self._ensure_running()
        return True

    def drop(self, zone, label, context):
        return self._execute(context, 'place', lambda: self._drop(zone, label, context))

    def _drop(self, zone, label, context):
        if not self.holding:
            raise MissionError('no verified object to release')
        self._move_arm(self.drops[zone])
        with self.cv:
            seq = self.feedback['attached'][1]
        self._ensure_running()
        self._output(self.pump.publish, status(0))
        if not self._wait_feedback('attached', False, seq, self.feedback_timeout):
            raise MissionError('release was not independently verified')
        self.holding = False
        # Empty suction alone does not show where the block landed.
        with self.cv:
            self.placement_pending = (context, zone)
            self.placement_result = None
        request = dict(asdict(context), zone=zone)
        try:
            self._output(self.placement_request.publish, String(data=json.dumps(request)))
            with self.cv:
                end = min(context.deadline, time.monotonic() + self.observation_timeout)
                while time.monotonic() < end:
                    self._ensure_running()
                    if self.placement_result is not None:
                        return self.placement_result
                    self.cv.wait(min(.1, max(0.0, end - time.monotonic())))
            return ActionResult(context, Outcome.UNKNOWN, 'release seen, but final placement was not observed')
        finally:
            with self.cv:
                self.placement_pending = None

    def navigate(self, name, remaining, context):
        return self._execute(context, 'navigate', lambda: self._navigate(name, remaining))

    def _before_navigation(self, name):
        pass

    def _navigate(self, name, remaining, *, forward_m=None, yaw_adjustment=0., payload_outer_radius_mm=None,
                  payload_lowest_overhang_mm=None, collection_nudge_m=None, pickup_depth=None,
                  pickup_grids=None, target_pickup_goals=(), arm_work=None,
                  release_reverse=False, reverse_stow_after_m=None, fixed_arm_transport=False,
                  collection_goal=None, collection_turn_yaw=None):
        from suat_mission.navigation.pickup_keepout import is_pickup_station, pickup_station_goal
        from suat_mission.navigation.navigation_budget import NavigationBudget
        from suat_mission.navigation.navigation_gate import goal_is_free, goal_check_radius
        started = time.monotonic()
        self.last_navigation_result = None
        budget = NavigationBudget(self.nav_timeout)
        self._ensure_running()
        navigator = self._get_navigator()
        body_radius = navigator.radius_with_payload(payload_outer_radius_mm)
        candidate = (forward_m is not None or target_pickup_goals or name == 'Classification_area'
                     or name in getattr(self, 'board_candidates', {})
                     or name in self.scope.sorting_points)
        actual_pose = navigator.pose()
        grid, pickup_view_grid = pickup_grids if pickup_grids is not None else (navigator.grid(), None)
        if target_pickup_goals:
            goal = target_pickup_goals[0]
        elif collection_turn_yaw is not None:
            goal = [*actual_pose[:2], collection_turn_yaw]
        elif collection_nudge_m is not None:
            x, y, yaw = actual_pose
            goal = [x + collection_nudge_m * math.cos(yaw),
                    y + collection_nudge_m * math.sin(yaw), yaw]
        elif forward_m is None:
            goal = list(collection_goal if collection_goal is not None else self.points[name])
        elif forward_m < 0.:
            x, y, yaw = actual_pose
            goal = [x + forward_m*math.cos(yaw), y + forward_m*math.sin(yaw), yaw]
        else:
            x, y, yaw = actual_pose
            goal = None
            if pickup_view_grid is None:
                pickup_view_grid = navigator.grid(include_keepout=False)
            body_reserve = goal_check_radius(body_radius, precise_pickup=True)
            measured_face = (navigator.keepout is not None
                             and navigator.keepout.uses_measured_pickup_face(actual_pose))
            if measured_face:
                body_reserve = navigator.keepout.radius_for_payload(
                    navigator.radius, body_radius, payload_lowest_overhang_mm)
            steps = range(math.floor(min(forward_m, .045) / .005), 1, -1) if forward_m else (0,)
            depth_rejection = None
            for step in steps:
                distance = .005 * step
                direction = yaw + yaw_adjustment
                point = [x + distance*math.cos(yaw), y + distance*math.sin(yaw), direction]
                if pickup_depth is not None:
                    try:
                        plan = navigator.plan(actual_pose, point, grid,
                            pickup_view_grid=pickup_view_grid, pickup_depth=pickup_depth,
                            payload_outer_radius_mm=payload_outer_radius_mm,
                            payload_lowest_overhang_mm=payload_lowest_overhang_mm)
                    except NavigationPlanError as exc:
                        depth_rejection = str(exc)
                        continue
                    goal = point
                    break
                if (navigator.keepout is not None
                        and navigator.keepout.pickup_approach_clear(actual_pose, point, body_reserve)
                        and (measured_face or goal_is_free(grid, *point[:2], radius=navigator.radius))
                        and goal_is_free(pickup_view_grid, *point[:2], radius=goal_check_radius(body_radius))):
                    goal = point
                    break
            if goal is None:
                if depth_rejection:
                    return ActionResult(self.active_context, Outcome.UNREACHABLE, depth_rejection)
                return ActionResult(self.active_context, Outcome.UNREACHABLE,
                                    'no forward pickup adjustment with map and keepout clearance')
        item = {'name': name, 'pose': goal}
        sink = getattr(self, 'navigation_evidence_sink', None)
        try:
            pickup_station=bool(target_pickup_goals) or is_pickup_station(navigator.keepout,name)
            collection_straight = collection_nudge_m is not None and not release_reverse
            def plan_to(pose):
                behind = (pose[0]-actual_pose[0])*math.cos(actual_pose[2])+(
                    pose[1]-actual_pose[1])*math.sin(actual_pose[2])
                sideways = (pose[1]-actual_pose[1])*math.cos(actual_pose[2])-(
                    pose[0]-actual_pose[0])*math.sin(actual_pose[2])
                pickup_retreat = forward_m is not None and forward_m < 0.
                reverse = ((bool(target_pickup_goals) or collection_nudge_m is not None
                            or pickup_retreat)
                           and -.12 - 1e-6 <= behind <= -.015 + 1e-6 and abs(sideways) <= .003
                           and abs(math.remainder(pose[2]-actual_pose[2],math.tau)) <= .04)
                if pickup_retreat and not reverse:
                    raise NavigationPlanError('pickup retreat requires the short reverse controller', {})
                planned = navigator.plan(actual_pose, pose, grid,
                                         pickup_station=pickup_station,
                                         pickup_view_grid=None if target_pickup_goals else pickup_view_grid,
                                         payload_outer_radius_mm=payload_outer_radius_mm,
                                         payload_lowest_overhang_mm=payload_lowest_overhang_mm,
                                         align_goal_yaw=not reverse and (bool(target_pickup_goals)
                                             or (forward_m is None and collection_nudge_m is None)),
                                         saved_map_only=collection_straight or (reverse and collection_nudge_m is not None),
                                         fixed_arm_transport=fixed_arm_transport)
                if collection_straight:
                    if (len(planned['path_xy'])!=2 or planned['contact_handoff']
                            or planned.get('keepout_departure_end')):
                        raise NavigationPlanError('collection correction has no clear straight corridor', planned)
                    planned['collection_nudge_m'] = collection_nudge_m
                elif reverse:
                    if (len(planned['path_xy'])!=2 or planned['contact_handoff']
                            or planned.get('keepout_departure_end')):
                        raise NavigationPlanError('reverse correction has no clear straight corridor', planned)
                    planned['reverse_short'] = True
                    if release_reverse:
                        planned.update(release_reverse=True,reverse_stow_after_m=reverse_stow_after_m)
                        planned['release_reverse_braking_reserve_m'] = float(
                            self._param('collection_reverse_braking_reserve_mm',25.))/1000.
                elif release_reverse:
                    raise NavigationPlanError('post-release retreat requires a straight reverse',planned)
                return planned
            if target_pickup_goals:
                last_rejection = NavigationPlanError('target pickup route planning budget exhausted', {})
                for goal in target_pickup_goals:
                    if time.monotonic() + navigator.executor_stop_budget() >= self.active_context.deadline:
                        break
                    try:
                        plan = plan_to(goal)
                    except NavigationPlanError as exc:
                        last_rejection = exc
                        continue
                    item['pose'] = goal
                    break
                else:
                    raise last_rejection
            elif pickup_station and forward_m is None:
                recorded=list(goal)
                reserve=goal_check_radius(body_radius,precise_pickup=True)
                minimum=0.
                while True:
                    if minimum == 0. and (name == 'Sorting_W'
                                         or navigator.keepout.has_measured_faces):
                        item['pose'],backoff=recorded,0.
                    else:
                        try:
                            item['pose'],backoff=pickup_station_goal(navigator.keepout,recorded,reserve,
                                lambda pose: goal_is_free(grid,*pose[:2],radius=reserve),
                                minimum_backoff_m=minimum)
                        except ValueError as exc:
                            raise NavigationPlanError(str(exc),{'recorded_goal_pose':recorded}) from exc
                    try:
                        plan=plan_to(item['pose'])
                        break
                    except NavigationPlanError as exc:
                        minimum=min(.15, backoff+.05)
                        if (backoff >= .15 or str(exc) not in NavigationPlanError.STATION_ERRORS
                                or time.monotonic() + navigator.executor_stop_budget() >= self.active_context.deadline):
                            raise
            elif pickup_depth is None:
                plan=plan_to(item['pose'])
            if collection_nudge_m is not None and plan['path_length_m'] > abs(collection_nudge_m) + .025:
                raise NavigationPlanError('collection correction requires a short local path', plan)
            if collection_turn_yaw is not None and (
                    plan['path_length_m'] > 1e-6 or plan.get('contact_handoff')
                    or plan.get('keepout_departure_end')):
                raise NavigationPlanError('collection view search requires a stationary pivot', plan)
            if collection_turn_yaw is not None:
                plan['collection_yaw_only'] = True
            if pickup_station and forward_m is None and not target_pickup_goals:
                plan['pickup_station_stop']={'recorded_goal_pose':recorded,
                    'planned_goal_pose':item['pose'],'backoff_m':backoff}
            plan['foreground_planning_s']=time.monotonic()-started
        except NavigationPlanError as exc:
            report={'passed':False,'phase':'planning','target':item,'first_failure_stage':'planning',
                    'actual_pose':actual_pose,'leg_elapsed_s':time.monotonic()-started,
                    'error':str(exc),'rejected_plan':exc.plan,
                    'motion_goal_sent':False,'output_lease_opened':False}
            self.last_navigation_result=report
            if sink is not None:sink(report)
            recoverable_target = release_reverse or fixed_arm_transport or recoverable_navigation_target(
                name, candidate, self.holding, self.active_context.object_id)
            if recoverable_target and self.holding:
                self.serial_runtime.event('left_carry_blocked', object_id=self.active_context.object_id,
                                          station=name, reason=str(exc))
            if recoverable_target:
                return ActionResult(self.active_context, Outcome.UNREACHABLE,
                                    'no motion issued; recoverable station plan refused: '+str(exc))
            raise MissionError('navigate '+name+': '+str(exc)) from exc
        self._before_navigation(name)
        plan['timeout_s'] = min(plan['timeout_s'], self.nav_timeout, float(remaining))
        if collection_nudge_m is not None or collection_turn_yaw is not None:
            plan['timeout_s'] = min(plan['timeout_s'], 6.)
        with self.command_lock:
            self._ensure_running()
            self.nav_active = True
        try:
            if (forward_m is None and collection_nudge_m is None and collection_turn_yaw is None
                    and not target_pickup_goals):
                report = navigator.execute_leg(
                    item, plan, context=self.active_context, station_approach=True, budget=budget,
                    arm_work=arm_work)
            else:
                report = navigator.execute_leg(
                    item, plan, context=self.active_context, phase='align', budget=budget,
                    xy_tolerance=(.015 if collection_turn_yaw is not None else
                                  min(float(self._param('base_alignment_tolerance_m', .01)),
                                      max(.005, math.dist(actual_pose[:2], goal[:2]) / 2.))),
                    yaw_tolerance=.12 if collection_turn_yaw is not None else .04, arm_work=arm_work)
                if target_pickup_goals:
                    report['target_pickup_pose'] = list(goal)
                elif collection_nudge_m is not None:
                    report.update(collection_view_adjustment=True, requested_forward_m=collection_nudge_m)
                else:
                    report.update(pickup_view_adjustment=True, requested_forward_m=forward_m,
                                  planned_forward_m=math.dist(actual_pose[:2], goal[:2]))
            report['action_elapsed_s'] = time.monotonic()-started
            self.last_navigation_result = report
            empty_candidate = candidate and not self.holding and not self.active_context.object_id
            transport_blocked = (self.holding and self.active_context.object_id
                                 and name.startswith('Collection_'))
            pickup_coarse = not fixed_arm_transport and coarse_observation_arrival(
                report, is_pickup_station(navigator.keepout, name))
            if pickup_coarse:
                report['coarse_observation_arrival'] = True
            if sink is not None:
                sink(report)
            if report.get('arm_transit_error'):
                return ActionResult(self.active_context, Outcome.FAILED, json.dumps(report))
            if (release_reverse and report.get('motion_goal_sent') is False
                    and report.get('output_lease_opened') is False):
                return ActionResult(self.active_context, Outcome.UNREACHABLE, json.dumps(report))
            if (collection_straight and report.get('motion_goal_sent') is False
                    and report.get('output_lease_opened') is False
                    and report.get('error', '').startswith('collection correction ')):
                return ActionResult(self.active_context, Outcome.UNREACHABLE, json.dumps(report))
            if pickup_coarse:
                return ActionResult(self.active_context, Outcome.CONFIRMED,
                                    json.dumps(report, ensure_ascii=True))
            if ((empty_candidate or transport_blocked)
                    and navigator.can_try_next_station(report,self.active_context)):
                self._ensure_running()
                return ActionResult(self.active_context, Outcome.UNREACHABLE, json.dumps(report))
            outcome = (Outcome.CONFIRMED if report['passed'] else
                       Outcome.UNREACHABLE if report.get('stationary') and report.get('output_released') else
                       Outcome.FAILED)
            return ActionResult(self.active_context, outcome, json.dumps(report, ensure_ascii=True))
        finally:
            with self.command_lock:
                self.nav_active = False

    def is_stopped(self):
        return (self.stop_event.is_set() or not self.permitted() or rospy.is_shutdown()
                or time.monotonic() >= self.deadline)

    def stop_motion(self):
        with self.command_lock:
            self.stop_event.set()
            navigator = getattr(self, '_navigator', None)
            if navigator is not None:
                navigator.cancel()
            self.nav_active = False
        # No second /cmd_vel publisher; the shared owner stops its own output.
        # Do not command the pump or arm blindly if a block might be held.

    @staticmethod
    def log(message):
        rospy.loginfo('%s', message)

    def close(self):
        for sub in self.subs:
            sub.unregister()
        if self._navigator is not None:
            self._navigator.close()
        for pub in (self.arm, self.pump, self.placement_request):
            if pub is not None:
                pub.unregister()


class SerialRosRobot(RosRobot):
    """The same competition protocol, backed by measured serial and RGB-D scenes."""
    def _load_config(self):
        from suat_mission.automation.serial_mission import SerialMissionRuntime
        from suat_mission.manipulation.pickup_geometry import PickupGeometry
        from suat_mission.navigation.collection_clearance import StackClearance
        from suat_mission.navigation.pickup_grid import PickupGrid
        root=Path(__file__).resolve().parents[5]
        geometry=PickupGeometry.load(self._param('pickup_geometry_file'))
        self.calibration_id=geometry.calibration_id
        self.scope=scope_from_config(self.config)
        self.points=dict(self._param('waypoints',{}))
        self.board_candidates = {'Classification_area__'+item['id']: item
                                 for item in self.config.get('board_station_candidates', ())}
        self.points.update((name, item['pose']) for name, item in self.board_candidates.items())
        self.bounds=geometry.bounds[:4] if geometry.bounds else None
        self.z_bounds=geometry.bounds[4:] if geometry.bounds else None
        self.map_binding=load_binding(root)
        survey_file = self.config.get('pickup_grid_survey_file')
        self.pickup_grid = (PickupGrid.load(root, survey_file, geometry, self.points, self.map_binding)
                            if survey_file else None)
        self.pickup_station = None
        self.pickup_stop_pose = None
        self.pickup_grid_rejections = set()
        self.nav_timeout=float(self._param('navigation_timeout',60.))
        self.feedback_timeout=float(self._param('feedback_timeout',15.))
        self.observation_timeout=float(self._param('observation_timeout',5.))
        self.serial_runtime=SerialMissionRuntime(root,self.config,self._serial_scene,
            lambda: RosRobot._ensure_running(self,check_attachment=False))
        stack_margin = self.config.get('collection_stack_stop_margin_m')
        if stack_margin is not None and self.config.get('collection_placement_mode') == 'adaptive':
            if self.pickup_grid is None:
                raise ValueError('stack stopping clearance requires the measured camera mount')
            chassis_radius = float(rospy.get_param('/move_base/global_costmap/robot_radius', .20))
            self.serial_runtime.stack_clearance = StackClearance(
                self.pickup_grid.arm_xy_in_base, chassis_radius, float(stack_margin),
                float(self._param('base_alignment_tolerance_m', .01)))
        self._pickup_prepared = False
        self._parallel_a_leg_seen = False
        self._pending_release_left = False
        self._can_defer_release_left = False
        self._fixed_arm_departure_radius_mm = None
        self._collection_search_origin = None
        self.pickup_views = deque(maxlen=12)

    def _serial_scene(self, after, deadline):
        with self.cv:
            while time.monotonic()<deadline:
                if self.run_token is None:
                    if self.stop_event.is_set() or not self.preparation_permitted():
                        raise MissionError('preparation interrupted')
                else:
                    RosRobot._ensure_running(self,check_attachment=False)
                if self.latest_scene is not None and self.latest_scene.version>after:
                    age=time.monotonic()-self.latest_scene.observed_at
                    if 0<=age<=float(self._param('observation_max_age',2.)):
                        scene = self.latest_scene
                        break
                self.cv.wait(min(.1,max(0.,deadline-time.monotonic())))
            else:
                raise TimeoutError('no fresh physical-instance observation from the camera adapter')
        timing = scene.manipulation.get('timing')
        if isinstance(timing,dict):
            self.serial_runtime.event('scene_timing',source_stamp=scene.source_stamp,
                                      frame_to_use_s=age,timing=timing)
        return scene

    def preflight(self, preparing=False):
        if preparing:
            self._require_preparing()
            after = -1 if self.latest_scene is None else self.latest_scene.version
            self._serial_scene(after, time.monotonic()+self.observation_timeout)
        else:
            self._ensure_running(check_attachment=False)
        self.serial_runtime.open(preparing=preparing,
                                 check_preparing=self._require_preparing if preparing else None,
                                 write_if_running=getattr(self, 'arm_write_if_running', None))

    def _require_preparing(self):
        if rospy.is_shutdown() or self.stop_event.is_set() or not self.preparation_permitted():
            raise MissionError('preparation was stopped')

    def prepare_observation(self, kind):
        self._require_stopped_base()
        if kind != 'objects':
            return
        if self._pending_release_left:
            deadline = min(self.deadline, time.monotonic()+float(self._param('action_timeout',60.)))
            self.stow_after_placement(deadline)
        self._update_pickup_stop_pose()
        runtime = self.serial_runtime
        left_view = runtime.geometry.values.get('cake_pickup_view_left_mm')
        if not self._pickup_prepared or (left_view is not None and not runtime.last_release_label):
            deadline = min(self.deadline, time.monotonic()+float(self._param('action_timeout',60.)))
            runtime.prepare_empty_observation(
                self._param('arm_unfold_pose_mm', (191.74, -0.30, 124.09)), deadline,
                left_view=left_view)
            runtime.bootstrap(deadline)
            self._pickup_prepared = True
        runtime.observe_objects()

    def _update_pickup_stop_pose(self):
        if self.pickup_grid is None:
            return
        try:
            self.pickup_stop_pose = self._get_navigator().pose()
        except (ValueError, rospy.ROSException, tf2_ros.TransformException):
            self.pickup_stop_pose = None

    def _pickup_eligibility(self, target):
        if self.pickup_grid is None or target.label == 'cake':
            return 'configured'
        point = target.surface.get('arm_xyz_mm')
        cell, allowed = self.pickup_grid.classify(self.pickup_station, self.pickup_stop_pose, point)
        if allowed:
            return 'verified_grid'
        local = (self.pickup_station in self.pickup_grid.eligible and self.pickup_stop_pose is not None
                 and target.surface.get('top_face') is True and target.graspable is True
                 and not target.occluded_by
                 and self.serial_runtime.geometry.within_measured_pickup_reach(target.label, point))
        key = (target.object_id, cell, local)
        if key not in self.pickup_grid_rejections:
            self.pickup_grid_rejections.add(key)
            self.serial_runtime.event('pickup_cell_measured_reach' if local else 'pickup_cell_excluded',
                                      object_id=target.object_id, station=self.pickup_station, cell=cell,
                                      measured_top_mm=point, stopped_pose=self.pickup_stop_pose)
        return 'measured_reach' if local else None

    def pickup_scenes(self):
        """Yield stopped RGB-D snapshots until the first eligible candidates are found."""
        self.selected_scene = None
        self.pickup_views.clear()
        end = min(self.deadline, time.monotonic()+self.observation_timeout)
        received = False
        while time.monotonic() < end:
            try:
                scene = self.serial_runtime.fresh_scene(end)
            except TimeoutError:
                if not received:
                    raise
                break
            if self.pickup_grid is not None:
                scene = replace(scene,detections=tuple(target for target in scene.detections
                                                      if self._pickup_eligibility(target)))
            if not received:
                self.serial_runtime.event('pickup_first_stopped_scene', station=self.pickup_station,
                                          scene_version=scene.version,
                                          observation_wait_s=time.monotonic()-self.serial_runtime.observed_after,
                                          source_stamp=scene.source_stamp,
                                          eligible_detections=len(scene.detections),
                                          camera_candidates=scene.manipulation.get('pickup_candidates'))
            self.selected_scene = scene
            self.pickup_views.append(scene)
            received = True
            yield scene
        if received and not scene.detections:
            self.serial_runtime.event('pickup_no_eligible_stopped_scene', station=self.pickup_station,
                                      scene_version=scene.version,
                                      camera_candidates=scene.manipulation.get('pickup_candidates'))

    def _pickup_view_reference(self):
        now = time.monotonic()
        max_age = float(self._param('observation_max_age', 2.))
        geometry = self.serial_runtime.geometry
        pitch = float(self._param('cake_grid_pitch_mm'))
        reference_x = geometry.cake_forward_limit() - 10.
        partial = []
        for scene in reversed(self.pickup_views):
            if not 0. <= now - scene.observed_at <= max_age:
                continue
            correction = geometry.cake_view_correction(scene, pitch, reference_x)
            if correction is None:
                continue
            if len(correction['row_centers_arm_mm']) == 3:
                return dict(correction, row_scene_versions=[scene.version])
            partial.append((scene.version, correction))
        if not partial:
            return None
        version, latest = partial[0]
        for older_version, older in partial[1:]:
            if abs(latest['estimated_cake_x_mm'] - older['estimated_cake_x_mm']) <= 30.:
                conservative = min((latest, older), key=lambda item: item['requested_forward_mm'])
                return dict(conservative, row_scene_versions=[older_version, version])
        return None

    def _cake_view_reference(self):
        """Compatibility alias for older single-cake callers."""
        return self._pickup_view_reference()

    def _last_block_goals(self, target, deadline):
        from suat_mission.manipulation.pickup_geometry import GeometryUnavailable
        grid = self.pickup_grid
        stopped = self.pickup_stop_pose
        if grid is None or stopped is None:
            return ()
        runtime = self.serial_runtime
        geometry = runtime.geometry
        try:
            top = geometry.point(target)
            contact = geometry.contact_target(target, projection=geometry.grasp_projection(target, force_rgbd=True))
            geometry.require_suction_support(target, contact)
        except GeometryUnavailable:
            return ()
        world = grid.arm_xy_in_map(stopped, top[:2])
        # Keep the observed target central in the camera after repositioning.
        bearing = math.atan2(world[1]-stopped[1],world[0]-stopped[0])
        approach = float(geometry.values.get('approach_offset_mm', 40.))
        extra = float(runtime.config.get('ordinary_contact_extra_mm', 0.))
        lift = runtime.pickup_lift_mm(target.label, carry=True)
        goals = []
        for x in (320., 300., 280.):
            xyz = (x, 0., contact[2]-extra)
            try:
                poses = geometry.pickup_waypoints(xyz, target.label, approach=approach+extra, lift=lift+extra)
            except GeometryUnavailable:
                continue
            if not all(runtime.session.validate_target(pose, deadline) for pose in poses):
                continue
            headings = [stopped[2], *(bearing+i*math.pi/12 for i in range(-5,6))]
            for yaw in headings:
                goal = grid.pickup_pose(world, yaw, xyz[:2])
                travel = math.dist(stopped[:2], goal[:2])
                turn = abs(math.remainder(yaw-stopped[2], math.tau))
                if .025 <= travel <= .55 or (travel < .025 and turn >= .10):
                    goals.append((travel+.10*turn, goal))
        return [list(goal) for _,goal in sorted(goals)]

    def _fresh_ordinary_adjustment(self, context, labels, excluded_ids, *, allow_floor_probe=False,
                                   rejected_at_stop=(), last_block=False):
        from suat_mission.manipulation.pickup_geometry import GeometryUnavailable
        from suat_mission.navigation.pickup_depth import MAX_ADVANCE_M, MAX_AGE_S

        runtime = self.serial_runtime
        self._update_pickup_stop_pose()
        cutoff = rospy.Time.now().to_sec()
        runtime.observe_objects()
        deadline = min(context.deadline, time.monotonic()+self.observation_timeout)
        confidence = self._param('target_thresholds', {})
        default = float(self._param('target_min_confidence', .6))
        roi = self._param('target_roi') or None
        contact_tolerance = float(runtime.geometry.values.get('alignment_tolerance_mm', 5.))
        while time.monotonic() < deadline:
            try:
                scene = runtime.fresh_scene(deadline)
            except TimeoutError:
                break
            if scene.source_stamp < cutoff or not 0. <= rospy.Time.now().to_sec()-scene.source_stamp <= MAX_AGE_S:
                continue
            far = []
            depth = scene.manipulation.get('pickup_depth')
            depth_current = isinstance(depth, dict) and depth.get('stamp') == scene.source_stamp
            probe = []
            candidates = [target for target in scene.detections
                          if target.label in labels and target.object_id not in excluded_ids
                          and target.graspable is True and not target.occluded_by
                          and select_target([target],target.label,
                                            confidence.get(target.label,default),roi) is not None]
            if last_block and len(candidates) == 1:
                target = candidates[0]
                goals = self._last_block_goals(target, deadline)
                if goals:
                    return dict(object_id=target.object_id, label=target.label, target_pickup_goals=goals,
                                rechecked_scene=scene.version, source_stamp=scene.source_stamp), None, None
            for target in candidates:
                eligibility = self._pickup_eligibility(target)
                if not eligibility:
                    continue
                force_rgbd = eligibility == 'measured_reach'
                for option in runtime.geometry.pickup_options(target):
                    try:
                        projection = runtime.geometry.grasp_projection(option, force_rgbd=force_rgbd)
                        if runtime.geometry.ordinary_reach_from_controller:
                            contact = runtime.geometry.contact_target(option, projection=projection)
                            runtime.geometry.require_suction_support(option, contact, reserve_mm=contact_tolerance)
                            probe.append((target, contact, runtime.geometry.point(option)))
                            continue
                        if force_rgbd and not runtime.geometry.within_measured_pickup_reach(target.label, projection[0]):
                            continue
                        dx,dy = runtime.geometry.base_adjustment(option, projection=projection)
                        if dx <= 1.:
                            contact = runtime.geometry.contact_target(option, projection=projection)
                            runtime.geometry.check_pose(contact,pickup_label=target.label)
                            bounds = runtime.geometry.bounds
                            extended = bounds is not None and contact[0] > bounds[1]
                            if not extended and target.object_id not in rejected_at_stop:
                                return {'object_id': target.object_id, 'already_reachable': True}, depth, None
                            rise = float(runtime.geometry.values.get('approach_offset_mm', 40.))
                            lift = runtime.pickup_lift_mm(target.label, carry=True)
                            if (target.object_id not in rejected_at_stop
                                    and all(runtime.session.validate_target((*contact[:2], contact[2] + dz), deadline)
                                            for dz in (0., rise, lift))):
                                return {'object_id': target.object_id, 'already_reachable': True}, depth, None
                            dx,dy = runtime.geometry.base_adjustment(option, projection=projection,
                                                                     nominal_limit=True)
                    except GeometryUnavailable:
                        continue
                    far.append(dict(object_id=target.object_id,label=target.label,dx_mm=dx,dy_mm=dy,
                                    distance_mm=math.hypot(dx,dy),rechecked_scene=scene.version,
                                    source_stamp=scene.source_stamp))
            if probe:
                try:
                    snapped = self._ordinary_pickup_shift(probe, depth_current, deadline,
                                                          max_forward_mm=MAX_ADVANCE_M*1000.,
                                                          rejected_at_stop=rejected_at_stop)
                except TimeoutError:
                    break
                if snapped is not None:
                    target, distance_mm = snapped
                    if distance_mm == 0.:
                        return {'object_id': target.object_id, 'already_reachable': True}, depth, None
                    return dict(object_id=target.object_id, label=target.label,
                                requested_forward_mm=distance_mm, rechecked_scene=scene.version,
                                source_stamp=scene.source_stamp), depth, None
            if depth_current:
                if far:
                    return min(far,key=lambda item:item['dx_mm']), depth, None
                if allow_floor_probe and not probe:
                    return dict(requested_forward_mm=20., source_stamp=scene.source_stamp,
                                rechecked_scene=scene.version, reason='empty_row_floor_probe'), depth, None
        return None, None, ('no reachable station for the remaining observed block' if last_block else
                            'no fresh stopped RGB-D frame with a forward-reachable target and floor evidence')

    def _ordinary_pickup_shift(self, candidates, depth_current, deadline, *, max_forward_mm,
                               rejected_at_stop=()):
        from suat_mission.manipulation.pickup_geometry import GeometryUnavailable

        runtime = self.serial_runtime
        geometry = runtime.geometry
        approach = float(geometry.values.get('approach_offset_mm', 40.))
        yaw = float(geometry.values.get('arm_yaw_in_base_rad') or 0.)
        forward_x, forward_y = math.cos(yaw), -math.sin(yaw)
        limit = min(max_forward_mm, float(self._param('max_base_adjustment_mm', 100.)))
        steps = set(range(10, int(limit)+1, 5)) if depth_current else set()
        # Forward clearance comes from depth; the reverse controller uses the rear scan.
        steps.update(-distance for distance in range(15, min(45, int(limit))+1, 5))
        if depth_current and forward_x > 0.:
            for target, contact, measured in candidates:
                reference = geometry.measured_forward_reference(target.label)
                if reference is not None:
                    correction = math.ceil((max(contact[0],measured[0])-reference)/forward_x)
                    if 10 <= correction <= limit:
                        steps.add(correction)
        checked = {}
        for distance in (0, *sorted(steps, key=lambda value: (abs(value), value < 0.))):
            for target, contact, measured in candidates:
                if distance == 0 and target.object_id in rejected_at_stop:
                    continue
                if time.monotonic() >= deadline:
                    raise TimeoutError('pickup reach probe expired')
                shifted = [contact[0]-distance*forward_x, contact[1]-distance*forward_y, contact[2]]
                shifted_top = [measured[0]-distance*forward_x,
                               measured[1]-distance*forward_y, measured[2]]
                if not all(geometry.within_measured_pickup_reach(target.label, point)
                           for point in (shifted, shifted_top)):
                    continue
                try:
                    poses = geometry.pickup_waypoints(
                        shifted, target.label, approach=approach,
                        lift=runtime.pickup_lift_mm(target.label, carry=True))
                except GeometryUnavailable:
                    continue
                for pose in poses:
                    key = tuple(pose)
                    if key not in checked:
                        checked[key] = runtime.session.validate_target(pose, deadline)
                    if not checked[key]:
                        break
                else:
                    return target, float(distance)
        return None

    def align_pickup_view(self, station, *, context, adjustment=None, ordinary_labels=None,
                          excluded_ids=(), allow_floor_probe=False, rejected_at_stop=(), last_block=False):
        def align():
            self._require_stopped_base()
            if not self.ready_for_pickup():
                return ActionResult(context, Outcome.UNREACHABLE, 'pickup view alignment requires an empty arm')
            runtime = self.serial_runtime
            labels = ordinary_labels
            if labels is None and adjustment and adjustment.get('label') in ('banana','clock','teddybear'):
                labels = {adjustment['label']}
            def recover_station_view(reason):
                report = self.last_navigation_result or {}
                if report.get('passed') or not self.can_observe_pickup_at_stopped_pose(station):
                    return ActionResult(context, Outcome.UNREACHABLE, reason)
                runtime.event('pickup_realign_after_observation', station=station, reason=reason)
                return self._navigate(station, context.deadline-time.monotonic())

            pickup_depth = None
            pickup_grids = None
            if labels is not None:
                # Both map subscriptions finish before the new camera exposure.
                navigator = self._get_navigator()
                pickup_grids = navigator.grid(), navigator.grid(include_keepout=False)
                correction,pickup_depth,reason = self._fresh_ordinary_adjustment(
                    context,labels,excluded_ids,allow_floor_probe=allow_floor_probe,
                    rejected_at_stop=rejected_at_stop,last_block=last_block)
                if correction is None:
                    return recover_station_view(reason)
                if correction.get('already_reachable'):
                    return ActionResult(context, Outcome.CONFIRMED, json.dumps({
                        'pickup_target_id': correction['object_id'], 'motion_goal_sent': False}))
            else:
                correction = self._pickup_view_reference() if adjustment is None else dict(adjustment)
                if correction is None:
                    return recover_station_view('no consistent front row in fresh stopped views')
            dx, dy = (float(correction.get('dx_mm', 0.)), float(correction.get('dy_mm', 0.)))
            target_goals = correction.get('target_pickup_goals', ())
            arm_yaw = float(runtime.geometry.values.get('arm_yaw_in_base_rad') or 0.)
            c, s = math.cos(arm_yaw), math.sin(arm_yaw)
            dx, dy = c*dx-s*dy, s*dx+c*dy
            requested = correction.get('requested_forward_mm', dx + 10. if dx > 0. else dx)
            if requested < 0.:
                pickup_depth = None
                pickup_grids = None
            turn = (0. if pickup_depth is not None else
                    max(-.17, min(.17, math.atan2(dy, runtime.geometry.cake_forward_limit()))))
            if turn and abs(turn) < .06:
                turn = math.copysign(.06, turn)
            if turn:
                requested = 0.  # Correct heading while stopped, then reobserve before advancing.
            elif not requested and not target_goals:
                return recover_station_view('no useful pickup correction at this station')
            limit = float(self._param('max_base_adjustment_mm', 100.))
            distance_mm = (-min(max(15., -requested), 45., limit) if requested < 0.
                           else min(max(10. if requested else 0., requested), limit))
            runtime.event('pickup_view_correction', station=station, commanded_forward_mm=distance_mm,
                          commanded_turn_rad=turn, **correction)
            self.selected_scene = None
            self.pickup_views.clear()
            result = self._navigate(station+'__cake_view', context.deadline-time.monotonic(),
                                    forward_m=distance_mm/1000., yaw_adjustment=turn,
                                    pickup_depth=pickup_depth, pickup_grids=pickup_grids,
                                    target_pickup_goals=target_goals)
            if labels is None or result.outcome != Outcome.CONFIRMED:
                return result
            report = json.loads(result.evidence)
            report['pickup_target_id'] = correction.get('object_id')
            return ActionResult(context, result.outcome, json.dumps(report))
        def align_with_new_depth():
            result = align()
            # These are planning refusals before any route is issued. Retain
            # the footprint proof and give the stopped camera one new view.
            if (ordinary_labels and result.outcome == Outcome.UNREACHABLE
                    and result.evidence.startswith('pickup advance lacks visible floor')
                    and time.monotonic() + self.observation_timeout < context.deadline):
                self.serial_runtime.event('pickup_depth_reobserve', station=station,
                                          reason=result.evidence)
                return align()
            return result
        return self._execute(context, 'navigate', align_with_new_depth)

    def align_cake_view(self, station, *, context):
        """Compatibility alias; cake and ordinary blocks share first-row correction."""
        return self.align_pickup_view(station, context=context)

    def set_deadline(self,value):
        super().set_deadline(value)
        self.config['_deadline']=value

    def board_stations(self):
        self._ensure_running()
        if not self.board_candidates:
            return ['Classification_area']
        for name, item in self.board_candidates.items():
            self.serial_runtime.event('board_station_candidate', station=name, pose=item['pose'],
                view_evidence=item['view_evidence'])
        # The normal navigation plan applies the saved-map footprint and reports
        # why a station was rejected, including the candidate for the next try.
        return list(self.board_candidates)

    def read_board_mapping(self, *, run_id, station):
        result=self.serial_runtime.read_board(run_id, station)
        sink=getattr(self,'board_evidence_sink',None)
        if sink is not None:sink(result.evidence)
        return result

    def _ensure_running(self, check_attachment=True):
        RosRobot._ensure_running(self,check_attachment=False)

    def _require_stopped_base(self):
        self._ensure_running()
        deadline = min(self.deadline, time.monotonic()+3.)
        if self.active_context is not None:
            deadline = min(deadline, self.active_context.deadline)
        if not RosNavigationTransport(self._get_navigator()).settle(deadline):
            raise MissionError('base stop and released navigation required before observation or manipulation')
        self._ensure_running()

    def _left_payload_clearance(self, label, *, at_target=False):
        by_label = self._param('left_loaded_clearance_by_label') or {}
        clearance = by_label.get(label) if isinstance(by_label, dict) else None
        # The same verified 65-degree pose is used for every payload.  A
        # label-specific measurement may override it when one exists.
        if clearance is None:
            clearance = self._param('cake_left_carry_clearance')
        runtime = self.serial_runtime
        pose = runtime.config['cake_left_view_pose_mm']
        if not isinstance(clearance, dict) or clearance.get('pose_mm') != pose:
            return clearance
        margin = float(self._param('left_carry_wall_margin_mm', 0.))
        if not math.isfinite(margin) or margin < 0.:
            raise ValueError('invalid left carry wall margin')
        pose_extra = (0. if at_target else max(0., math.dist(runtime.arm_pose, pose)
                                              - runtime.session.correction_tolerance_mm))
        outer = clearance.get('outer_radius_mm')
        lowest = clearance.get('lowest_overhang_mm')
        return dict(clearance, outer_radius_mm=outer + margin + pose_extra if outer else outer,
                    lowest_overhang_mm=lowest - pose_extra if lowest is not None else lowest)

    def _pick(self, target, label):
        self._require_stopped_base()
        eligibility = self._pickup_eligibility(target)
        if not eligibility:
            return ActionResult(self.active_context, Outcome.UNREACHABLE,
                                'ordinary block outside the four verified station cells')
        runtime = self.serial_runtime
        result=runtime.pick(target,label,self.active_context,scene=self.selected_scene,
                            force_rgbd=eligibility == 'measured_reach',
                            defer_left=os.environ.get('SUAT_PARALLEL_ARM') == 'true')
        self.holding=self.serial_runtime.held is not None
        return result

    def _arm_work_for_leg(self, name, context):
        if os.environ.get('SUAT_PARALLEL_ARM') != 'true':
            return None
        runtime = self.serial_runtime
        if runtime.pending_pickup_left is not None:
            if not name.startswith('Collection_') or runtime.held != context.object_id:
                return None
            work = runtime.finish_pickup_left
            kind = 'loaded_left'
        elif self._pending_release_left and name in SORTING:
            work = self.stow_after_placement
            kind = 'released_left'
        elif not self._parallel_a_leg_seen and name.startswith('Classification_area') and self.ready_for_pickup():
            left = runtime.geometry.values.get('cake_pickup_view_left_mm')
            if left is None or runtime.at_pose('pickup_camera_left', left):
                return None
            unfolded = self._param('arm_unfold_pose_mm', (191.74, -.30, 124.09))

            def work(deadline):
                runtime.prepare_empty_observation(unfolded, deadline, left_view=left)
                self._parallel_a_leg_seen = True

            kind = 'departure_left'
        else:
            return None

        def move_in_transit(cancel, deadline):
            runtime.transit_cancel = cancel
            try:
                runtime.event('arm_transit_started', station=name, kind=kind)
                work(deadline)
                runtime.event('arm_transit_finished', station=name, kind=kind, arm_pose_mm=runtime.arm_pose)
            finally:
                runtime.transit_cancel = None

        return move_in_transit

    def _collection_stack_goal(self, name):
        runtime = self.serial_runtime
        zone = name.partition('Collection_')[2]
        if (runtime.stack_clearance is not None and zone in ('B', 'C', 'D')
                and runtime.slots.get(zone, 0) > 0):
            return runtime.stack_clearance.approach_goal(self.points[name],
                                                        runtime.collection_boundaries.get(zone))
        return None

    def navigate(self, name, remaining, context, *, collection_nudge_m=None):
        self.last_confirmed_station = None
        if self.pickup_grid is not None and name in self.pickup_grid.eligible:
            self.pickup_station = name
            self.pickup_grid_rejections.clear()
        runtime = self.serial_runtime
        payload_outer_radius_mm = None
        payload_lowest_overhang_mm = None
        arm_work = self._arm_work_for_leg(name, context) if collection_nudge_m is None else None
        payload_label = runtime.held_label
        fixed_arm_radius = self._fixed_arm_departure_radius_mm if name in SORTING else None
        if fixed_arm_radius is not None:
            payload_outer_radius_mm = fixed_arm_radius
            arm_work = None
        if payload_label:
            pose = runtime.config['cake_left_view_pose_mm']
            if arm_work is None and not runtime.at_pose('hold_view', pose):
                error = payload_label + ' left carry pose not confirmed'
                self.last_navigation_result = {'name': name, 'error': error, 'motion_goal_sent': False}
                runtime.event('left_carry_blocked', object_id=runtime.held, station=name, reason=error)
                sink = getattr(self, 'navigation_evidence_sink', None)
                if sink is not None:
                    sink(self.last_navigation_result)
                return self._execute(context, 'navigate', lambda: ActionResult(context, Outcome.UNREACHABLE, error))
            clearance = self._left_payload_clearance(payload_label, at_target=arm_work is not None)
            # Zero marks an unmeasured payload so planning never selects the empty footprint.
            payload_outer_radius_mm = 0.
            if isinstance(clearance, dict) and clearance.get('pose_mm') == pose:
                payload_outer_radius_mm = clearance.get('outer_radius_mm') or 0.
                payload_lowest_overhang_mm = clearance.get('lowest_overhang_mm')

        def navigate_leg():
            result = self._navigate(name, remaining, payload_outer_radius_mm=payload_outer_radius_mm,
                                    payload_lowest_overhang_mm=payload_lowest_overhang_mm,
                                    collection_nudge_m=collection_nudge_m, arm_work=arm_work,
                                    fixed_arm_transport=fixed_arm_radius is not None,
                                    collection_goal=(self._collection_stack_goal(name)
                                                     if collection_nudge_m is None else None))
            if result.outcome == Outcome.CONFIRMED and fixed_arm_radius is not None:
                self.stow_after_placement(context.deadline)
            if (result.outcome == Outcome.CONFIRMED and arm_work is not None
                    and (runtime.pending_pickup_left is not None or self._pending_release_left)):
                # A zero-distance leg can finish before publishing a translating command.
                self._require_stopped_base()
                arm_work(None, context.deadline)
            return result

        result = self._execute(context, 'navigate', navigate_leg)
        if result.outcome == Outcome.CONFIRMED:
            self.last_confirmed_station = (name, result.context.run_id, result.context.object_id)
        return result

    def adjust_collection(self, zone, distance_mm, context):
        station = 'Collection_' + zone
        runtime = self.serial_runtime
        arrived = (station, context.run_id, context.object_id)
        stack_retreat = runtime.stack_retreat_requested and distance_mm == runtime.collection_nudge_mm
        third_layer_adjustment = (runtime.third_layer_pending
                                  and distance_mm == runtime.collection_nudge_mm)
        distance_limit = runtime.third_layer_nudge_limit_mm() if third_layer_adjustment else 45.
        if stack_retreat:
            distance_limit = runtime.stack_clearance.max_retreat_m * 1000.
        if (self.last_confirmed_station != arrived or runtime.held != context.object_id
                or not 20. <= abs(distance_mm) <= distance_limit):
            return ActionResult(context, Outcome.UNREACHABLE, 'collection correction has no valid stopped arrival')
        self._require_stopped_base()
        initial = self._get_navigator().pose()
        result = self.navigate(station, context.deadline-time.monotonic(), context,
                               collection_nudge_m=distance_mm / 1000.)
        report = self.last_navigation_result or {}
        if result.outcome == Outcome.CONFIRMED:
            runtime.release_observation = None
        elif (result.outcome == Outcome.UNREACHABLE and report.get('motion_goal_sent') is False
                and report.get('output_lease_opened') is False):
            self.last_confirmed_station = arrived
        else:
            runtime.release_observation = None
            actual = report.get('actual_pose')
            if (result.outcome == Outcome.UNREACHABLE and report.get('stationary')
                    and report.get('output_released') and actual is not None
                    and math.dist(initial[:2], actual[:2]) <= max(.06, (abs(distance_mm)+15.)/1000.)
                    and abs(math.remainder(actual[2]-initial[2], math.tau)) <= .07):
                self.last_confirmed_station = arrived
                runtime.event('collection_local_stop_reobserve', zone=zone, pose=actual)
                return ActionResult(context, Outcome.UNREACHABLE,
                                    json.dumps(dict(report, placement_view_valid=True)))
            if stack_retreat and result.outcome == Outcome.UNREACHABLE:
                return ActionResult(context, Outcome.FAILED,
                                    'stack retreat did not finish in a verified stopped placement view')
        return result

    def search_collection_view(self, zone, step, context):
        from suat_mission.navigation.field_alignment import collection_view_headings, wrap_angle

        station = 'Collection_' + zone
        runtime = self.serial_runtime
        max_pivot_translation_m = .03

        def turn():
            arrived = (station, context.run_id, context.object_id)
            if (self.last_confirmed_station != arrived or runtime.held != context.object_id
                    or not runtime.at_pose('hold_view', runtime.config['cake_left_view_pose_mm'])):
                return ActionResult(context, Outcome.FAILED, 'held payload has no verified pivot posture')
            self._require_stopped_base()
            navigator = self._get_navigator()
            pose = navigator.pose()
            odom_pose, _, _, _ = navigator.measured()
            clearance = self._left_payload_clearance(runtime.held_label)
            if not clearance or not clearance.get('outer_radius_mm'):
                return ActionResult(context, Outcome.UNREACHABLE, 'no measured loaded pivot clearance')
            outer = clearance['outer_radius_mm']
            observation = runtime.release_observation
            if step == 0:
                headings = collection_view_headings(self.map_binding.get('field_alignment', {}), zone, pose[2])
                if not headings:
                    return ActionResult(context, Outcome.UNREACHABLE, 'no measured wall headings for this zone')
                self._collection_search_origin = (arrived, pose, headings, odom_pose[:2])
            origin = self._collection_search_origin
            if (origin is None or origin[0] != arrived
                    or math.dist(origin[3], odom_pose[:2]) > max_pivot_translation_m):
                return ActionResult(context, Outcome.UNREACHABLE, 'pivot drifted from the destination stop')
            target_yaw = origin[2][step]
            if abs(wrap_angle(target_yaw - pose[2])) <= .12:
                runtime.collection_view_search = True
                return ActionResult(context, Outcome.CONFIRMED, 'already facing this part of the placement zone')
            if observation is not None and observation[:2] == (zone, context.object_id):
                footprints = runtime.stack_clearance.footprints(observation[2])
                if runtime.stack_clearance.distance(footprints) < navigator.radius_with_payload(outer):
                    return ActionResult(context, Outcome.UNREACHABLE, 'visible block inside loaded pivot clearance')
            runtime.event('collection_search_turn', zone=zone, view_step=step + 1,
                          origin_pose=origin[1], target_yaw_rad=target_yaw)
            result = self._navigate(station, context.deadline-time.monotonic(),
                                    payload_outer_radius_mm=outer,
                                    payload_lowest_overhang_mm=clearance.get('lowest_overhang_mm'),
                                    collection_turn_yaw=target_yaw)
            report = self.last_navigation_result or {}
            if report.get('motion_goal_sent') is False and report.get('output_lease_opened') is False:
                return result
            stop = report.get('actual_pose')
            if not report.get('stationary') or not report.get('output_released') or stop is None:
                return ActionResult(context, Outcome.FAILED, 'pivot did not finish at a verified destination stop')
            # Localization can move the map pose while the wheels pivot in place.
            # Use the independent stopped-odometry evidence for physical translation.
            proof = report.get('stationary_pose_evidence')
            stopped_odom = proof['pose'] if proof is not None else navigator.measured()[0]
            travel = math.dist(origin[3], stopped_odom[:2])
            runtime.event('collection_search_pivot_stop', zone=zone, view_step=step + 1,
                          odom_drift_m=travel, map_shift_m=math.dist(origin[1][:2], stop[:2]))
            if travel > max_pivot_translation_m:
                return ActionResult(context, Outcome.FAILED, 'pivot translated out of the destination stop')
            runtime.release_observation = None
            if (result.outcome == Outcome.UNREACHABLE
                    and report.get('error') in ('navigation deadline reached',
                        'arrival, stationary odometry or output release was not confirmed')
                    and not any(report.get(key) for key in ('stop_error', 'release_error',
                                                            'heartbeat_error', 'arm_transit_error'))):
                runtime.event('collection_search_stopped_view', zone=zone, actual_pose=stop,
                              target_yaw_rad=target_yaw)
                result = ActionResult(context, Outcome.CONFIRMED, 'usable stopped view at measured heading')
            runtime.collection_view_search = result.outcome == Outcome.CONFIRMED
            return result

        return self._execute(context, 'navigate', turn)

    def drop_center(self, zone, label, context):
        return self._execute(context, 'place', lambda: self._drop(zone, label, context, center=True))

    def drop_in_place(self, zone, label, context, *, after_adjustment=False):
        self._can_defer_release_left = False

        def release():
            self._require_stopped_base()
            if self.last_confirmed_station != ('Collection_' + zone, context.run_id, context.object_id):
                return ActionResult(context, Outcome.UNKNOWN, 'current payload has no confirmed destination arrival')
            result = self.serial_runtime.drop_in_place(zone, label, context, after_adjustment=after_adjustment)
            self.holding = self.serial_runtime.held is not None
            return result
        return self._execute(context, 'place', release)

    def _drop(self, zone, label, context, *, center=False):
        self._require_stopped_base()
        arrived = getattr(self, 'last_confirmed_station', None)
        if arrived != ('Collection_' + zone, context.run_id, context.object_id):
            return ActionResult(context, Outcome.UNKNOWN, 'current payload has no confirmed destination arrival')
        config = self.serial_runtime.config
        use_pose = ((zone in 'BCD' and config.get('collection_placement_mode') == 'adaptive')
                    or zone in config.get('fixed_first_releases', {}))
        base_pose = tuple(self._get_navigator().pose()) if use_pose else None
        try:
            result = self.serial_runtime.drop(zone,label,context,center=center,base_pose=base_pose)
            self._can_defer_release_left = result.outcome in (Outcome.CONFIRMED, Outcome.RELEASED_UNCONFIRMED)
            return result
        finally:
            self.holding=self.serial_runtime.held is not None

    def defer_stow_after_placement(self):
        if self.can_depart_with_fixed_arm():
            return True
        if (self._param('collection_stow_while_stopped', False)
                or os.environ.get('SUAT_PARALLEL_ARM') != 'true' or not self._can_defer_release_left
                or not self.ready_for_pickup()):
            return False
        self._pending_release_left = True
        return True

    def can_depart_with_fixed_arm(self):
        return self._fixed_arm_departure_radius_mm is not None and self.ready_for_pickup()

    def retreat_after_placement(self, zone):
        if self._can_defer_release_left:
            return (self._param('collection_reverse_after_release_mm', {}) or {}).get(zone)
        return None

    def _reverse_stow_clearance(self, zone, distance, runtime):
        measured = (self._param('collection_reverse_measured_sweep', {}) or {}).get(zone)
        if not isinstance(measured,dict) or measured.get('source')!='field_measured_full_sweep':
            return None
        start = measured.get('start_xyz_mm')
        end = measured.get('end_xyz_mm')
        station_pose = measured.get('station_pose')
        slots = measured.get('covered_release_slots')
        values = (start,end,station_pose)
        if any(not isinstance(v,(tuple,list)) or len(v)!=3 or any(
                type(x) not in (float,int) or not math.isfinite(x) for x in v) for v in values):
            return None
        retreat,outer = measured.get('minimum_retreat_mm'),measured.get('outer_radius_mm')
        if (type(retreat) not in (float,int) or type(outer) not in (float,int)
                or not 0.<=retreat<distance or not math.isfinite(outer) or outer<=0.
                or not isinstance(slots,(tuple,list)) or runtime.slots.get(zone) not in slots
                or math.dist(runtime.arm_pose,start)>3.
                or math.dist(runtime.config['cake_left_view_pose_mm'],end)>1.):
            return None
        pose = self._get_navigator().pose()
        if (math.dist(pose[:2],station_pose[:2])>.01
                or abs(math.remainder(pose[2]-station_pose[2],math.tau))>.04):
            return None
        return retreat/1000.,outer

    def reverse_after_placement(self, zone, context):
        def reverse():
            self._require_stopped_base()
            station = 'Collection_' + zone
            if (self.last_confirmed_station != (station, context.run_id, context.object_id)
                    or not self.ready_for_pickup()):
                return ActionResult(context, Outcome.UNKNOWN, 'reverse requires the released payload and stopped arrival')
            distance = float(self.retreat_after_placement(zone))
            if not .015 <= distance / 1000. <= .12:
                raise ValueError('collection reverse must fit the verified short reverse corridor')
            mount = float(self._param('collection_reverse_mount_allowance_mm', 60.))
            margin = float(self._param('left_carry_wall_margin_mm', 0.))
            if not math.isfinite(mount + margin) or min(mount, margin) < 0.:
                raise ValueError('invalid extended-arm reverse clearance')
            outer = math.hypot(*self.serial_runtime.arm_pose[:2]) + mount + margin
            runtime = self.serial_runtime
            proof = self._reverse_stow_clearance(zone,distance,runtime)
            stow_after_m = None
            arm_work = None
            if proof is not None:
                stow_after_m,swept_outer = proof
                outer = max(outer,swept_outer+margin)

                def arm_work(cancel, deadline):
                    runtime.transit_cancel = cancel
                    try:
                        self.stow_after_placement(deadline,during_verified_reverse=True)
                    finally:
                        runtime.transit_cancel = None

            self.last_confirmed_station = None
            result = self._navigate(station, context.deadline-time.monotonic(),
                                    collection_nudge_m=-distance / 1000.,
                                    payload_outer_radius_mm=outer,release_reverse=True,
                                    reverse_stow_after_m=stow_after_m,arm_work=arm_work)
            report = self.last_navigation_result or {}
            if (result.outcome == Outcome.UNREACHABLE and report.get('motion_goal_sent') is False
                    and report.get('output_lease_opened') is False):
                self._require_stopped_base()
                self._fixed_arm_departure_radius_mm = outer
            return result
        return self._execute(context, 'navigate', reverse)

    def stow_after_placement(self, deadline, *, during_verified_reverse=False):
        runtime = self.serial_runtime
        if runtime.last_release_label:
            pose = runtime.config['cake_left_view_pose_mm']
            if not runtime.at_pose('released_left', pose):
                if not during_verified_reverse and self._param('collection_stow_while_stopped', False):
                    self._require_stopped_base()
                runtime.move('released_left', pose, deadline)
            self._pending_release_left = False
            self._fixed_arm_departure_radius_mm = None
            return
        if runtime.geometry.values.get('cake_pickup_view_left_mm') is not None:
            runtime.park_left(deadline)
        else:
            runtime.move('empty_travel', runtime.geometry.values['empty_travel_pose_mm'], deadline)

    def prepare_next_pickup_route(self, station, deadline):
        if not self.holding:
            self._preview_arm_motion_route(station, None, deadline, pickup_station=True)

    def prepare_delivery_route(self, zone, label, deadline):
        if os.environ.get('SUAT_FAST_HANDOFF') == 'true':
            from suat_mission.navigation.navigation_gate import blocked_footprint_cell

            clearance = self._left_payload_clearance(label, at_target=True)
            if isinstance(clearance, dict) and clearance.get('outer_radius_mm'):
                navigator = self._get_navigator()
                radius = navigator.radius_with_payload(clearance['outer_radius_mm'])
                try:
                    pose = navigator.pose()
                    blocked = blocked_footprint_cell(navigator.grid(include_keepout=False),*pose[:2],radius)
                except (ValueError,rospy.ROSException,tf2_ros.TransformException) as exc:
                    self.serial_runtime.event('pickup_loaded_departure_preview_unavailable',zone=zone,reason=str(exc))
                else:
                    if blocked:
                        self.serial_runtime.event('pickup_loaded_departure_blocked',zone=zone,pose=pose,
                                                  radius_m=radius,cell=blocked)
                        return False
            self._preview_arm_motion_route('Collection_'+zone, label, deadline, pickup_station=False)

    def _preview_arm_motion_route(self, station, label, deadline, *, pickup_station):
        outer = lowest = None
        if label:
            clearance = self._left_payload_clearance(label, at_target=True)
            if (not isinstance(clearance, dict)
                    or clearance.get('pose_mm') != self.serial_runtime.config['cake_left_view_pose_mm']
                    or not clearance.get('outer_radius_mm')):
                return
            outer = clearance['outer_radius_mm']
            lowest = clearance.get('lowest_overhang_mm')
        goal = self._collection_stack_goal(station) or self.points[station]
        self._get_navigator().prepare_route(goal, deadline,
                                          pickup_station=pickup_station,
                                          payload_outer_radius_mm=outer,
                                          payload_lowest_overhang_mm=lowest)

    def wait_for_navigation_replan(self, deadline):
        """Replan from the next fresh pose after a completed stop/release."""
        report = self.last_navigation_result or {}
        if not (report.get('stationary') and report.get('output_released')):
            return False
        return self._get_navigator().wait_for_transport_replan(report, deadline)

    def can_read_board_at_stopped_pose(self):
        report = self.last_navigation_result or {}
        return (report.get('stationary') and report.get('output_released')
                and report.get('final_error_m', math.inf) <= .04
                and report.get('final_yaw_error_rad', math.inf) <= .12)

    def can_observe_pickup_at_stopped_pose(self, station):
        report = self.last_navigation_result or {}
        pose = report.get('actual_pose')
        if station not in SORTING or pose is None or len(pose) != 3 or not all(map(math.isfinite, pose)):
            return False
        target = report.get('target', {})
        if report.get('name', target.get('name')) != station:
            return False
        goal = report.get('goal', target.get('pose', ()))
        if len(goal) != 3 or math.dist(pose[:2], goal[:2]) > PICKUP_OBSERVATION_TOLERANCE_M:
            return False
        # The stopped frame and reach checks decide whether a pickup is possible.
        return (pickup_observation_ready(report, allow_clearance_stop=True)
                or (report.get('first_failure_stage') == 'planning'
                    and report.get('motion_goal_sent') is False
                    and report.get('output_lease_opened') is False))

    def wait_for_transport_replan(self, object_id, deadline):
        self._require_stopped_base()
        runtime = self.serial_runtime
        if runtime.held != object_id:
            raise MissionError('transport recovery lost the held object identity')
        report = self.last_navigation_result or {}
        rejected = report.get('rejected_plan') or {}
        if report.get('motion_goal_sent') is False and rejected.get('start_blocking_cell'):
            navigator = self._get_navigator()
            origin = rejected['start_pose']
            runtime.event('transport_wait_clear_start', object_id=object_id,
                          cell=rejected['start_blocking_cell'], pose=origin)
            # A fixed-map obstruction cannot change between identical plans.
            while time.monotonic() + navigator.executor_stop_budget() < deadline:
                self._ensure_running()
                pose = navigator.last_pose()
                if pose is not None and math.dist(pose[:2],origin[:2]) >= .02:
                    return True
                time.sleep(.25)
            return False
        return self.wait_for_navigation_replan(deadline)

    def ready_for_pickup(self):
        runtime = self.serial_runtime
        return runtime.held is None and runtime.session is not None and not runtime.session.pump_may_be_on

    def _before_navigation(self, name):
        runtime = self.serial_runtime
        if self._pickup_prepared and runtime.held is None and not runtime.last_release_label:
            left = runtime.geometry.values.get('cake_pickup_view_left_mm')
            # A cake-view correction continues the same stopped observation.
            # Keep the camera-clear left pose instead of recentering and then
            # swinging left again for the next RGB-D frame.
            if name.endswith('__cake_view') and left is not None:
                if not runtime.at_pose('placement_camera_left', left):
                    self._require_stopped_base()
                    runtime.park_left(min(self.active_context.deadline, self.deadline))
                runtime.event('navigate', station=name, arm_pose='cake_camera_left')
                return
            travel = left if left is not None else runtime.geometry.values['empty_travel_pose_mm']
            if not runtime.at_pose('empty_travel', travel):
                self._require_stopped_base()
                deadline = min(self.active_context.deadline,self.deadline)
                if left is not None:
                    runtime.park_left(deadline)
                else:
                    runtime.move('empty_travel',travel,deadline)
        runtime.event('navigate',station=name)

    def delivery_cost(self, target, zone):
        x,y,_=self._get_navigator().pose();gx,gy,_=self.points['Collection_'+zone]
        return math.hypot(gx-x,gy-y)

    def pickup_station_costs(self, stations, zones, inventories):
        try:
            current = self._get_navigator().pose()
        except (ValueError, rospy.ROSException, tf2_ros.TransformException):
            return {}
        estimates = {}
        for station in stations:
            point = self.points[station]
            inventory = inventories[station]
            labels = ((inventory[0] | inventory[1]) & zones.keys()) if inventory else ()
            destinations = (self.points['Collection_'+zones[label]] for label in (labels or zones))
            estimates[station] = (math.dist(current[:2], point[:2])
                                  + min(math.dist(point[:2], goal[:2]) for goal in destinations))
        return estimates

    def remaining_pickup_labels(self, labels, unavailable):
        from suat_mission.manipulation.pickup_geometry import GeometryUnavailable
        runtime = self.serial_runtime
        views = runtime.hold_scenes
        if not views or time.monotonic()-views[-1].observed_at > 1.:
            return None
        reachable, adjustable = set(), set()
        for target in views[-1].detections:
            if (target.label not in labels or target.object_id in unavailable or target.occluded_by
                    or target.graspable is not True):
                continue
            eligibility = self._pickup_eligibility(target)
            if not eligibility:
                continue
            try:
                # Station ordering is advisory. Only the subsequent stopped
                # observation and controller queries authorize the grasp.
                projection = runtime.geometry.grasp_projection(
                    target, force_rgbd=eligibility == 'measured_reach')
                dx, dy = runtime.geometry.base_adjustment(
                    target, projection=projection,
                    nominal_limit=runtime.geometry.ordinary_reach_from_controller)
                if dx > 1. and abs(dy) <= 1.:
                    adjustable.add(target.label)
                elif math.hypot(dx, dy) <= 1.:
                    point = runtime.geometry.contact_target(target, projection=projection)
                    runtime.geometry.check_pose(point, pickup_label=target.label)
                    reachable.add(target.label)
            except GeometryUnavailable:
                continue
        if reachable or adjustable:
            return reachable, adjustable
        # Two distinct frames must show the lifted block's original top has
        # cleared before treating the remaining field of view as depleted.
        if (len(views) == 2 and views[0].source_stamp < views[1].source_stamp
                and all((s.manipulation.get('pickup_change') or {}).get('state') == 'vacated'
                        for s in views)):
            return reachable, adjustable
        return None

    def stop_motion(self):
        try:
            RosRobot.stop_motion(self)
        finally:
            runtime=getattr(self,'serial_runtime',None)
            if runtime is not None and runtime.session is not None:
                runtime.session.stop(time.monotonic()+3.)

    def close(self):
        status=self.serial_runtime.close()
        self.recovery_required=bool(self.serial_runtime.held is not None
                                    or status.get('pump_may_be_on') or status.get('ownership_retained'))
        if not self.recovery_required:
            RosRobot.close(self)
        return status


class Node:
    def __init__(self):
        self.robot = None
        self.thread = None
        self.lock = threading.RLock()
        self.gate = RunGate()
        self.preparing = self.prepared = False
        self.config = {}
        self.recorder = None
        self.record_subs = []
        self.error = None
        self.scope = None
        self.preparation_id = None
        self.stop_requested_at = None
        self.state_pub = rospy.Publisher('/suat/mission/state', String, queue_size=1, latch=True)
        self.report_pub = rospy.Publisher('/suat/mission/report', String, queue_size=1, latch=True)
        self.start_sub = rospy.Subscriber('/suat/mission/command', String, self.command, queue_size=1)
        self.stop_sub = rospy.Subscriber('/suat/mission/stop', Bool, self.stop, queue_size=1)
        rospy.on_shutdown(self.shutdown)
        from std_srvs.srv import Trigger
        self.recovery_service=rospy.Service('~release_for_recovery',Trigger,self.release_for_recovery)
        rospy.loginfo('Prepare once, then start the scoped autonomous run with one Enter.')
        self.publish_state()
        self.state_timer=rospy.Timer(rospy.Duration(1.),lambda event:self.publish_state())

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(dict(
            state=self.gate.state, run_id=self.gate.run_id, worker_id=self.gate.active,
            prepared=self.prepared, preparing=self.preparing, scope=self.scope, error=self.error,
            preparation_id=self.preparation_id,
            recovery_required=bool(getattr(self.robot,'recovery_required',False)),
            execution_backend=self.config.get('execution_backend'),
            workspace_root=str(Path(__file__).resolve().parents[5]),
            pickup_geometry_file=rospy.get_param('~pickup_geometry_file',''),
            core_delivery_id=self.config.get('core_delivery_id',rospy.get_param('~core_delivery_id','')),
            phase=(getattr(getattr(self.robot,'serial_runtime',None),'events',[]) or [{}])[-1].get('phase'),
            deadline=None if self.gate.manual_stop else self.gate.deadline,
            manual_stop=self.gate.manual_stop, budget_anchor_monotonic=self.gate.budget_anchor,
            run_directory=str(self.recorder.path) if self.recorder else None))))

    def record(self, kind, details=None):
        try:
            if self.recorder and not self.recorder.finished:
                self.recorder.event(kind, details)
        except Exception as exc:
            self.record_failed(exc)
            raise MissionError('automatic recording failed: ' + str(exc)) from exc

    def record_failed(self, exc):
        with self.lock:
            self.error = 'automatic recording failed: ' + str(exc)
            self.prepared = False
            self.gate.stop()
            robot = self.robot
        rospy.logerr('%s', self.error)
        if robot and not self.preparing:
            robot.stop_motion()
        self.publish_state()

    def _record_topics(self):
        """Use the same concrete message class as each in-process subscriber.

        rospy shares a subscriber implementation per resolved topic. AnyMsg here
        can make a String callback receive AnyMsg and lose navigation feedback.
        """
        limit = float(self.config.get('record_max_hz', 10.0))
        size_limit = self.config.get('record_max_bytes', 1048576)
        if (not math.isfinite(limit) or limit <= 0 or type(size_limit) is not int or size_limit <= 0):
            raise ValueError('invalid recording rate or message byte limit')
        last = {}
        record = self.recorder
        def receive(msg, topic):
            try:
                if record is not self.recorder or record.finished:
                    return
                now = time.monotonic()
                if now - last.get(topic, -float('inf')) < 1.0 / limit:
                    return
                last[topic] = now
                stream=io.BytesIO()
                msg.serialize(stream)
                wire=stream.getvalue()
                if len(wire) > size_limit:
                    record.event('record_message_omitted', {'topic': topic, 'bytes': len(wire),
                                                            'reason': 'configured byte limit'})
                    return
                header = getattr(msg, '_connection_header', {}) or {}
                record.topic(topic, {'type': getattr(msg,'_type',header.get('type')),
                                     'base64': base64.b64encode(wire).decode('ascii')})
            except Exception as exc:
                if record.finished or record is not self.recorder:
                    return
                self.record_failed(exc)
        types={name:String for name in (
            '/suat/mission/command','/suat/mission/state','/suat/mission/report',
            '/suat/perception/instances','/suat/perception/grasp_instances',
            '/suat/perception/grasp_status','/suat/manipulation/active',
            '/suat/navigation/state','/suat/placement/request','/suat/placement/result')}
        types.update({'/suat/mission/stop':Bool,'/move_base/result':MoveBaseActionResult,
                      '/cmd_vel':Twist,'/objects':Detection2DArray,
                      '/suat/navigation/raw_cmd_vel':Twist,'/suat/navigation/smoothed_cmd_vel':Twist})
        types[rospy.resolve_name(self.config.get('instances_topic','/suat/perception/instances'))]=String
        for key in ('arm_arrived_topic','object_attached_topic'):
            if self.config.get(key):types[rospy.resolve_name(self.config[key])]=Bool
        for topic in record.topics:
            message_type=types.get(rospy.resolve_name(topic))
            if message_type is None:
                record.event('record_topic_omitted',{'topic':topic,'reason':'message type not registered'})
                rospy.logwarn('Recorder skipped %s: message type not registered',topic)
                continue
            self.record_subs.append(rospy.Subscriber(topic,message_type,receive,topic,queue_size=10))

    def _close_record_topics(self):
        for sub in self.record_subs:
            sub.unregister()
        self.record_subs = []

    def _make_recorder(self):
        root=Path(__file__).resolve().parents[5]
        config=self.config;selected=scope_from_config(config)
        source=Path(__file__).resolve().parents[1]
        paths=[Path(__file__).resolve(),source/'automation/mission.py',source/'automation/serial_mission.py',
               source/'manipulation/arm_session.py', source/'vision/mission_scene_node.py',
               source/'vision/experimental_vision.py',source/'navigation/navigation_ros.py']
        metadata={name:config.get(name) for name in ('operator','layout_id','calibration_id','execution_backend')}
        metadata.update(entrypoint=str(Path(__file__).resolve()),speed_profile=config['navigation_speed'],
            code_files={str(p):file_identity(p) for p in paths},
            config=dict(config),map_identity=map_identity(self.map_binding),
            resource_files={name:file_identity(config.get(name)) for name in
                ('source_config_file','pickup_geometry_file','recorded_route_file','board_geometry_file',
                 'board_reference_geometry_file','board_station_records_file')},
            robot_wall_time_raw=rospy.Time.now().to_sec(),
            recording_message_policy='typed_ros_messages_fix03',
            recording_policy='selected topic samples and source paths; no digest computation')
        topics=['/suat/mission/command','/suat/mission/stop',
                config.get('instances_topic','/suat/perception/instances'),'/suat/perception/grasp_status',
                '/suat/manipulation/active','/suat/navigation/state','/move_base/result','/cmd_vel',
                '/suat/navigation/raw_cmd_vel','/suat/navigation/smoothed_cmd_vel']
        self.recorder=RunRecorder(config.get('run_root',str(root/'reports/runs')),
            self.gate.run_id,selected.name,config.get('record_topics',topics),metadata)
        self._record_topics()

    def prepare(self, scope, entered_at=None):
        robot = None
        try:
            config = dict(rospy.get_param('~', {}))
            config.setdefault('navigation_speed', 'fast')
            if scope is not None:
                config['mission_scope'] = scope
            if config.get('execution_backend')=='serial_rgbd':
                from suat_mission.automation.serial_mission import resolve_serial_config
                config=resolve_serial_config(config,Path(__file__).resolve().parents[5])
            selected = scope_from_config(config)
            self.map_binding = load_binding(Path(__file__).resolve().parents[5])
            diagnostics = inspect_config(config, binding=self.map_binding)
            if not diagnostics['configuration_complete']:
                raise ValueError(json.dumps(diagnostics['issues'], ensure_ascii=False))
            self.config, self.scope = config, selected.name
            self.gate.prepare(new_run=True, deadline_seconds=config.get('mission_timeout', 600.0),
                              startup_delay=config.get('startup_delay', 0.0),
                              stop_margin=config.get('stop_margin', 0.0),
                              clock_already_running=config.get('judge_clock_already_running', False),
                              entered_at=entered_at, manual_stop=config.get('manual_stop', False))
            self._make_recorder()
            config['run_directory']=str(self.recorder.path)
            robot_type=SerialRosRobot if config.get('execution_backend')=='serial_rgbd' else RosRobot
            robot = robot_type(permitted=lambda: self.gate.permitted(robot.run_token), config=config)
            robot.run_token = None
            robot.arm_write_if_running = lambda write: self.gate.write_if_running(robot.run_token, write)
            robot.board_evidence_sink = lambda decision: self.record('board_decision', decision)
            robot.navigation_evidence_sink = lambda result: self.record('navigation', result)
            robot.preparation_permitted = lambda: self.preparing and self.gate.state == 'idle' and not self.error
            with self.lock:
                self.robot = robot
            robot.preflight(preparing=True)
            if not robot.preparation_permitted():
                raise MissionError('preparation was stopped')
            robot.prepare_navigation()
            with self.lock:
                if self.gate.state != 'idle' or self.error:
                    raise MissionError('preparation was stopped')
                self.record('ready', {'scope': self.scope})
                self.prepared = True
        except Exception as exc:
            with self.lock:
                self.error = 'preparation failed: ' + str(exc)
                self.prepared = False
                self.gate.stop()
            rospy.logerr('%s', self.error)
            self._close_robot(robot)
            self._close_record_topics()
            if self.recorder and not self.recorder.finished:
                self._finish_record({'run_id': self.gate.run_id, 'status': 'preparation_failed',
                                     'error': self.error}, {})
        finally:
            with self.lock:
                self.preparing = False
                self.publish_state()

    def _close_robot(self, robot):
        if robot is None:
            return
        try:
            robot.close()
        except Exception as exc:
            robot.recovery_required = True
            self.error = (self.error + '; ' if self.error else '') + 'arm cleanup failed: ' + str(exc)
            rospy.logerr('%s', self.error)
        self.robot = robot if getattr(robot, 'recovery_required', False) else None

    def command(self, msg):
        try:
            request = json.loads(msg.data) if msg.data.strip().startswith('{') else {'command': msg.data.strip().lower()}
            value = request['command']
        except (TypeError, ValueError, KeyError):
            rospy.logwarn('Invalid mission command')
            return
        if value in ('prepare', 'start') and (getattr(msg, '_connection_header', {}) or {}).get('latching') == '1':
            rospy.logwarn('Latched start refused; send a fresh explicit start command')
            return
        if value == 'stop':
            self.stop(Bool(data=True))
            return
        if value == 'reset':
            with self.lock:
                try:
                    if self.thread and self.thread.is_alive():
                        raise ValueError('worker is still active')
                    if self.preparing:
                        raise ValueError('preparation is still active')
                    if getattr(self.robot,'recovery_required',False):
                        raise ValueError('possible payload retained; use explicit release_for_recovery after supporting it')
                    if self.prepared:
                        self._close_record_topics()
                        self.prepared = False
                        self._close_robot(self.robot)
                        self._finish_record({'run_id': self.gate.run_id, 'status': 'cancelled_before_start',
                                             'error': 'reset before start'}, {})
                        if self.robot is not None:
                            self.gate.stop()
                            raise ValueError('serial ownership is retained for recovery')
                    self.gate.reset()
                    self.error = None
                    self.publish_state()
                except ValueError as exc:
                    rospy.logwarn('Reset refused: %s', exc)
            return
        if value == 'prepare':
            with self.lock:
                if (self.preparing or self.prepared or self.robot is not None or self.gate.active is not None
                        or self.gate.state != 'idle' or (self.thread and self.thread.is_alive())):
                    rospy.logwarn('Preparation refused: reset after the previous run first')
                    return
                self.error = None
                self.recorder = None
                self.stop_requested_at = None
                self.preparing = True
                self.preparation_id = request.get('request_id') or uuid.uuid4().hex
                self.thread = threading.Thread(target=self.prepare,
                    args=(request.get('scope'), request.get('entered_at_monotonic')), daemon=True)
                try:
                    self.thread.start()
                except Exception as exc:
                    self.preparing = False
                    self.gate.stop()
                    self.error = 'could not start preparation worker: ' + str(exc)
                self.publish_state()
            return
        if value != 'start':
            rospy.logwarn('Ignoring unknown task command: %s', value)
            return
        with self.lock:
            if not self.prepared or self.preparing or self.gate.active is not None:
                rospy.logwarn('Start refused: a completed preparation is required')
                return
            if request.get('run_id', self.gate.run_id) != self.gate.run_id:
                rospy.logwarn('Start refused: prepared run ID mismatch')
                return
            token = None
            recorded = False
            try:
                token = self.gate.start()
                manual_stop = self.gate.manual_stop
                self.recorder.start(self.gate.started_at, None if manual_stop else self.gate.deadline,
                                    {'manual_stop': manual_stop,
                                     'competition_limit_s': None if manual_stop else self.gate.deadline_seconds,
                                     'startup_delay_s': self.gate.startup_delay,
                                     'stop_margin_s': self.gate.stop_margin,
                                     'judge_clock_already_running': self.gate.clock_already_running,
                                     'budget_anchor_monotonic': self.gate.budget_anchor})
                recorded = True
                self.prepared = False
                self.robot.run_token = token
                self.thread = threading.Thread(target=self.run, args=(token,), daemon=True)
                self.thread.start()
            except Exception as exc:
                self.prepared = False
                self.gate.stop()
                if token is not None:
                    self.gate.finish(token)
                self.error = 'start failed: ' + str(exc)
                if self.robot is not None:
                    self.robot.run_token = None
                self._close_record_topics()
                self._close_robot(self.robot)
                status = 'start_refused' if token is None else (
                    'startup_failed_before_execution' if recorded else 'recording_failed_before_execution')
                report = {'run_id': self.gate.run_id, 'status': status, 'error': self.error}
                self._finish_record(report, {})
                self.report_pub.publish(String(data=json.dumps(report)))
                self.publish_state()
                rospy.logwarn('Start refused: %s', exc)
                return
            self.publish_state()

    def _finish_record(self, report, final_state):
        try:
            return self.recorder.finish(report, final_state)
        except Exception as exc:
            self.error = 'automatic result recording failed: ' + str(exc)
            rospy.logerr('%s', self.error)
            report['recording_error'] = self.error
            return None

    def run(self, token):
        robot = self.robot
        report = {'run_id': self.gate.run_id, 'status': 'aborted', 'error': 'worker did not finish'}
        final_state = {}
        try:
            robot.set_deadline(self.gate.deadline)
            robot.preflight()
            config = self.config
            cfg = MissionConfig(zones=config.get('board_slots', ['B', 'C', 'D']),
                                sorting_points=config.get('sorting_points', ['Sorting_W']),
                                cake_sorting_points=config.get(
                                    'cake_sorting_points', config.get('sorting_points', ['Sorting_W'])),
                                board_fallback_zone=config.get('board_fallback_zone', 'D'),
                                max_board_read_cycles=int(config.get('max_board_read_cycles', 2)),
                                mission_scope=self.scope,
                                max_base_alignments=int(config.get('max_base_alignments', 0))
                                if config.get('cake_grid_pitch_mm') else 0,
                                board_votes=int(config.get('board_votes', 3)),
                                board_threshold=float(config.get('board_min_confidence', .6)),
                                board_axis=config.get('board_axis', 'x'), board_reverse=config.get('board_reverse', False),
                                target_threshold=float(config.get('target_min_confidence', .6)),
                                target_thresholds=config.get('target_thresholds', {}),
                                target_roi=config.get('target_roi') or None, each_count=int(config.get('each_count', 3)),
                                action_timeout=float(config.get('action_timeout', 60)),
                                navigation_timeout=float(config.get('navigation_timeout', 60)),
                                observation_max_age=float(config.get('observation_max_age', 2)),
                                deadline_seconds=self.gate.deadline_seconds,
                                max_pick_retries=int(config.get('max_pick_retries',1)),
                                finish_margin_seconds=0., # RunGate already reserves stop_margin.
                                initial_cycle_budget_seconds=float(config.get('initial_cycle_budget_seconds',120.)),
                                 allow_cake_degradation=bool(config.get('allow_cake_degradation',False)),
                                 max_cake_search_cycles=int(config.get('max_cake_search_cycles',2)))
            report = asdict(Mission(robot, cfg, run_id=self.gate.run_id, started_at=self.gate.started_at,
                                    deadline=self.gate.deadline,
                                    event_sink=lambda text: self.record('mission', {'message': text})).run())
        except Exception as exc:
            self.gate.stop()
            rospy.logerr('Mission preflight failed: %s', exc)
            report['error'] = str(exc)
        finally:
            try:
                if robot is not None:
                    try:
                        try:
                            self.record('stop_command_requested')
                        finally:
                            robot.stop_motion()
                        final_state['stop_command_returned_at'] = time.monotonic()
                        final_state['attached_feedback'] = dict(zip(('value', 'sequence', 'observed_at'),
                                                                    robot.feedback['attached']))
                        runtime=getattr(robot,'serial_runtime',None)
                        if runtime is not None:
                            final_state['serial_manipulation']={'held_or_possible_id':runtime.held,
                                'last_measured_arm_pose_mm':runtime.arm_pose,
                                'pump_may_be_on':bool(runtime.session and runtime.session.pump_may_be_on)}
                    finally:
                        robot.run_token = None
                        self._close_robot(robot)
            except Exception as exc:
                report['stop_or_recording_error'] = str(exc)
                self.error = str(exc)
            finally:
                try:
                    self._close_record_topics()
                    final_state['stop_requested_at'] = self.stop_requested_at
                    self._finish_record(report, final_state)
                    report['run_directory'] = str(self.recorder.path)
                    if self.error:
                        report['recording_or_stop_error'] = self.error
                    self.report_pub.publish(String(data=json.dumps(report)))
                    rospy.logwarn('Mission %s; delivered=%s; error=%s',
                                  report['status'], report.get('delivered'), report.get('error'))
                finally:
                    with self.lock:
                        self.gate.finish(token)
                        self.publish_state()

    def stop(self, msg):
        if msg.data:
            with self.lock:
                self.gate.stop()
                self.prepared = False
                self.stop_requested_at = time.monotonic()
                robot = self.robot
                if self.preparing:
                    # Only the Prepare worker owns that lifecycle and can close
                    # a port while its initialization is unwinding.
                    if robot is not None:
                        robot.stop_event.set()
                    self.publish_state()
                    return
                worker_active = self.gate.active is not None
                if not worker_active:
                    self._close_robot(robot)
                    if self.recorder and not self.recorder.finished:
                        self._close_record_topics()
                        report = {'run_id': self.gate.run_id, 'status': 'cancelled_before_start',
                                  'error': 'stop before start'}
                        self._finish_record(report, {'stop_requested_at': self.stop_requested_at})
                        self.report_pub.publish(String(data=json.dumps(report)))
                    self.publish_state()
                    return
            if self.recorder and not self.recorder.finished:
                try:
                    if self.gate.started_at is not None:
                        self.recorder.intervention('operator_stop')
                    else:
                        self.record('stop_before_start')
                except Exception as exc:
                    rospy.logerr('Stop recording failed: %s', exc)
            if robot:
                try:
                    robot.stop_motion()
                except Exception as exc:
                    self.error = 'stop request failed: ' + str(exc)
                    rospy.logerr('%s', self.error)
            self.publish_state()

    def release_for_recovery(self, request):
        """Explicit operator recovery after an aborted possible-held state, never a mission step."""
        from std_srvs.srv import TriggerResponse
        with self.lock:
            if self.gate.active is not None or self.preparing or self.prepared:
                return TriggerResponse(False,'mission worker is still active')
            robot=self.robot
            if not getattr(robot,'recovery_required',False):
                return TriggerResponse(False,'no retained serial session needs release')
            try:
                runtime=getattr(robot,'serial_runtime',None)
                if runtime is not None:
                    if runtime.session is not None and runtime.session.pump_may_be_on:
                        runtime.session.pump(False,deadline=time.monotonic()+8.,recovery=True)
                    runtime.held=None
                self._close_robot(robot)
                if self.robot is not None:
                    return TriggerResponse(False,'serial ownership remains retained')
                self.publish_state()
                return TriggerResponse(True,'pump off; retained session closed; reset before preparation')
            except Exception as exc:
                return TriggerResponse(False,str(exc))

    def shutdown(self):
        self.stop(Bool(data=True))
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(5.0)


if __name__ == '__main__':
    rospy.init_node('suat_mission')
    Node()
    rospy.spin()
