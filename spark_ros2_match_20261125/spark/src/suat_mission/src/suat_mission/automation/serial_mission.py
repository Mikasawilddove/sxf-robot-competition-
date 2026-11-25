"""Measured serial manipulation connected to the competition scene stream."""
import json
import math
from collections import deque
from dataclasses import asdict, replace
from pathlib import Path
import time

from suat_mission.contracts import ActionResult, Outcome
from suat_mission.manipulation.arm_path import FEED_FAST
from suat_mission.manipulation.arm_recovery import ArmTargetMissed, pose_tolerance_mm
from suat_mission.manipulation.pickup_geometry import ORDINARY_BLOCKS, PickupGeometry, GeometryUnavailable
from suat_mission.manipulation.placement_modes import (
    Limits, NoSite, Payload, Top, flat, inside, overlap_area, square, stack, stack_on,
)
from suat_mission.navigation.map_identity import validate_map_identity
from suat_mission.navigation.navigation_map import load_binding
from suat_mission.navigation.board_stations import board_station_candidates
from suat_mission.navigation.stations import mission_stations


def resource(root, value):
    path = Path(value).expanduser()
    return path if path.is_absolute() else Path(root)/path


def resolve_serial_config(config, root):
    """Resolve recorded resources; do not manufacture missing B/C/D stations."""
    result = dict(config)
    geometry_path = resource(root, result['pickup_geometry_file'])
    geometry = PickupGeometry.load(geometry_path)
    result['pickup_geometry_file'] = str(geometry_path)
    result['calibration_id'] = geometry.calibration_id
    filename = resource(root, result.get('recorded_route_file', 'data/navigation/recorded_stations_20261115.json'))
    route = json.loads(filename.read_text(encoding='utf-8'))
    binding=load_binding(root)
    validate_map_identity(route,binding)
    result['recorded_route_file']=str(filename)
    result['waypoint_map_identity']=route['map_identity']
    stations = mission_stations(root, result, binding)
    points = {name: entry['pose'] for name, entry in stations.items()}
    first_release_file = result.get('fixed_first_release_file')
    if first_release_file:
        first_release = json.loads(resource(root, first_release_file).read_text(encoding='utf-8'))
        try:
            validate_map_identity(first_release, binding)
        except ValueError:
            result['fixed_first_releases'] = {}
        else:
            result['fixed_first_releases'] = {
                zone: plan for zone, plan in first_release['zones'].items()
                if plan['goal_map'] == points.get('Collection_'+zone)}
    if result.get('pickup_stations_file'):
        result['pickup_stations_file'] = str(resource(root,result['pickup_stations_file']))
    result['waypoints'] = points
    if result.get('board_station_records_file'):
        station_file = resource(root, result['board_station_records_file'])
        records = json.loads(station_file.read_text(encoding='utf-8'))
        result['board_station_records_file'] = str(station_file)
        result['board_station_candidates'] = board_station_candidates(
            points['Classification_area'], binding, records,
            forward_4cm=True)[:1]
    board = resource(root, result.get('board_geometry_file',
        'data/calibration/board_view_candidates/classification_arrival_20261115_03_v1.json'))
    current_board=resource(root,'data/calibration/field_20261117/board_view_classification_arrival_20261117_v1.json')
    if result.get('use_latest_board_geometry',True) and current_board.exists():
        reference_data = json.loads(board.read_text(encoding='utf-8'))
        validate_map_identity(reference_data,binding)
        result['board_reference_geometry_file'] = str(board)
        board=current_board
    result['board_geometry_file'] = str(board)
    board_data = json.loads(board.read_text(encoding='utf-8'))
    validate_map_identity(board_data,binding)
    result.update(board_slots=board_data['zones'], board_corners=board_data['corners'],
                  board_slots_confirmed=board_data.get('direction_confirmed') is True)
    return result


class SerialMissionRuntime:
    def __init__(self, root, config, next_scene, ensure_running):
        self.root, self.config = Path(root), config
        self.confirm_frames = config.get('manipulation_confirm_frames', 2)
        if type(self.confirm_frames) is not int or self.confirm_frames < 1:
            raise ValueError('manipulation_confirm_frames must be a positive integer')
        self.geometry = PickupGeometry.load(config['pickup_geometry_file'])
        if config.get('rgbd_on_planar_disagreement') is True:
            self.geometry.values['rgbd_on_planar_disagreement'] = True
        self.next_scene, self.ensure = next_scene, ensure_running
        self.run = Path(config['run_directory'])/'manipulation'
        self.run.mkdir(parents=True,exist_ok=True)
        self.session = None
        self.version = 0
        self.held = None
        self.held_label = ''
        self.last_release_label = ''
        self.travel_at_left = False
        self.selected_target = None
        self.pickup_reference = None
        self.pickup_contact_retry = None
        self.hold_scenes = deque(maxlen=2)
        self.arm_pose = None
        self.slots = {}
        self.events = []
        self.active_pub = None
        self.observed_after = 0.
        self.scene_id = None
        self.last_scene = None
        self.bootstrapped=False
        self.transit_cancel = None
        self.pending_pickup_left = None
        self.zone=None
        self.grasp_camera_offset = (0., 0., 0.)
        self.payload_cup_from_center_mm = (0., 0.)
        self.placement_history = {zone: [] for zone in 'BCD'}
        self.pending_collection_release = None
        self.collection_lift_staging = None
        self.collection_transfer_path = None
        self.release_observation = None
        self.release_payload_id = None
        self.release_ik_cache = {}
        self.third_layer_pending = False
        self.missed_release_xy = []
        self.collection_nudge_mm = None
        self.collection_nudge_offered = False
        self.collection_boundaries = {}
        self.stack_clearance = None
        self.stack_retreat_requested = False
        self.collection_view_search = False

    def event(self, phase, **values):
        event = dict(phase=phase, at=time.monotonic(), **values)
        self.events.append(event)
        with (self.run/'events.jsonl').open('a',encoding='utf-8') as output:
            output.write(json.dumps(event,ensure_ascii=False,separators=(',',':'))+'\n')

    def active(self, phase, target=None):
        import rospy
        from std_msgs.msg import String
        if self.active_pub is None:
            self.active_pub=rospy.Publisher('/suat/manipulation/active',String,queue_size=1,latch=True)
        target=target or self.selected_target
        payload={
            'phase':phase,'object_id':getattr(target,'object_id',self.held or ''),
            'label':getattr(target,'label',self.held_label),
            'calibration_id':self.geometry.calibration_id,'stamp':rospy.Time.now().to_sec(),
            'zone':self.zone,
            'arm_pose_mm':self.arm_pose,'cup_offset_mm':self.geometry.cup_offset,
            'collection_complete_top_fraction':float(
                self.config.get('collection_complete_top_fraction',.85))}
        if phase == 'observe_placement':
            payload['adaptive_collection'] = self.config.get('collection_placement_mode') == 'adaptive'
        if phase == 'observe_objects':
            payload['center_ordinary_top'] = True
            payload['center_cake_top'] = True
        if phase == 'hold_view' and self.pickup_reference is not None:
            payload['pickup_reference'] = self.pickup_reference
        if self.held and phase in ('lift', 'hold_view', 'transport', 'carrying', 'observe_placement'):
            cup = [v-d for v,d in zip(self.arm_pose,self.grasp_camera_offset)]
            cup[2] -= self.geometry.cup_offset
            payload['payload_cup_arm_mm'] = cup
            if (self.left_view_workflow(self.held_label)
                    and self.at_pose('hold_view', self.config['cake_left_view_pose_mm'])):
                payload['left_payload_view'] = True
        self.active_pub.publish(String(data=json.dumps(payload)))

    def open(self, *, preparing=False, check_preparing=None, write_if_running=None):
        if self.session is not None:
            if not preparing and not self.session.initialized:
                self.session.enable_motion()
                self.arm_pose=self.session.read_pose(time.monotonic()+3.)['xyz']
                self.event('serial_initialized', measured_pose_mm=self.arm_pose)
            return
        from suat_mission.manipulation.arm_session import ArmSession
        self.session=ArmSession(self.run,feed=FEED_FAST,serial_device=self.config.get('arm_serial_device'))
        self.session.permitted=lambda: self._permitted()
        self.session.write_if_running=write_if_running
        self.session.open(preparing=preparing,check_preparing=check_preparing)
        if check_preparing is not None:
            check_preparing()
        self.arm_pose=self.session.read_pose(time.monotonic()+3.)['xyz']
        self.event('serial_open', measured_pose_mm=self.arm_pose)

    def _permitted(self):
        if self.transit_cancel is not None and self.transit_cancel.is_set():
            return False
        try:
            self.ensure()
            return True
        except Exception:
            return False

    def at_pose(self, phase, xyz):
        return math.dist(self.arm_pose, xyz) <= pose_tolerance_mm(
            phase, self.session.correction_tolerance_mm, loaded=self.held is not None)

    def move(self, phase, xyz, deadline, loaded=False, *, target_prevalidated=False):
        self.ensure()
        pickup = phase in ('approach', 'contact', 'lift', 'static_return_above',
                           'static_return_contact', 'verify_placement')
        if not target_prevalidated:
            label = getattr(self.selected_target, 'label', None) if pickup else None
            side_view = (phase in ('hold_view', 'placement_view', 'released_left')
                         and xyz == self.config['cake_left_view_pose_mm'])
            self.geometry.check_pose(xyz, pickup_label=label,
                                     empty_view=phase in ('pickup_camera_left', 'placement_camera_left'),
                                     side_view=side_view)
        self.event(phase,status='moving',target_mm=xyz)
        try:
            measurement=self.session.go(phase,xyz,loaded=loaded,deadline=deadline,
                                        target_prevalidated=target_prevalidated)
        except ArmTargetMissed as exc:
            self.arm_pose=exc.measured_xyz
            raise
        self.arm_pose=measurement['measurements'][-1]['xyz']
        self.observed_after=time.monotonic()
        self.event(phase, target_mm=xyz, measured_pose_mm=self.arm_pose, measurement=measurement)
        self.active(phase)

    def prepare_empty_observation(self, unfolded_pose, deadline, *, left_view=None):
        self.open()
        self.ensure()
        if self.held is not None or self.session.pump_may_be_on:
            raise RuntimeError('workpose recovery requires an empty arm with the pump off')
        home = self.geometry.check_pose(self.geometry.values['empty_travel_pose_mm'])
        side = self.geometry.check_pose(
            left_view if left_view is not None else self.geometry.values['observation_pose_mm'],
            empty_view=left_view is not None)
        tolerance = self.session.correction_tolerance_mm
        start = self.arm_pose
        if (self.at_pose('pickup_camera_left', side)
                or (left_view is None and self.at_pose('empty_travel', home))):
            return

        compact = self.config.get('cake_left_view_pose_mm')
        if left_view is not None and compact is not None and self.at_pose('released_left', compact):
            # The configured left travel pose lies outside the forward pickup X range.
            self.geometry.check_pose(start, empty_view=True, side_view=True)
            self.move('pickup_camera_left', side, deadline)
            return

        # The front fold is below the normal grasp workspace. All motion
        # targets still pass the existing workspace and controller IK checks.
        front = self.geometry.bounds[0] if self.geometry.bounds is not None else 0.
        if 0. < start[0] < front and math.hypot(*start[:2]) < front and start[2] < unfolded_pose[2]:
            self.move('unfold_empty_arm', unfolded_pose, deadline)
            if left_view is None:
                self.move('center_workpose', home, deadline)
        else:
            self.geometry.check_pose(start)
            if start[2] < unfolded_pose[2] - tolerance:
                clearance = [start[0], start[1], unfolded_pose[2]]
                self.move('raise_empty_arm', clearance, deadline)
        if left_view is not None:
            self.move('pickup_camera_left', side, deadline)

    def observe_objects(self):
        if self.held is not None:
            raise RuntimeError('cannot use an empty observation pose while carrying')
        self.selected_target = None
        self.pickup_reference = None
        self.observed_after = time.monotonic()
        self.active('observe_objects')

    def park_left(self, deadline):
        pose = self.geometry.values.get('cake_pickup_view_left_mm')
        if pose is not None and not self.at_pose('placement_camera_left', pose):
            self.move('placement_camera_left', pose, deadline)

    def fresh_scene(self,deadline):
        while time.monotonic()<deadline:
            self.ensure();scene=self.next_scene(self.version,deadline);self.version=scene.version
            if self.scene_id is not None and self.scene_id!=scene.scene_id:
                raise RuntimeError('instance producer restarted during the mission')
            self.scene_id=scene.scene_id
            if scene.observed_at<self.observed_after:continue
            self.last_scene=scene
            return scene
        raise TimeoutError('fresh synchronized scene unavailable')

    def bootstrap(self,deadline):
        if self.bootstrapped:return
        self.open()
        if self.geometry.values.get('refine_translation_at_start'):
            for index,pose in enumerate(self.geometry.values['calibration_view_poses_mm']):
                self.move('calibration_view_'+str(index+1),pose,deadline)
                seen=False;until=min(deadline,time.monotonic()+8.)
                while time.monotonic()<until:
                    scene=self.fresh_scene(until)
                    calibration=scene.manipulation.get('calibration',{})
                    if calibration.get('samples',0)>=index+1:
                        seen=True;break
                if not seen:raise GeometryUnavailable('orange calibration reference not observed at pose '+str(index+1))
            if self.last_scene.manipulation.get('calibration',{}).get('status')!='translation_refined':
                raise GeometryUnavailable('measured camera/arm reference pairs did not agree')
            self.event('camera_translation_refined',observation=self.last_scene.manipulation['calibration'])
        else:
            self.event('camera_calibration_loaded', calibration_id=self.geometry.calibration_id,
                       source_file=self.geometry.values.get('source_file'))
        self.bootstrapped=True

    @staticmethod
    def observed_cup(scene):
        tool=scene.manipulation.get('tool',{})
        cup=tool.get('cup_point_arm_mm')
        if tool.get('state')=='observed' and cup and len(cup)==3 and all(math.isfinite(v) for v in cup):
            return cup
        return None

    def matches_observed_cup(self,scene,point):
        cup=self.observed_cup(scene)
        tolerance=float(self.geometry.values.get('holding_position_tolerance_mm',25.))
        return cup is not None and math.dist(point,cup)<=tolerance

    def confirm_empty(self, scene, deadline):
        if self.held is not None or self.session is None or self.session.pump_may_be_on:
            return False
        until = min(deadline, time.monotonic() + float(self.config.get('observation_timeout', 5.)))
        while time.monotonic() < until:
            self.ensure()
            if scene is not None and (self.scene_id is None or scene.scene_id == self.scene_id):
                age = time.monotonic() - scene.observed_at
                hand = scene.manipulation.get('gripper', {})
                if (scene.observed_at >= self.observed_after
                        and 0 <= age <= float(self.config.get('observation_max_age', 2.))
                        and hand.get('state') == 'empty' and hand.get('evidence')):
                    return True
            try:
                scene = self.fresh_scene(until)
            except TimeoutError:
                break
        return False

    def unreachable_pick(self, context, reason):
        empty = self.confirm_empty(self.last_scene, context.deadline)
        return ActionResult(context, Outcome.UNREACHABLE if empty else Outcome.UNKNOWN, str(reason))

    @staticmethod
    def observed_target(scene, object_id, label):
        return next((d for d in scene.detections if d.object_id == object_id and d.label == label), None)

    @staticmethod
    def observed_empty_for(scene, object_id):
        hand = scene.manipulation.get('gripper', {})
        return hand.get('state') == 'empty' and bool(hand.get('evidence')) and hand.get('object_id') == object_id

    def payload_at_cup(self, scene, point):
        return (self.matches_observed_cup(scene,point)
                and not self.observed_empty_for(scene,self.held))

    @staticmethod
    def raised_payload(scene, object_id):
        raised = scene.manipulation.get('raised_payload') or {}
        point = raised.get('point_arm_mm')
        if (raised.get('object_id') == object_id and isinstance(point, (list, tuple))
                and len(point) == 3 and all(math.isfinite(v) for v in point)):
            return raised
        return None

    def target_on_support(self, scene, object_id, point, original_top):
        tolerance = float(self.geometry.values.get('holding_position_tolerance_mm',25.))
        if math.dist(point,original_top)>tolerance:
            return False
        if self.observed_empty_for(scene,object_id):
            return True
        if not self.config.get('stationary_ordinary_test'):
            return False
        cup = self.observed_cup(scene)
        hand = scene.manipulation.get('gripper', {})
        # The held object cannot simultaneously be at the original support
        # and separated from an observed cup with visible free space below it.
        return (cup is not None and cup[2]-point[2]>tolerance
                and hand.get('object_id')==object_id and hand.get('occupied_rays')==0
                and hand.get('free_rays',0)>=int(self.geometry.values.get('gripper_min_rays',30)))

    def left_view_workflow(self, label):
        return self.travel_at_left and label == self.held_label

    def _confirm_pick(self,target,top_before,lift,deadline):
        held_votes=empty_votes=0
        needed=self.confirm_frames
        while time.monotonic()<deadline:
            scene=self.fresh_scene(deadline)
            self.hold_scenes.append(scene)
            change = scene.manipulation.get('pickup_change') or {}
            before_after = change.get('state') if change.get('object_id') == target.object_id else None
            raised = self.raised_payload(scene, target.object_id)
            if (raised and not self.observed_empty_for(scene, target.object_id)
                    and (self.pickup_reference is None or before_after == 'vacated')):
                point = raised['point_arm_mm']
                if point[2] >= top_before[2] + lift*.5:
                    held_votes += 1
                    empty_votes = 0
                    if held_votes >= needed:
                        self.event('holding_depth_evidence', object_id=target.object_id,
                                   contact_top_mm=point, support_pixels=raised['support_pixels'],
                                   pickup_change=change or None)
                        return True, point
                    continue
            current=self.observed_target(scene,target.object_id,target.label)
            if before_after == 'unchanged' and self.observed_empty_for(scene,target.object_id):
                held_votes = 0
                empty_votes += 1
                if empty_votes>=needed:
                    return False, top_before
                continue
            if current is None:
                held_votes=empty_votes=0
                continue
            try:point=self.geometry.payload_point(current)
            except GeometryUnavailable:
                held_votes=empty_votes=0;continue
            held=(before_after != 'unchanged' and point[2]>=top_before[2]+lift*.5
                  and self.matches_observed_cup(scene,point))
            hand_empty=self.observed_empty_for(scene,target.object_id)
            empty=self.target_on_support(scene,target.object_id,point,top_before)
            held_votes=held_votes+1 if held and not hand_empty else 0
            empty_votes=empty_votes+1 if empty and not held else 0
            if held_votes>=needed:return True,point
            if empty_votes>=needed:return False,point
        raise TimeoutError('neither held nor positively empty observed')

    def _wait_target(self, object_id, deadline, predicate, *, point_of=None, stable_mm=None, resolve_target=None):
        votes=0;required=self.confirm_frames
        point_of = point_of or self.geometry.payload_point
        resolve_target = resolve_target or self.observed_target
        anchor=None
        while time.monotonic()<deadline:
            scene=self.fresh_scene(deadline)
            target=resolve_target(scene,object_id,self.held_label)
            if target is None:
                votes=0;anchor=None
                continue
            try:
                point=point_of(target)
            except GeometryUnavailable:
                votes=0;anchor=None;continue
            if not predicate(target,point):
                votes=0;anchor=None
                continue
            if stable_mm is not None and (anchor is None or math.dist(point,anchor)>stable_mm):
                votes=0;anchor=point
            votes+=1
            if votes>=required:
                return target,point
        raise TimeoutError('fresh visual manipulation evidence did not converge')

    def pickup_lift_mm(self, label, *, carry):
        lift = float(self.geometry.values.get('lift_offset_mm', 50.))
        if carry and label in ORDINARY_BLOCKS:
            height = float(self.geometry.values['object_height_mm'][label])
            margin = float(self.geometry.values.get('height_tolerance_mm', 12.))
            lift = max(lift, height + margin) + float(self.config.get('ordinary_pickup_lift_extra_mm', 0.))
        return lift

    def _raise_pickup(self, target, goal, deadline, *, target_prevalidated):
        try:
            self.move('lift', goal, deadline, loaded=True,
                      target_prevalidated=target_prevalidated)
        except ArmTargetMissed:
            measured = self.arm_pose  # Updated by move after the controller acknowledged its stop.
            lateral = math.dist(measured[:2], goal[:2])
            vertical = measured[2] - goal[2]
            allowance = pose_tolerance_mm('contact', self.session.correction_tolerance_mm)
            if lateral > allowance or abs(vertical) > allowance:
                raise
            if vertical < -self.session.correction_tolerance_mm:
                self.move('lift', [*measured[:2], goal[2]], deadline, loaded=True)
            else:
                self.observed_after = time.monotonic()
                self.active('lift')
            self.event('pickup_lift_recovered', object_id=target.object_id,
                       target_mm=goal, measured_pose_mm=self.arm_pose)

    def _carry_left(self, outcome_pose, minimum_z, deadline):
        try:
            self.move('hold_view', outcome_pose, deadline, loaded=True)
        except ArmTargetMissed:
            start = self.arm_pose
            if start[2] < minimum_z:
                raise
            middle = [(a+b)/2. for a,b in zip(start,outcome_pose)]
            if not self.session.validate_target(middle, deadline):
                raise
            self.event('pickup_left_retry', object_id=self.held,
                       measured_pose_mm=start, intermediate_mm=middle, target_mm=outcome_pose)
            self.move('hold_view_stage', middle, deadline, loaded=True, target_prevalidated=True)
            if self.arm_pose[2] < minimum_z:
                raise ArmTargetMissed('intermediate transfer stopped below pickup clearance', self.arm_pose)
            self.move('hold_view', outcome_pose, deadline, loaded=True)

    def _retract_empty_pickup(self, height, deadline):
        if self.arm_pose[2] >= height:
            return
        try:
            self.move('approach', [*self.arm_pose[:2], height], deadline)
        except ArmTargetMissed:
            # The controller is idle and move() has recorded its actual pose.
            # Clear the blocks vertically before commanding any sideways return.
            remaining = height - self.arm_pose[2]
            if remaining <= self.session.correction_tolerance_mm:
                return
            waypoint = [*self.arm_pose[:2], self.arm_pose[2] + remaining / 2.]
            self.event('pickup_retract_retry', measured_pose_mm=self.arm_pose,
                       waypoint_mm=waypoint, clearance_height_mm=height)
            self.move('approach', waypoint, deadline)
            self.move('approach', [*self.arm_pose[:2], height], deadline)

    def finish_pickup_left(self, deadline):
        pose, minimum_z = self.pending_pickup_left
        # The original image polygon is tied to the stopped pickup pose.
        self.pickup_reference = None
        self._carry_left(pose, minimum_z, deadline)
        self.pending_pickup_left = None
        self.active('carrying')

    def pick(self, target, label, context, *, scene, return_to_support=False, force_rgbd=False,
             defer_left=False):
        self.open()
        self.ensure()
        if self.held is not None or self.session.pump_may_be_on:
            return ActionResult(context, Outcome.UNKNOWN, 'hand is not established empty before a new pick')
        if (scene is None or scene.version != context.scene_version or target not in scene.detections
                or target.object_id != context.object_id or target.label != label
                or (self.scene_id is not None and scene.scene_id != self.scene_id)):
            return ActionResult(context, Outcome.UNKNOWN, 'pickup target does not match the stopped camera frame')
        self.scene_id, self.last_scene, self.version = scene.scene_id, scene, scene.version
        if target.graspable is not True or target.occluded_by:
            return ActionResult(context, Outcome.UNREACHABLE, 'no unobstructed top in the stopped camera frame')

        previous_contact = self.pickup_contact_retry
        self.pickup_contact_retry = None
        retrying_contact = (previous_contact is not None
                            and previous_contact[0] == target.object_id
                            and scene.version > previous_contact[1])
        contact_depth_mm = (float(self.config.get('ordinary_contact_extra_mm', 0.))
                            + (float(self.config.get('ordinary_contact_retry_extra_mm', 2.))
                               if retrying_contact else 0.)
                            if not return_to_support and label in ORDINARY_BLOCKS else 0.)
        approach = float(self.geometry.values.get('approach_offset_mm', 40.))
        use_left = not return_to_support
        lift = self.pickup_lift_mm(label, carry=use_left)
        source = 'rgbd-top' if force_rgbd else self.geometry.grasp_source(label)
        forward = float(self.config.get('stationary_forward_correction_mm', 0.)) if source == 'dlt' else 0.
        if not math.isfinite(approach) or approach <= 0. or not math.isfinite(lift) or lift <= 0.:
            return ActionResult(context, Outcome.UNREACHABLE, 'invalid approach or lift height')
        self.release_observation = None
        self.hold_scenes.clear()
        correction = (0., 0., 0.)
        cup = self.observed_cup(scene)
        if cup is not None and source == 'dlt':
            reference = (*cup[:2], cup[2]+self.geometry.cup_offset)
            offset = [measured-observed for measured,observed in zip(self.arm_pose,reference)]
            if math.hypot(*offset) <= float(self.geometry.values.get('max_visual_correction_mm', 30.)):
                correction = offset

        # All candidate points come from the same stopped RGB-D frame.  Keep a
        # distinct result when vision found a real object but the base is too
        # far away; the mission can then run its existing first-row correction
        # instead of silently rotating to another recorded station.
        base_adjustments = []
        ordinary = label in ORDINARY_BLOCKS
        reach_limited = ordinary and self.geometry.ordinary_reach_from_controller
        contact_tolerance = float(self.geometry.values.get('alignment_tolerance_mm', 5.))
        hold_pose = (self.config['cake_left_view_pose_mm'] if use_left
                     else self.geometry.values.get('hold_observation_pose_mm'))
        min_carry_rise = None
        if ordinary and use_left:
            height = float(self.geometry.values['object_height_mm'][label])
            min_carry_rise = max(height, lift-self.session.correction_tolerance_mm)
            hold_tolerance = pose_tolerance_mm(
                'hold_view', self.session.correction_tolerance_mm, loaded=True)
        for option in self.geometry.pickup_options(target):
            try:
                projection = self.geometry.grasp_projection(option, force_rgbd=force_rgbd)
                adjustment = self.geometry.base_adjustment(option, projection=projection)
                adjustment_norm = math.hypot(*adjustment)
                if adjustment_norm > 1.:
                    item = {
                        'object_id': option.object_id,
                        'label': option.label,
                        'dx_mm': float(adjustment[0]),
                        'dy_mm': float(adjustment[1]),
                        'distance_mm': float(adjustment_norm),
                    }
                    base_adjustments.append(item)
                    self.event('pickup_base_adjustment_required', **item)
                    continue
                nominal = self.geometry.contact_target(option, projection=projection)
                adjusted = [v+d for v,d in zip(nominal,correction)]
                adjusted[0] += forward
                if ordinary:
                    measured_point = self.geometry.point(option)
                    if (reach_limited or force_rgbd) and not all(
                            self.geometry.within_measured_pickup_reach(label, p)
                            for p in (measured_point, adjusted)):
                        raise GeometryUnavailable(
                            'ordinary suction outside measured reach: RGB-D %s, command %s'
                            % (measured_point, adjusted))
                    self.geometry.require_suction_support(option, adjusted, reserve_mm=contact_tolerance)
                hover, contact, lift_target = self.geometry.pickup_waypoints(
                    [*adjusted[:2], adjusted[2]-contact_depth_mm], label,
                    approach=approach+contact_depth_mm, lift=lift+contact_depth_mm)
                if (min_carry_rise is not None
                        and hold_pose[2]-hold_tolerance < contact[2]+contact_tolerance+min_carry_rise):
                    raise GeometryUnavailable('left carry height would not clear the neighboring cubes')
            except GeometryUnavailable as exc:
                self.event('pickup_candidate_rejected', object_id=option.object_id, reason=str(exc))
                continue
            for phase, pose in (('approach', hover), ('contact', contact), ('lift', lift_target)):
                if not self.session.validate_target(pose, context.deadline):
                    self.event('pickup_candidate_rejected', object_id=option.object_id,
                               reason='controller rejected target', stage=phase, target_mm=pose)
                    if label != 'cake' and not self.geometry.ordinary_reach_from_controller:
                        dx, dy = self.geometry.base_adjustment(option, projection=projection,
                                                               nominal_limit=True)
                        if dx > 1.:
                            base_adjustments.append(dict(object_id=option.object_id, label=label,
                                dx_mm=dx, dy_mm=dy, distance_mm=math.hypot(dx, dy)))
                    break
            else:
                break
        else:
            if base_adjustments:
                nearest = min(base_adjustments, key=lambda item: item['distance_mm'])
                return ActionResult(
                    context,
                    Outcome.UNREACHABLE,
                    'pickup base adjustment required: ' + json.dumps(nearest, sort_keys=True),
                )
            return ActionResult(context, Outcome.UNREACHABLE, 'no grasp point within the arm workspace in the stopped frame')

        target = self.selected_target = option
        source = projection[1]['selected_source']
        top_before = self.geometry.point(target)
        center = target.surface.get('arm_xyz_mm')
        grasp = projection[0]
        center_pixel = target.surface.get('top_center_pixel')
        official_model = projection[1].get('official_model')
        if source == 'official-planar' and center_pixel is not None:
            kx, _, ky, _ = official_model['coefficients']
            u, v = official_model['grasp_pixel']
            self.payload_cup_from_center_mm = (kx*(v-center_pixel[1]), ky*(u-center_pixel[0]))
        elif (isinstance(center, (list, tuple)) and len(center) >= 2
              and isinstance(grasp, (list, tuple)) and len(grasp) >= 2):
            self.payload_cup_from_center_mm = (
                float(grasp[0]) - float(center[0]),
                float(grasp[1]) - float(center[1]))
        else:
            self.payload_cup_from_center_mm = (0., 0.)
        self.travel_at_left = use_left
        if use_left:
            self.pickup_reference = dict(object_id=target.object_id, polygon_px=target.surface['top_polygon_px'],
                                         image_size=target.surface['image_size'], top_z_mm=top_before[2])
        self.grasp_camera_offset = correction
        self.event('first_frame_grasp_plan', object_id=target.object_id, scene_version=scene.version,
                   source_stamp=scene.source_stamp, selected_source=source,
                   grasp_pixel=target.surface.get('grasp_pixel'),
                   top_center_pixel=target.surface.get('top_center_pixel'),
                   near_center_radius_mm=target.surface.get('near_center_radius_mm'),
                   cup_from_center_mm=self.payload_cup_from_center_mm,
                   top_arm_mm=self.geometry.point(target), support_arm_z_mm=target.surface.get('support_z_mm'),
                   nominal_contact_mm=nominal, reference_offset_mm=correction,
                   official_model=projection[1].get('official_model'),
                   xy_difference_mm=projection[1].get('xy_difference_mm'),
                   projection_fallback=projection[1].get('fallback_reason'),
                   stationary_forward_correction_mm=forward,
                   contact_depth_extra_mm=contact_depth_mm, contact_retry=retrying_contact,
                   hover_mm=hover, contact_mm=contact, lift_mm=lift_target)
        self.active('pick', target)
        pick_stage = 'approach'
        stopped_short = False
        try:
            self.move('approach', hover, context.deadline, target_prevalidated=True)
            pick_stage = 'contact'
            self.move('contact', contact, context.deadline, target_prevalidated=True)
            if ordinary:
                try:
                    self.geometry.require_suction_support(target, self.arm_pose)
                    if self.arm_pose[2] - adjusted[2] > 8.:
                        stopped_short = True
                        raise GeometryUnavailable(
                            'contact stopped %.1f mm above nominal target' % (self.arm_pose[2] - adjusted[2]))
                except GeometryUnavailable as exc:
                    raise ArmTargetMissed(str(exc), self.arm_pose) from exc
        except ArmTargetMissed as exc:
            self.event('pickup_' + pick_stage + '_missed', object_id=target.object_id,
                       measured_pose_mm=self.arm_pose, reason=str(exc))
            if ordinary and pick_stage == 'contact' and not stopped_short:
                stopped_short = (self.arm_pose[2] > adjusted[2]
                                 and math.dist(self.arm_pose[:2], contact[:2]) <= contact_tolerance)
            self._retract_empty_pickup(hover[2], context.deadline)
            if self.last_release_label:
                self.move('released_left', self.config['cake_left_view_pose_mm'], context.deadline)
            else:
                self.park_left(context.deadline)
            self.observe_objects()
            if use_left and stopped_short and not retrying_contact:
                self.pickup_contact_retry = (target.object_id, scene.version)
            return ActionResult(context, Outcome.NOT_ACQUIRED, str(exc))
        # Match the teammate-tested sequence: establish physical contact first,
        # then give the vacuum cup time to seal before the single vertical lift.
        suction_dwell = float(self.config.get('pickup_suction_dwell_s', 2.5))
        if not math.isfinite(suction_dwell) or suction_dwell < 0.:
            raise ValueError('invalid pickup suction dwell')
        self.session.pump(True, deadline=context.deadline, wait_for_current=False)
        self.last_release_label = ''
        self.event('suction_seal_dwell', object_id=target.object_id,
                   seconds=suction_dwell)
        time.sleep(suction_dwell)
        lift_from = list(self.arm_pose)
        self.held=target.object_id  # Track the commanded payload and reserve its footprint.
        self.held_label=label
        # Keep the lift vertical at the measured contact XY.
        measured_lift = [*lift_from[:2], lift_from[2]+lift+contact_depth_mm]
        try:
            self._raise_pickup(target, measured_lift, context.deadline,
                               target_prevalidated=measured_lift == lift_target)
        except ArmTargetMissed:
            if (min_carry_rise is None
                    or math.dist(self.arm_pose[:2], lift_from[:2]) > contact_tolerance):
                raise
        if min_carry_rise is not None:
            # A successful target command alone does not show the payload has
            # cleared the top of an adjacent 100 mm cube.
            min_z = lift_from[2] + min_carry_rise
            clear = min(self.arm_pose[2], hold_pose[2]-hold_tolerance) + 1e-6 >= min_z
            self.event('ordinary_carry_clearance', object_id=target.object_id, clear=clear,
                       measured_rise_mm=self.arm_pose[2]-lift_from[2],
                       minimum_rise_mm=min_carry_rise, left_target_z_mm=hold_pose[2])
            if not clear:
                # Lower at the same pickup point before moving the arm sideways.
                self.move('static_return_contact', lift_from, context.deadline, loaded=True)
                self.session.pump(False, deadline=context.deadline)
                self.held=None;self.held_label='';self.travel_at_left=False
                self.park_left(context.deadline)
                self.observe_objects()
                return ActionResult(context, Outcome.NOT_ACQUIRED,
                                    'measured lift did not clear neighboring cubes; returned to pickup support')
        observation_stage = 'lift'
        if hold_pose:
            if use_left:
                clearance_z = min_z if min_carry_rise is not None else self.arm_pose[2]
                if defer_left and not return_to_support:
                    self.pending_pickup_left = (hold_pose, clearance_z)
                    self.event('pickup_left_pending', object_id=target.object_id,
                               minimum_z_mm=clearance_z, measured_pose_mm=self.arm_pose)
                    return ActionResult(context, Outcome.ACQUIRED_UNCONFIRMED,
                                        'suction command and vertical lift executed; left carry pending')
                try:
                    self._carry_left(hold_pose, clearance_z, context.deadline)
                except ArmTargetMissed as exc:
                    recover_xy = self.arm_pose[:2]
                    if math.dist(recover_xy, lift_from[:2]) > pose_tolerance_mm(
                            'contact', self.session.correction_tolerance_mm):
                        raise
                    return_pose = [*recover_xy,lift_from[2]]
                    try:
                        self.geometry.require_suction_support(target, return_pose)
                    except GeometryUnavailable:
                        raise exc
                    self.move('static_return_contact', return_pose, context.deadline, loaded=True)
                    self.session.pump(False, deadline=context.deadline)
                    self.held=None;self.held_label='';self.travel_at_left=False
                    self.park_left(context.deadline)
                    self.observe_objects()
                    self.event('pickup_left_returned_to_support', object_id=target.object_id)
                    return ActionResult(context,Outcome.NOT_ACQUIRED,str(exc))
            else:
                self.move('hold_view',hold_pose,context.deadline,loaded=True)
            observation_stage = 'hold_view'
        if not return_to_support:
            if hold_pose:
                try:
                    held, point = self._confirm_pick(
                        target, top_before, lift, min(context.deadline, time.monotonic()+.65))
                except TimeoutError:
                    pass  # Uncertain evidence is non-blocking in competition.
                else:
                    if not held:
                        self.session.pump(False, deadline=context.deadline)
                        self.held=None;self.held_label='';self.travel_at_left=False
                        self.observe_objects()
                        if ordinary and not retrying_contact:
                            self.pickup_contact_retry = (target.object_id, scene.version)
                        self.event('pickup_confirmed_empty', object_id=target.object_id)
                        return ActionResult(context, Outcome.NOT_ACQUIRED, 'object on original support and gripper empty')
                    self.active('carrying', target)
                    self.event('holding_confirmed', object_id=target.object_id, observed_top_mm=point)
                    return ActionResult(context, Outcome.CONFIRMED, 'stopped RGB-D confirmed payload after lift')
            self.active('carrying', target)
            self.event('pickup_executed_unverified', object_id=target.object_id,
                       observation_stage=observation_stage, left_travel=True)
            return ActionResult(context, Outcome.ACQUIRED_UNCONFIRMED,
                                'suction command, vertical lift and left carry pose executed')

        # The independent stationary diagnostic checks the camera and returns
        # the test object to its support. Full never waits for this evidence.
        feedback_timeout = float(self.config.get('feedback_timeout', 15.))
        held, point = self._confirm_pick(target, top_before, lift, min(
            context.deadline, time.monotonic()+feedback_timeout))
        if not held:
            self.session.pump(False, deadline=context.deadline)
            self.held=None;self.held_label=''
            self.observe_objects()
            return ActionResult(context, Outcome.NOT_ACQUIRED, 'test gripper visibly empty')
        self.event('holding_confirmed', object_id=target.object_id, observed_top_mm=point)
        if hold_pose:
            self.move('static_return_above',lift_target,context.deadline,loaded=True)
        self.move('static_return_contact',lift_from,context.deadline,loaded=True)
        self.session.pump(False,deadline=context.deadline)
        self.move('verify_placement',lift_target,context.deadline)
        self._wait_target(target.object_id,context.deadline,lambda d,p:
            self.target_on_support(self.last_scene,target.object_id,p,top_before),stable_mm=5.)
        self.event('returned_to_support',object_id=target.object_id)
        self.held=None;self.held_label=''
        self.observe_objects()
        return ActionResult(context,Outcome.CONFIRMED,'measured lift, visual hold and return to original support confirmed')

    def _observe_release_zone(self, zone, deadline):
        self.observed_after = time.monotonic()
        self.active('observe_placement')
        until = min(deadline, self.observed_after + 8.)
        while time.monotonic() < until:
            try:
                scene = self.fresh_scene(until)
            except TimeoutError:
                break
            placement = scene.manipulation.get('placement')
            if placement and placement.get('zone') == zone:
                return placement
        return None

    def _center_release(self, zone, label, context, base_pose):
        """Use observed bounds to release at Y=0 without descending onto an unseen stack."""
        adaptive = zone in 'BCD' and self.config.get('collection_placement_mode') == 'adaptive'
        observation = self.release_observation
        pose_margin = 0.
        if observation is not None and observation[:2] == (zone, context.object_id):
            placement = observation[2]
        else:
            saved = self.collection_boundaries.get(zone) if adaptive else None
            if (saved is None or base_pose is None or math.dist(saved[0][:2], base_pose[:2]) > .01
                    or abs(math.remainder(saved[0][2] - base_pose[2], math.tau)) > .03):
                return None
            placement = saved[1]
            pose_margin = 25.
        if adaptive and self._stack_stop_too_close(placement, zone, allow_retreat=False):
            return None
        polygon = self._placement_polygon(placement)
        floor = float(placement['support_z_mm'])
        values = self.geometry.values
        width = float(values.get('object_width_mm', {}).get(label, 100.))
        height = float(values.get('object_height_mm', {}).get(label, 100.))
        yaw = float(self.config.get('collection_payload_yaw_rad', 0.))
        dx, dy = self.payload_cup_from_center_mm
        gap = float(values.get('release_bottom_clearance_mm', 100.))
        margin = float(values.get('height_tolerance_mm', 12.))
        if adaptive:
            gap += float(self.config.get('collection_center_extra_height_mm', 30.))
            margin = max(margin, float(self.config['collection_stack_release_gap_mm']))
        known_tops = [(p.footprint_mm, p.expected_top_z_mm)
                      for p in self.placement_history.get(zone, ())]
        known_tops.extend((top['polygon_mm'], top['z_mm'])
                          for top in placement.get('visible_tops', ())
                          if top.get('polygon_mm') and isinstance(top.get('z_mm'), (int, float)))
        payload = Payload(context.object_id,width,height,yaw,(dx,dy))
        center_x = sum(x for x, _ in polygon) / len(polygon)
        nominal_x = (sum(self.geometry.work[:2]) / 2. if adaptive and self.geometry.work else center_x)
        xs = {center_x, nominal_x, *(p[0] - dx for p in placement.get('candidates_arm_mm', ()))}
        for x in sorted(xs, key=lambda x: (abs(x - nominal_x), x)):
            footprint = square((x, -dy), width, yaw)
            if not inside(footprint, polygon, pose_margin):
                continue
            support = max((z for top, z in known_tops if math.isfinite(z)
                           and overlap_area(footprint, top) > 0.), default=floor)
            if adaptive:
                # With no complete top at this spot, the count gives a conservative upper bound.
                support = max(support, floor + self.slots.get(zone, 0) * height)
            z = max(floor + gap, support + margin) + height + self.geometry.cup_offset
            release = [x + dx, 0., z]
            above = [x + dx, 0., max(z, self.arm_pose[2])]
            stages = (self.arm_pose, (*self.arm_pose[:2],above[2]), above, release)
            if adaptive and not all(self._loaded_sweep_clear(a,b,payload,known_tops,
                                                            self.geometry.cup_offset,margin)
                                    for a,b in zip(stages,stages[1:])):
                continue
            if (self._unused_release_site(release)
                    and (not adaptive or self._collection_lift_reachable(above[2], context.deadline))
                    and self.session.validate_target(release, context.deadline)
                    and (above == release or self.session.validate_target(above, context.deadline))):
                self.event('collection_center_release_plan', zone=zone, object_id=context.object_id,
                           release_mm=release, above_mm=above)
                return release, above, polygon, support
        return None

    @staticmethod
    def _placement_polygon(placement):
        polygon = placement.get('polygon_arm_mm')
        if (not isinstance(polygon, (list, tuple)) or len(polygon) < 3
                or any(not isinstance(p, (list, tuple)) or len(p) != 2
                       or not all(type(v) in (int, float) and math.isfinite(v) for v in p)
                       for p in polygon)):
            raise GeometryUnavailable('no valid observed destination polygon')
        support = placement.get('support_z_mm')
        if type(support) not in (int, float) or not math.isfinite(support):
            raise GeometryUnavailable('no measured destination floor height')
        return polygon

    def _collection_lift_reachable(self, z, deadline):
        return z <= self.arm_pose[2] or self.session.validate_target((*self.arm_pose[:2], z), deadline)

    def _retreat_via_release_approach(self, above, label, context):
        observation = self.release_observation
        if observation is None or observation[:2] != (self.zone, context.object_id):
            return False
        values = self.geometry.values
        payload = Payload(context.object_id,float(values.get('object_width_mm', {}).get(label,100.)),
                          float(values.get('object_height_mm', {}).get(label,100.)),
                          float(self.config.get('collection_payload_yaw_rad',0.)),
                          self.payload_cup_from_center_mm)
        tops = [(top['polygon_mm'],top['z_mm']) for top in observation[2].get('visible_tops', ())
                if top.get('polygon_mm') and isinstance(top.get('z_mm'), (int, float))]
        clearance = float(self.config.get('collection_stack_release_gap_mm',20.))
        if not self._loaded_sweep_clear(self.arm_pose,above,payload,tops,self.geometry.cup_offset,clearance):
            return False
        midpoint = tuple((a+b)/2. for a,b in zip(self.arm_pose,above))
        if not all(self.session.validate_target(pose,context.deadline) for pose in (midpoint,above)):
            return False
        self.move('placement_retreat',above,context.deadline,loaded=True,target_prevalidated=True)
        return True

    def _unused_release_site(self, release):
        return all(math.dist(release[:2], missed) > 10. for missed in self.missed_release_xy)

    def _stack_approach_gap_mm(self, layer):
        gap = self.config.get('collection_third_layer_extra_approach_mm', 10.) if layer == 3 else 10.
        if type(gap) not in (int, float) or not math.isfinite(gap) or gap < 0.:
            raise GeometryUnavailable('invalid extra approach height for the third layer')
        return gap

    @staticmethod
    def _loaded_sweep_clear(start, goal, payload, obstacles, cup_offset_mm, clearance_mm):
        count = max(1, math.ceil(math.dist(start, goal) / 10.))
        dx, dy = payload.cup_from_center_mm
        for step in range(count+1):
            x, y, z = (a + step/count*(b-a) for a, b in zip(start, goal))
            bottom = z - cup_offset_mm - payload.height_mm
            footprint = square((x-dx,y-dy), payload.width_mm, payload.yaw_rad)
            if any(top_z+clearance_mm > bottom+1.e-6
                   and overlap_area(footprint, polygon) > 0. for polygon,top_z in obstacles):
                return False
        return True

    def _stack_lift_start(self, plan, payload, tops, limits, validate):
        """Stage at carry height outside the measured stack before a high lift."""
        x, y, z = self.arm_pose
        height = plan.approach_mm[2]
        gx, gy = plan.approach_mm[:2]
        obstacles = [(top.polygon_mm,top.z_mm) for top in tops]
        def clears_tops(start, goal, height):
            return self._loaded_sweep_clear((*start,height), (*goal,height), payload, obstacles,
                                            limits.cup_offset_mm,limits.stack_release_gap_mm)

        start, goal = (x, y), (gx, gy)
        if clears_tops(start, start, z) and clears_tops(start, goal, height):
            if height <= z or validate((x, y, height)):
                return start
        length = math.dist(start, goal)
        if length <= 1.:
            return None
        side_x, side_y = -(gy-y)/length, (gx-x)/length
        # A straight staging line can pass the stack before a lift is possible.
        # Check both sideways approaches against every measured support top.
        for lateral in (0., 45., -45.):
            for fraction in (.25, .40, .55):
                stage = (x + fraction*(gx-x) + lateral*side_x,
                         y + fraction*(gy-y) + lateral*side_y)
                if (clears_tops(start, stage, z) and clears_tops(stage, goal, height)
                        and all(validate((*stage, h)) for h in (z, height))):
                    return stage
        return None

    def _third_layer_transfer(self, plan, payload, tops, limits, settings, validate):
        release = plan.release_mm
        high_z = min(float(settings['high_z_mm']), release[2]+float(settings['extra_height_mm']))
        if high_z < release[2]:
            return None
        obstacles = [(top.polygon_mm,top.z_mm) for top in tops]
        def sweep_clear(points):
            return all(self._loaded_sweep_clear(a,b,payload,obstacles,
                                                limits.cup_offset_mm,limits.stack_release_gap_mm)
                       for a,b in zip(points, points[1:]))

        start = tuple(self.arm_pose)
        lift_x, lift_y = settings['lift_xy_mm']
        lift_radius = math.hypot(lift_x, lift_y)
        lift_angle = math.atan2(lift_y, lift_x)
        # Keep the same reach while moving the low segment farther out from the tower.
        outward_angles = (lift_angle + math.copysign(math.radians(offset), lift_y)
                          for offset in (10., 15., 20., 25., 30.))
        lift_sites = [start[:2], (lift_x, lift_y)]
        lift_sites.extend((lift_radius * math.cos(angle), lift_radius * math.sin(angle))
                          for angle in outward_angles)
        for lift_xy in lift_sites:
            staging = (*lift_xy,self.arm_pose[2])
            lifted = (*lift_xy,high_z)
            if not (self._loaded_sweep_clear(start,staging,payload,obstacles,
                                             limits.cup_offset_mm,limits.stack_release_gap_mm)
                    and self._loaded_sweep_clear(staging,lifted,payload,obstacles,
                                                 limits.cup_offset_mm,limits.stack_release_gap_mm)):
                continue
            if not (validate(staging) and validate(lifted)):
                continue
            # A close stack can be directly below a high reachable pose.
            for distance in (0.,20.,40.,55.,70.,85.,-20.):
                high = (release[0]-distance,release[1],high_z)
                diagonal = tuple((a+b)/2. for a,b in zip(high,release))
                if not sweep_clear((high,diagonal,release)) or not (validate(high) and validate(diagonal)):
                    continue
                traverse_mid = tuple((a+b)/2. for a,b in zip(lifted,high))
                if sweep_clear((lifted,high)) and validate(traverse_mid):
                    return staging,lifted,high,diagonal
                angle = math.atan2(lifted[1], lifted[0])
                sweep = math.remainder(math.atan2(high[1], high[0])-angle, math.tau)
                middle_angle = angle + sweep / 2.
                outer = max(math.hypot(*lifted[:2]), math.hypot(*high[:2]))
                # Split the high traverse outside the arm's inner reach boundary.
                for radius in dict.fromkeys((outer, lift_radius, outer + 5.)):
                    relay = (radius*math.cos(middle_angle), radius*math.sin(middle_angle), high_z)
                    if not sweep_clear((lifted,relay,high)):
                        continue
                    first_mid = tuple((a+b)/2. for a,b in zip(lifted,relay))
                    last_mid = tuple((a+b)/2. for a,b in zip(relay,high))
                    if all(validate(point) for point in (relay,first_mid,last_mid)):
                        return staging,lifted,relay,high,diagonal
        return None

    def third_layer_nudge_limit_mm(self):
        settings = self.config.get('collection_third_layer_transfer') or {}
        limit = float(settings.get('max_nudge_mm', 45.))
        if not 45. <= limit <= 100.:
            raise GeometryUnavailable('third-layer collection adjustment must be within 45–100 mm')
        return limit

    def _third_layer_nudge_path(self, plan, payload, tops, limits, settings, validate, yaw, distance):
        margin = float(settings.get('nudge_margin_mm', 10.))
        for offset in (0., -margin, margin):
            travel = distance + offset
            dx, dy = travel * math.cos(yaw), -travel * math.sin(yaw)
            x, y, z = plan.release_mm
            shifted = replace(plan, release_mm=(x-dx,y-dy,z))
            shifted_tops = [replace(top, polygon_mm=tuple((x-dx,y-dy) for x,y in top.polygon_mm))
                            for top in tops]
            if not validate(shifted.release_mm) or self._third_layer_transfer(
                    shifted,payload,shifted_tops,limits,settings,validate) is None:
                return False
        return True

    def _adaptive_stack(self, payload, tops, polygon, floor, limits, approach_z, validate,
                        base_footprints):
        plans = []
        transfer = self.config.get('collection_third_layer_transfer')
        for top in sorted(tops, key=lambda t: -t.z_mm):
            layer = round((top.z_mm - floor) / payload.height_mm) + 1 if math.isfinite(top.z_mm) else 0
            if (layer not in (2, 3) or abs(top.z_mm - floor - (layer - 1) * payload.height_mm)
                    > payload.height_mm / 3. or not inside((top.center_mm,), polygon, 0.)):
                continue
            if layer == 3:
                self.third_layer_pending = True
            elif self.third_layer_pending:
                continue
            obstacles = [other.polygon_mm for other in tops if other.object_id != top.object_id
                         and other.z_mm >= top.z_mm - limits.support_z_tolerance_mm]
            staged = layer == 3 and transfer is not None
            offsets = (0., float(transfer['near_offset_mm'])) if staged else (0.,)
            overlap_key = ('collection_second_layer_min_overlap' if layer == 2
                           else 'collection_third_layer_min_overlap')
            tilt_deg = self.config.get('collection_second_layer_max_tilt_deg') if layer == 2 else None
            support_limits = replace(
                limits, min_overlap=float(self.config.get(overlap_key, limits.min_overlap)),
                max_tilt_rad=math.radians(tilt_deg) if tilt_deg is not None else limits.max_tilt_rad)
            if abs(top.tilt_rad) > support_limits.max_tilt_rad:
                self.event('collection_stack_candidate_rejected', zone=self.zone, layer=layer,
                           support_id=top.object_id, reason='support tilt',
                           tilt_deg=math.degrees(top.tilt_rad),
                           max_tilt_deg=math.degrees(support_limits.max_tilt_rad))
                continue
            def stack_at(center):
                return stack_on(payload, replace(top, center_mm=center), polygon=polygon, layer=layer,
                                obstacles=obstacles, limits=support_limits, approach_z=approach_z,
                                approach_gap=self._stack_approach_gap_mm(layer))

            x, y = top.center_mm
            candidates = [stack_at((x-offset,y)) for offset in offsets]
            if layer == 2 and candidates[0] is None and top.complete:
                shifted = (stack_at((x+dx,y+dy)) for dx in range(-3,4) for dy in range(-3,4)
                           if 0 < dx*dx+dy*dy <= 9)
                best = max((plan for plan in shifted if plan is not None),
                           key=lambda plan:(plan.support_fraction, -math.dist(plan.center_mm,top.center_mm)),
                           default=None)
                candidates = [best]
            if not any(candidates):
                self.event('collection_stack_candidate_rejected', zone=self.zone, layer=layer,
                           support_id=top.object_id, reason=('incomplete support top' if not top.complete
                                                           else 'support footprint or overlap'))
                continue
            for plan in candidates:
                if plan is None or not self._unused_release_site(plan.release_mm):
                    continue
                release_reachable = validate(plan.release_mm)
                approach_reachable = release_reachable if staged else validate(plan.approach_mm)
                if release_reachable and approach_reachable:
                    if staged:
                        path = self._third_layer_transfer(plan,payload,tops,limits,transfer,validate)
                        if path is not None:
                            self.collection_transfer_path = path[:-1]
                            return replace(plan,approach_mm=path[-1])
                    else:
                        staging = self._stack_lift_start(plan, payload, tops, limits, validate)
                        if staging is not None:
                            self.collection_lift_staging = staging
                            return plan
                self.event('collection_stack_candidate_rejected', zone=self.zone, layer=layer,
                           support_id=top.object_id, support_z_mm=top.z_mm,
                           release_mm=plan.release_mm, approach_mm=plan.approach_mm,
                           release_reachable=release_reachable, approach_reachable=approach_reachable,
                           reason=('no clear high-lift waypoint' if release_reachable and approach_reachable
                                   else 'controller rejected release or approach'))
                plans.append((plan,staged))
        # Move only when a short translation makes both poses feasible in arm coordinates.
        yaw = float(self.geometry.values.get('arm_yaw_in_base_rad') or 0.)
        if self.missed_release_xy or self.collection_nudge_offered:
            return None
        if plans and float(self.config.get('_deadline', math.inf))-time.monotonic() < 20.:
            self.event('collection_nudge_skipped_for_time', zone=self.zone)
            return None
        distances = [20., 25., 30., 35., 40., 45.]
        if any(staged for _, staged in plans):
            maximum = self.third_layer_nudge_limit_mm()
            if maximum > 45.:
                distances.extend(float(step) for step in range(55, math.ceil(maximum), 10))
                distances.append(maximum)
        for distance in (signed for magnitude in distances for signed in (magnitude, -magnitude)):
            if (distance > 0. and self.stack_clearance is not None
                    and self.stack_clearance.distance(base_footprints, distance / 1000.)
                    < self.stack_clearance.required_m):
                continue
            dx, dy = distance * math.cos(yaw), -distance * math.sin(yaw)
            for plan,staged in plans:
                if staged:
                    if not self._third_layer_nudge_path(
                            plan,payload,tops,limits,transfer,validate,yaw,distance):
                        continue
                    self.collection_nudge_mm = distance
                    self.event('collection_third_layer_adjustment_planned', zone=self.zone,
                               distance_mm=distance, support_id=plan.support_id,
                               release_mm=plan.release_mm)
                    return None
                if abs(distance) > 45.:
                    continue
                shifted = replace(plan, release_mm=(plan.release_mm[0]-dx,plan.release_mm[1]-dy,plan.release_mm[2]),
                                  approach_mm=(plan.approach_mm[0]-dx,plan.approach_mm[1]-dy,plan.approach_mm[2]))
                shifted_tops = [replace(top, polygon_mm=tuple((x-dx,y-dy)
                                    for x,y in top.polygon_mm)) for top in tops]
                if not validate(shifted.release_mm):
                    continue
                if (validate(shifted.approach_mm)
                        and self._stack_lift_start(shifted,payload,shifted_tops,limits,validate) is not None):
                    self.collection_nudge_mm = distance
                    return None
        return None

    def _reachable_release(self, placement, label, approach_height, deadline, *, stack_only=False):
        polygon = self._placement_polygon(placement)
        support = float(placement['support_z_mm'])
        checked = self.release_ik_cache

        def validate(xyz):
            # Exact M2222 command, reused across fresh views of the same payload.
            key = '%.4f %.4f %.4f' % tuple(xyz)
            if key not in checked:
                checked[key] = self.session.validate_target(xyz, deadline)
            else:
                self.ensure()
                if time.monotonic() >= deadline:
                    raise TimeoutError('arm action deadline reached')
            return checked[key]

        if self.zone == 'A':
            height = float(self.geometry.values.get('object_height_mm', {}).get(label, 100.))
            z = (support + height
                 + float(self.geometry.values.get('release_bottom_clearance_mm', 100.))
                 + self.geometry.cup_offset)
            for x, y, *_ in placement['candidates_arm_mm']:
                release = [x, y, z]
                above = [x, y, max(z + 40., approach_height)]
                if self._unused_release_site(release) and validate(release) and validate(above):
                    return release, above, polygon, support
            return None

        if self.zone not in self.placement_history:
            raise GeometryUnavailable('unsupported collection zone: ' + str(self.zone))
        mode = self.config.get('collection_placement_mode', 'flat')
        if mode not in ('flat', 'stack', 'adaptive'):
            raise GeometryUnavailable('invalid collection_placement_mode')
        stack_gap = self.config.get('collection_stack_release_gap_mm')
        if mode in ('stack', 'adaptive') and (type(stack_gap) not in (int, float)
                                            or not math.isfinite(stack_gap) or stack_gap < 0.):
            raise GeometryUnavailable('stack mode requires a measured collection_stack_release_gap_mm')

        history = self.placement_history[self.zone]
        tops = []
        for item in placement.get('visible_tops', ()):
            try:
                top = Top(str(item['object_id']), tuple(map(float, item['center_mm'])),
                          tuple(tuple(map(float, point)) for point in item['polygon_mm']),
                          float(item['z_mm']), float(item['tilt_rad']),
                          item.get('complete') is True)
            except (KeyError, TypeError, ValueError):
                continue
            tops.append(top)
        if mode == 'stack' and history:
            previous = history[-1]
            tolerance = float(self.config.get('collection_support_z_tolerance_mm', 6.))
            for top in tops:
                if (top.complete and abs(top.z_mm-previous.expected_top_z_mm) <= tolerance
                        and inside((top.center_mm,), previous.footprint_mm, 0.)):
                    history[-1] = replace(previous, object_id=top.object_id)
                    break
        known = {item.object_id for item in history}
        obstacles = tuple(top.polygon_mm for top in tops if top.object_id not in known)
        values = self.geometry.values
        limits = Limits(
            float(self.config.get('collection_line_margin_mm', .5)),
            float(values.get('release_bottom_clearance_mm', 100.)),
            float(stack_gap or 0.), self.geometry.cup_offset,
            float(self.config.get('collection_support_z_tolerance_mm', 6.)),
            math.radians(float(self.config.get('collection_max_tilt_deg', 4.6))),
            float(self.config.get('collection_min_overlap', .85)),
            float(self.config.get('collection_support_inset_mm', 12.)))
        payload = Payload(
            self.held or '',
            float(values.get('object_width_mm', {}).get(label, 100.)),
            float(values.get('object_height_mm', {}).get(label, 100.)),
            float(self.config.get('collection_payload_yaw_rad', 0.)),
            self.payload_cup_from_center_mm)
        remaining = int(self.config.get('each_count', 3)) - len(history)
        measured_obstacles = [(top.polygon_mm,top.z_mm) for top in tops if math.isfinite(top.z_mm)]

        def reachable(candidate):
            if not self._unused_release_site(candidate.release_mm):
                return False
            if mode == 'adaptive' and candidate.layer == 1 and measured_obstacles:
                path = (self.arm_pose,candidate.approach_mm,candidate.release_mm)
                if not all(self._loaded_sweep_clear(a,b,payload,measured_obstacles,
                                                   limits.cup_offset_mm,limits.stack_release_gap_mm)
                           for a,b in zip(path,path[1:])):
                    return False
            return validate(candidate.release_mm) and validate(candidate.approach_mm)

        common = dict(
            polygon=tuple(tuple(map(float, point)) for point in polygon),
            floor_z=support,
            sites=tuple(tuple(map(float, point[:2]))
                        for point in placement.get('candidates_arm_mm', ())),
            placed=tuple(history), obstacles=obstacles, remaining=remaining,
            limits=limits, approach_z=float(approach_height),
            reachable=reachable,
            depth=lambda point: point[0])
        # Preserve placement order. Reserve-lookahead probes closer floor
        # sites first, then keeps the same capacity and final IK checks.
        probe_priority = lambda candidate: math.hypot(*candidate.release_mm[:2])
        def can_build_stack(plan):
            for layer in (2, 3):
                z = support + layer * payload.height_mm + limits.cup_offset_mm + limits.stack_release_gap_mm
                above = max(z + self._stack_approach_gap_mm(layer), approach_height)
                if not all(validate((*plan.release_mm[:2], height))
                           for height in (z, above)):
                    return False
            return True

        try:
            if mode == 'adaptive' and tops:
                base_footprints = (self.stack_clearance.footprints(placement)
                                   if self.stack_clearance is not None else ())
                plan = self._adaptive_stack(payload, tops, common['polygon'], support,
                                            limits, approach_height, validate, base_footprints)
                if plan is None:
                    self.event('collection_stack_unavailable', zone=self.zone,
                               visible_top_ids=[top.object_id for top in tops],
                               proposed_nudge_mm=self.collection_nudge_mm)
                    if self.collection_nudge_mm is not None:
                        self.collection_nudge_offered = True
                        return None
                    if self.third_layer_pending:
                        return None
                    if stack_only:
                        return None
                    plan = flat(payload, probe_priority=probe_priority, **common)
            elif mode == 'adaptive' and self.third_layer_pending:
                return None
            elif stack_only:
                return None
            elif mode == 'stack':
                plan = stack(payload, tops=tuple(tops), **common)
            else:
                prefer = can_build_stack if (mode == 'adaptive' and not self.slots.get(self.zone)
                                              and float(self.config.get('_deadline', math.inf))
                                              - time.monotonic() >= 20.) else None
                plan = flat(payload, prefer=prefer, probe_priority=probe_priority, **common)
        except NoSite as exc:
            self.event('collection_release_unavailable', zone=self.zone,
                       mode=mode, reason=str(exc))
            return None
        self.pending_collection_release = (self.zone, plan)
        self.event('collection_release_plan', zone=self.zone, mode=mode,
                   plan=asdict(plan), lift_staging_xy_mm=self.collection_lift_staging,
                   high_transfer_mm=self.collection_transfer_path,
                   visible_top_ids=[top.object_id for top in tops])
        return list(plan.release_mm), list(plan.approach_mm), polygon, plan.support_z_mm

    def _fixed_first_release(self, zone, label, base_pose, deadline):
        """Reuse the first-layer geometry measured on three empty-zone runs."""
        plan = self.config.get('fixed_first_releases', {}).get(zone)
        if plan is None or base_pose is None:
            return None
        goal = plan['goal_map']
        offset = math.dist(base_pose[:2], goal[:2])
        angle = abs(math.remainder(base_pose[2] - goal[2], math.tau))
        if offset > .03 or angle > .06:
            self.event('fixed_first_release_fallback', zone=zone, reason='stop outside measured pose tolerance')
            return None
        values = self.geometry.values
        center = plan['center_arm_mm']
        polygon = plan['polygon_arm_mm']
        width = float(values['object_width_mm'][label])
        footprint = square(center, width, float(self.config.get('collection_payload_yaw_rad', 0.)))
        # Reserve for parking variation, rotation about the base and projection error.
        margin = 1000.*offset + (max(math.hypot(*p) for p in footprint)+100.)*angle + 5.
        if not inside(footprint, polygon, margin):
            return None
        support = plan['support_z_mm']
        x, y = (v+d for v, d in zip(center, self.payload_cup_from_center_mm))
        z = (support + float(values['object_height_mm'][label]) + self.geometry.cup_offset
             + float(values.get('release_bottom_clearance_mm', 100.)))
        release = [x, y, z]
        above = [x, y, max(z+40., self.arm_pose[2])]
        if not self._unused_release_site(release):
            return None
        if not all(self.session.validate_target(pose, deadline) for pose in (release, above)):
            self.event('fixed_first_release_fallback', zone=zone, reason='firmware rejected release or approach')
            return None
        return release, above, polygon, support

    def _stack_stop_too_close(self, placement, zone, *, allow_retreat):
        if self.stack_clearance is None or zone not in ('B', 'C', 'D'):
            return False
        clearance = self.stack_clearance
        footprints = clearance.footprints(placement)
        distance = clearance.distance(footprints)
        if distance >= clearance.required_m:
            return False
        retreat = (clearance.retreat(footprints, clearance.required_m + clearance.correction_tolerance_m)
                   if allow_retreat and not self.collection_nudge_offered else None)
        if retreat is not None:
            self.collection_nudge_mm = -retreat * 1000.
            self.collection_nudge_offered = True
            self.stack_retreat_requested = True
        self.event('collection_stack_stop_clearance', zone=zone, footprint_distance_m=distance,
                   required_distance_m=clearance.required_m, retreat_m=retreat)
        return True

    def drop(self, zone, label, context, *, center=False, base_pose=None):
        if self.held!=context.object_id or self.held_label!=label:
            return ActionResult(context,Outcome.UNKNOWN,'placement does not match the held object')
        if self.release_payload_id != context.object_id:
            self.release_payload_id = context.object_id
            self.release_ik_cache.clear()
            self.third_layer_pending = False
            self.missed_release_xy.clear()
            self.collection_nudge_offered = False
            self.collection_view_search = False
        self.pending_collection_release = None
        self.collection_lift_staging = None
        self.collection_transfer_path = None
        self.collection_nudge_mm = None
        self.stack_retreat_requested = False
        slot=self.slots.get(zone,0)
        region=None;polygon=None;above=None
        landing_kind='collection'
        self.zone=zone
        fixed = (self._fixed_first_release(zone, label, base_pose, context.deadline)
                 if slot == 0 and not center else None)
        if center:
            plan = self._center_release(zone, label, context, base_pose)
            if plan is None:
                return ActionResult(context, Outcome.UNREACHABLE,
                                    'no reachable center release within the measured ' + zone + ' zone')
            release, above, polygon, support = plan
            landing_kind = 'center_fallback'
        elif fixed is not None:
            release, above, polygon, support = fixed
            self.event('fixed_first_release_plan', zone=zone, object_id=context.object_id,
                       base_pose=base_pose, release_mm=release, approach_mm=above, layer=1)
            landing_kind = 'fixed_first_release'
        elif self.geometry.values.get('placement_mode')=='visual_red_zone':
            search_stack = self.stack_clearance is not None and zone in ('B', 'C', 'D') and slot > 0
            stack_seen = False
            use_left = self.left_view_workflow(label)
            view_pose = (self.config['cake_left_view_pose_mm'] if use_left
                         else self.geometry.values.get('placement_view_pose_mm'))
            at_view = view_pose is not None and self.at_pose('placement_view', view_pose)
            approach_height = self.arm_pose[2]
            views = [None]
            if view_pose is not None and not at_view:
                views = [view_pose] if use_left else [None, view_pose]
            plan = None
            for view in views:
                if view is not None:
                    self.event('placement_view_retry', zone=zone, target_mm=view)
                    self.move('placement_view', view, context.deadline, loaded=True)
                view_started = time.monotonic()
                view_deadline = (min(context.deadline, view_started + 1.2)
                                 if self.collection_view_search else context.deadline)
                placement = self._observe_release_zone(zone, view_deadline)
                view_elapsed = time.monotonic() - view_started
                if placement is not None:
                    try:
                        self._placement_polygon(placement)
                        self.release_observation = (zone, context.object_id, placement)
                        if base_pose is not None:
                            self.collection_boundaries[zone] = (base_pose, placement)
                        if self._stack_stop_too_close(placement, zone, allow_retreat=True):
                            if self.collection_nudge_mm is None:
                                return ActionResult(context, Outcome.UNREACHABLE,
                                                    'observed block is too close to the chassis')
                            break
                        if search_stack:
                            complete_tops = [top for top in placement.get('visible_tops', ())
                                             if top.get('complete') is True]
                            if not self.stack_clearance.footprints({'visible_tops': complete_tops}):
                                continue
                            stack_seen = True
                        planning_started = time.monotonic()
                        check_stack = (zone in 'BCD' and slot > 0
                                       and self.config.get('collection_placement_mode') == 'adaptive')
                        plan = self._reachable_release(placement, label, approach_height,
                                                       context.deadline, stack_only=check_stack)
                        if check_stack and plan is None and self.collection_nudge_mm is None:
                            # A briefly clipped top cannot decide the placement for the whole stop.
                            fresh = self._observe_release_zone(
                                zone, min(context.deadline, time.monotonic()+.65))
                            if fresh is not None:
                                self._placement_polygon(fresh)
                                placement = fresh
                                self.release_observation = (zone, context.object_id, placement)
                                if base_pose is not None:
                                    self.collection_boundaries[zone] = (base_pose, placement)
                                self.event('stack_second_view', zone=zone, object_id=context.object_id)
                                if self._stack_stop_too_close(placement, zone, allow_retreat=True):
                                    if self.collection_nudge_mm is None:
                                        return ActionResult(context, Outcome.UNREACHABLE,
                                                            'observed block is too close to the chassis')
                                    break
                            plan = self._reachable_release(placement, label, approach_height,
                                                           context.deadline)
                        self.event('placement_plan_timing', zone=zone, view_seconds=view_elapsed,
                                   plan_seconds=time.monotonic()-planning_started, reachable=plan is not None)
                    except GeometryUnavailable as exc:
                        if search_stack and not stack_seen:
                            continue
                        outcome = (Outcome.THIRD_LAYER_UNREACHABLE if self.third_layer_pending
                                   else Outcome.UNREACHABLE)
                        return ActionResult(context, outcome, str(exc))
                    if plan is not None:
                        break
            if plan is None:
                if self.collection_nudge_mm is not None:
                    return ActionResult(context, Outcome.UNREACHABLE,
                                        'collection base adjustment required: ' + str(self.collection_nudge_mm))
                if search_stack and not stack_seen:
                    return ActionResult(context, Outcome.STACK_SUPPORT_NOT_VISIBLE,
                                        'no complete lower block in the stopped view')
                if self.third_layer_pending:
                    return ActionResult(context, Outcome.THIRD_LAYER_UNREACHABLE,
                                        'no reachable third-layer release path')
                if zone=='A' or not self.config.get('allow_transport_zone_fallback',False):
                    return ActionResult(context, Outcome.UNREACHABLE,
                                        'no observed reachable release in the destination red zone')
                try:release,region,support=self.geometry.transport_release(zone,label,slot)
                except GeometryUnavailable as exc:return ActionResult(context,Outcome.UNKNOWN,str(exc))
                landing_kind='transport'
                self.event('transport_fallback_plan',zone=zone,release_mm=release,recorded_region=region)
            else:
                release, above, polygon, support = plan
                self.event('visual_release_plan',zone=zone,release_mm=release,observed_region=placement)
        else:
            self.observed_after = time.monotonic()
            release=self.geometry.release(zone,label,slot)
            support=float(self.geometry.values.get('drop_support_z_mm',{}).get(zone,self.geometry.support_z))
        if polygon is not None:
            xs, ys = zip(*polygon)
            region = [min(xs), max(xs), min(ys), max(ys)]
        region=region or self.geometry.values.get('drop_regions_arm_mm',{}).get(zone)
        if (not isinstance(region, (list, tuple)) or len(region)!=4
                or not all(type(v) in (int, float) and math.isfinite(v) for v in region)
                or region[0]>=region[1] or region[2]>=region[3] or not math.isfinite(support)):
            return ActionResult(context,Outcome.UNREACHABLE,'no measured placement region for '+zone)
        if above is None:
            above=[release[0],release[1],max(release[2]+40.,self.arm_pose[2])]
            if not all(self.session.validate_target(point,context.deadline) for point in (release,above)):
                return ActionResult(context,Outcome.UNREACHABLE,'destination is outside the arm reach')
        if not self._unused_release_site(release):
            return ActionResult(context, Outcome.UNREACHABLE, 'release site already missed for this payload')
        self.active('place')
        pending = self.pending_collection_release
        elevated = center or (pending is not None and pending[1].layer > 1)
        transfer_path = self.collection_transfer_path
        missed_outcome = (Outcome.THIRD_LAYER_UNREACHABLE if self.third_layer_pending else Outcome.UNREACHABLE)
        try:
            if transfer_path is not None:
                phases = ('placement_stage','placement_lift') + ('placement_high_stage',)*(len(transfer_path)-2)
                for phase, pose in zip(phases,transfer_path):
                    if math.dist(self.arm_pose,pose) > 1.:
                        self.move(phase,pose,context.deadline,loaded=True,target_prevalidated=True)
            elif (zone in 'BCD' and self.config.get('collection_placement_mode') == 'adaptive'
                    and elevated and above[2] > self.arm_pose[2]):
                if (self.collection_lift_staging is not None
                        and math.dist(self.collection_lift_staging, self.arm_pose[:2]) > 1.):
                    self.move('placement_stage', [*self.collection_lift_staging, self.arm_pose[2]],
                              context.deadline, loaded=True, target_prevalidated=True)
                self.move('placement_lift', [*self.arm_pose[:2], above[2]], context.deadline,
                          loaded=True, target_prevalidated=True)
        except ArmTargetMissed as exc:
            self.event('placement_transfer_missed', zone=zone, object_id=context.object_id,
                       measured_pose_mm=self.arm_pose, reason=str(exc))
            return ActionResult(context, missed_outcome, 'arm stopped short of transfer; replan from measured pose')
        try:
            self.move('place_approach',above,context.deadline,loaded=True,target_prevalidated=True)
            self.move('release_height',release,context.deadline,loaded=True,target_prevalidated=True)
        except ArmTargetMissed as exc:
            self.arm_pose = exc.measured_xyz
            self.missed_release_xy.append(tuple(release[:2]))
            self.event('release_site_missed', zone=zone, object_id=context.object_id,
                       release_mm=release, measured_pose_mm=self.arm_pose, reason=str(exc))
            if transfer_path is not None:
                self.move('placement_retreat', above, context.deadline, loaded=True, target_prevalidated=True)
            elif above[2] > self.arm_pose[2]:
                if self._collection_lift_reachable(above[2], context.deadline):
                    self.move('placement_lift', [*self.arm_pose[:2], above[2]], context.deadline,
                              loaded=True, target_prevalidated=True)
                elif not self._retreat_via_release_approach(above,label,context):
                    raise RuntimeError('no reachable retreat from missed release') from exc
            return ActionResult(context, missed_outcome,
                                'arm stopped short of release; retry a different site')
        self.session.pump(False,deadline=context.deadline)
        try:
            self.move('withdraw',above,context.deadline,target_prevalidated=True)
            if transfer_path is not None:
                for pose in reversed(transfer_path[2:]):
                    self.move('withdraw_above',pose,context.deadline,target_prevalidated=True)
                self.move('withdraw_left_high',transfer_path[1],context.deadline,target_prevalidated=True)
        except RuntimeError:
            self._finish_release(zone, label, context, landing_kind,
                                 'pump-off confirmed before withdrawal fault; landing not verified')
            raise
        return self._finish_release(zone, label, context, landing_kind,
                                    'pump-off and withdrawal executed; landing not verified')

    def drop_in_place(self, zone, label, context, *, after_adjustment=False):
        if (not (self.third_layer_pending or (after_adjustment and zone in ('B','C','D')))
                or self.zone != zone or self.held != context.object_id
                or self.held_label != label):
            return ActionResult(context, Outcome.UNKNOWN, 'in-place release does not match the active payload')
        self.active('place')
        self.session.pump(False, deadline=context.deadline)
        landing_kind = 'collection_adjustment_in_place' if after_adjustment else 'third_layer_in_place'
        return self._finish_release(zone, label, context, landing_kind,
                                    'pump-off at current pose; landing not verified')

    def _finish_release(self, zone, label, context, landing_kind, evidence):
        slot = self.slots.get(zone, 0)
        self.last_release_label = label
        self.held=None;self.held_label='';self.selected_target=None
        self.payload_cup_from_center_mm = (0., 0.)
        self.travel_at_left = False
        self.zone=None
        self.slots[zone]=slot+1
        if self.pending_collection_release and self.config.get('collection_placement_mode') == 'stack':
            self.placement_history[zone].append(self.pending_collection_release[1])
        self.active('release_executed_unverified')
        self.event('release_unconfirmed', object_id=context.object_id, expected_zone=zone,
                   slot=slot, landing_kind=landing_kind, evidence=evidence)
        self.pending_collection_release = None
        self.release_observation = None
        return ActionResult(context, Outcome.RELEASED_UNCONFIRMED, evidence)

    def read_board(self, run_id, station):
        import cv2
        import rospy
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image
        from suat_mission.vision.board_recognition import BoardDecision
        from suat_mission.vision.mission_overlay import MissionOverlay, draw_board
        from suat_mission.vision.perception import OBJECTS
        from suat_mission.vision.template_matcher import TemplateMatcher

        start = rospy.Time.now().to_nsec()
        deadline = min(time.monotonic() + float(self.config.get('board_timeout', 12.)),
                       float(self.config.get('_deadline', float('inf'))))
        topic = self.config.get('board_image_topic', '/camera/color/image_raw')
        bridge = CvBridge()
        overlay = MissionOverlay('board', bridge, draw_board)
        directory = self.run / 'board' / station
        directory.mkdir(parents=True, exist_ok=True)
        zones = ('B', 'C', 'D')
        templates = {label: [cv2.imread(str(self.root/'src/suat_mission/assets/templates'/(label+'.png')))]
                     for label in OBJECTS}
        matcher = TemplateMatcher(templates, scales=[.45,.55,.65,.75,.85,.95,1.05,1.15,1.25])
        evidence = dict(run_id=run_id, station=station, direction_source='fixed_reference',
                        slot_order=list(zones), geometry_source='full_frame_icon_row')
        last_frame = None
        row = ()
        frames = 0
        while time.monotonic() < deadline and not row and frames < int(self.config.get('board_frames', 8)):
            self.ensure()
            try:
                msg = rospy.wait_for_message(topic, Image, timeout=max(.01, deadline-time.monotonic()))
            except rospy.ROSException:
                break
            stamp = msg.header.stamp.to_nsec()
            if stamp <= start:
                continue
            start = stamp
            image = bridge.imgmsg_to_cv2(msg, 'bgr8')
            frames += 1
            last_frame = msg, image, stamp
            row = matcher.match_board_icon_row(image)

        mapping = {icon.label: zone for icon, zone in zip(row, zones)}
        accepted = bool(mapping)
        reason = 'accepted' if accepted else 'board_not_read'
        if last_frame is not None:
            msg, image, stamp = last_frame
            image_file = directory / 'board_frame.png'
            cv2.imwrite(str(image_file), image)
            scores = {zone: [{'label': icon.label, 'score': icon.score,
                              'center_px': [icon.x, icon.y], 'size_px': [icon.width, icon.height]}]
                      for icon, zone in zip(row, zones)}
            evidence.update(image=str(image_file.relative_to(self.run)), stamp_ns=stamp,
                            slot_scores=scores, frames_examined=frames)
            overlay.render(msg, image, row, reason, mapping, save=directory / 'mission_overlay.png')
        self.event('board_result', accepted=accepted, reason=reason, mapping=mapping, **evidence)
        return BoardDecision(accepted, reason, mapping, evidence)

    def close(self):
        if self.active_pub is not None:
            self.active_pub.unregister();self.active_pub=None
        status = self.session.close() if self.session is not None else {}
        snapshot = self.run/'events.json.tmp'
        snapshot.write_text(json.dumps(self.events,ensure_ascii=False,indent=2),encoding='utf-8')
        snapshot.replace(self.run/'events.json')
        return status
