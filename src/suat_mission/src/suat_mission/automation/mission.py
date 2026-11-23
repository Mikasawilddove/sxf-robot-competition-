"""Competition state machine independent of ROS and the hardware transport."""
import time
import math
import uuid
import json
from dataclasses import dataclass, field
from functools import partial
from typing import Dict, Mapping, Sequence

from suat_mission.vision.perception import OBJECTS, select_target, vote_board
from suat_mission.contracts import ActionLedger, Outcome
from suat_mission.automation.world import ObjectState, WorldModel
from suat_mission.automation.scope import select_scope
from suat_mission.navigation.navigation_budget import NavigationBudget

PICKUP_FRAME_EXPIRED = 'pickup frame expired before motion'


class MissionError(RuntimeError):
    pass


class MissionDeadlineReached(MissionError):
    pass


class TransportClearanceUnavailable(MissionError):
    pass


class ActionFailure(MissionError):
    def __init__(self, result):
        self.result = result
        super().__init__('{} {}: {}'.format(result.context.action, result.outcome.value, result.evidence))


@dataclass
class MissionConfig:
    zones: Sequence[str] = ("B", "C", "D")
    sorting_points: Sequence[str] = ("Sorting_W",)
    cake_sorting_points: Sequence[str] = ()
    board_fallback_zone: str = 'D'
    max_board_read_cycles: int = 2
    board_votes: int = 3
    board_threshold: float = 0.6
    board_axis: str = 'x'
    board_reverse: bool = False
    target_threshold: float = 0.6
    target_thresholds: Mapping[str, float] = field(default_factory=dict)
    target_roi: object = None
    each_count: int = 3
    deadline_seconds: float = 600.0
    action_timeout: float = 60.0
    navigation_timeout: float = 60.0
    observation_max_age: float = 2.0
    mission_scope: str = 'full'
    max_pick_retries: int = 1
    max_base_alignments: int = 0
    finish_margin_seconds: float = 0.0
    initial_cycle_budget_seconds: float = 120.0  # Initial estimate, not measured evidence.
    allow_cake_degradation: bool = False
    max_cake_search_cycles: int = 2


@dataclass
class MissionReport:
    run_id: str = ''
    status: str = "not_started"
    delivered: Dict[str, int] = field(default_factory=lambda: {k: 0 for k in ("cake",) + OBJECTS})
    release_attempts: Dict[str, int] = field(default_factory=lambda: {k: 0 for k in ("cake",) + OBJECTS})
    board: Dict[str, str] = field(default_factory=dict)
    board_evidence: dict = field(default_factory=dict)
    events: list = field(default_factory=list)
    error: str = ""
    stop_error: str = ""
    actions: list = field(default_factory=list)
    objects: list = field(default_factory=list)
    skipped: list = field(default_factory=list)
    degraded: bool = False
    cycle_seconds: list = field(default_factory=list)
    handling_seconds: list = field(default_factory=list)
    phase: str = 'prepare'
    pickup_station: str = ''
    execution_completed: bool = False


class Mission:
    def __init__(self, robot, config=None, clock=time.monotonic, run_id=None, started_at=None, event_sink=None,
                 deadline=None):
        self.robot = robot
        self.config = config or MissionConfig()
        self.clock = clock
        self.report = MissionReport(run_id=run_id or uuid.uuid4().hex)
        self.end_time = None
        self.started_at = started_at
        self.event_sink = event_sink
        self.original_deadline = deadline
        self.ledger = ActionLedger(self.report.run_id, clock)
        self.world = WorldModel(clock, self.config.observation_max_age)
        self.attempts = {}
        self.retry_after_station = None
        self.pickup_candidates = ()

    def _action(self, action, function, *args, object_id='', navigation_deadline=None):
        self._check()
        now = self.clock()
        deadline = (NavigationBudget(self.config.navigation_timeout).deadline(now,self.end_time)
                    if action == 'navigate' else min(self.end_time,now+self.config.action_timeout))
        if navigation_deadline is not None:
            deadline = min(deadline,navigation_deadline)
        if deadline <= now:
            raise MissionError('navigation budget exhausted before another station')
        context = self.ledger.begin(action, deadline,
                                    object_id, self.world.version)
        result = function(*args, context=context)
        # Stop/deadline is checked before accepting even a correctly correlated result.
        self._check()
        result = self.ledger.finish(result)
        if result.outcome != Outcome.CONFIRMED:
            raise ActionFailure(result)
        return result

    def _event(self, text):
        self.report.events.append(text)
        if self.event_sink is not None:
            self.event_sink(text)
        self.robot.log(text)

    def _check(self):
        if self.clock() >= self.end_time:
            raise MissionDeadlineReached("competition deadline reached")
        if self.robot.is_stopped():
            raise MissionError("stop requested")

    def _nav(self, name, *, object_id='', navigation_deadline=None):
        self._check()
        self._event("navigate:" + name)
        self._action('navigate', self.robot.navigate, name, max(0.0, self.end_time - self.clock()),
                     object_id=object_id,navigation_deadline=navigation_deadline)
        self._check()

    def _navigate_with_replan(self, station, deadline, *, board=False, pickup=False, object_id=''):
        wait = getattr(self.robot, 'wait_for_navigation_replan', None)
        if object_id:
            wait_for_payload = getattr(self.robot, 'wait_for_transport_replan', None)
            wait = None if not callable(wait_for_payload) else lambda until: wait_for_payload(object_id, until)
        attempt = 0
        last_failure = None
        while self.clock() < deadline:
            try:
                self._nav(station, object_id=object_id, navigation_deadline=deadline)
                return
            except ActionFailure as exc:
                last_failure = exc
                observe_here = getattr(self.robot, 'can_observe_pickup_at_stopped_pose', None)
                if pickup and callable(observe_here) and observe_here(station):
                    self._event('pickup_observe_at_actual_stop:' + station)
                    return
                if exc.result.outcome != Outcome.UNREACHABLE:
                    raise
                read_here = getattr(self.robot, 'can_read_board_at_stopped_pose', None)
                if board and callable(read_here) and read_here():
                    self._event('board_read_from_stopped_pose:' + station)
                    return
                if not callable(wait) or self.clock() >= deadline:
                    raise
                if attempt >= 1:
                    self._event('navigation_switch_station_after_retry:' + station)
                    raise
                attempt += 1
                self._event('navigation_wait_stopped_snapshot:{}:{}'.format(station,attempt))
                if not wait(deadline):
                    raise
                self._event('navigation_replan_from_stop:{}:{}'.format(station,attempt))
        if last_failure is not None:
            self._event('navigation_station_window_exhausted:' + station)
            raise last_failure
        self._check()
        raise MissionDeadlineReached('competition deadline reached while navigating to ' + station)

    def _read_board(self, *, single_visit=False):
        station_selector = getattr(self.robot, 'board_stations', None)
        stations = station_selector() if callable(station_selector) else ('Classification_area',)
        reader = getattr(self.robot, 'read_board_mapping', None)
        attempts = []
        navigation_deadline = NavigationBudget(self.config.navigation_timeout).deadline(self.clock(),self.end_time)
        for station in stations:
            if self.clock() >= navigation_deadline:
                self._event('board_station_budget_exhausted')
                break
            self.report.phase = 'navigate_to_board'
            try:
                self._navigate_with_replan(station, navigation_deadline, board=True)
            except ActionFailure as exc:
                attempts.append({'station': station, 'status': exc.result.outcome.value,
                                 'evidence': exc.result.evidence})
                self.report.board_evidence = {'station_attempts': attempts}
                self._event('board_station_continue:{}:{}'.format(
                    station, exc.result.outcome.value))
                continue
            self.report.phase = 'read_board'
            if callable(getattr(self.robot, 'prepare_observation', None)):
                self.robot.prepare_observation('board')
            self._check()
            if callable(reader):
                args = {'station': station} if callable(station_selector) else {}
                try:
                    decision = reader(run_id=self.report.run_id, **args)
                except MissionError:
                    raise
                except Exception as exc:
                    reason = '{}:{}'.format(type(exc).__name__, exc)
                    attempts.append({'station': station, 'status': 'read_error',
                                     'evidence': reason})
                    self.report.board_evidence = {'station_attempts': attempts}
                    self._event('board_station_continue:{}:read_error'.format(station))
                    if single_visit:
                        break
                    continue
                self._check()
                attempts.append({'station': station, 'status': decision.reason})
                self.report.board_evidence = dict(decision.evidence, station=station, station_attempts=attempts)
                if decision.evidence.get('run_id') != self.report.run_id:
                    rejection = 'run_id_mismatch'
                else:
                    rejection = None if decision.accepted else decision.reason
                mapping = dict(decision.mapping)
            else:
                frames = self.robot.read_board_frames()
                self._check()
                try:
                    mapping = dict(vote_board(frames, self.config.zones, self.config.board_votes,
                                              self.config.board_threshold, axis=self.config.board_axis,
                                              reverse=self.config.board_reverse))
                except ValueError as exc:
                    mapping, rejection = {}, 'board_not_read: ' + str(exc)
                else:
                    rejection = None
            if rejection is None and (set(mapping) != set(OBJECTS) or set(mapping.values()) != {'B','C','D'}):
                rejection = 'incomplete_mapping'
            if rejection is not None:
                self._event('board_station_rejected:' + station + ':' + rejection)
                if single_visit:
                    break
                continue
            self.report.board = mapping
            self._event('board:' + str(self.report.board))
            return True
        self._event('board_unavailable:no_station_passed')
        return False

    def _transport(self, zone, object_id):
        self.report.phase = 'transport_to_zone'
        cycle = 0
        while self.clock() < self.end_time:
            deadline = NavigationBudget(self.config.navigation_timeout).deadline(self.clock(), self.end_time)
            try:
                self._navigate_with_replan('Collection_' + zone, deadline, object_id=object_id)
                return
            except ActionFailure as exc:
                if exc.result.outcome != Outcome.UNREACHABLE:
                    raise
                cycle += 1
                self._event('transport_continue:{}:{}:{}'.format(
                    zone, cycle, exc.result.outcome.value))
                self._check()
                time.sleep(min(.25, max(0., self.end_time-self.clock())))
        raise MissionDeadlineReached('competition deadline reached while transporting to ' + zone)

    def _navigate_to_pickup(self, waypoint, navigation_deadline):
        self.report.phase = 'navigate_to_pickup'
        try:
            self._navigate_with_replan(waypoint, navigation_deadline, pickup=True)
            return navigation_deadline
        except ActionFailure as exc:
            self._event('pickup_station_continue:{}:{}'.format(
                waypoint, exc.result.outcome.value))
            return None

    def _find_any(self, labels, stations=None):
        self.pickup_candidates = ()
        if stations is None:
            stations = list((self.config.cake_sorting_points or self.config.sorting_points)
                            if labels == {'cake'} else self.config.sorting_points)
            if self.retry_after_station in stations:
                index = stations.index(self.retry_after_station) + 1
                stations = stations[index:] + stations[:index]
        self.retry_after_station = None
        align = getattr(self.robot, 'align_pickup_view', None)
        if not callable(align):
            align = getattr(self.robot, 'align_cake_view', None)
        max_corrections = self.config.max_base_alignments if callable(align) else 0
        for waypoint in stations:
            navigation_deadline = NavigationBudget(self.config.navigation_timeout).deadline(self.clock(), self.end_time)
            corrections = max_corrections
            if self.clock() >= navigation_deadline:
                self._event('pickup_station_budget_exhausted')
                break
            arrival_deadline = self._navigate_to_pickup(waypoint, navigation_deadline)
            if arrival_deadline is None:
                continue
            navigation_deadline = arrival_deadline
            self.report.pickup_station = waypoint
            while True:
                self.report.phase = 'observe_objects'
                if callable(getattr(self.robot, 'prepare_observation', None)):
                    self.robot.prepare_observation('objects')
                self._check()
                try:
                    candidates = self._observe_pickup(labels)
                except TimeoutError as exc:
                    self._check()
                    self._event('pickup_observation_timeout:' + waypoint + ':' + str(exc))
                    break
                if candidates:
                    self.pickup_candidates = candidates
                    return candidates[0]
                self._check()
                self._event('pickup_station_no_target:' + waypoint)
                if corrections <= 0 or self.clock() >= navigation_deadline:
                    break
                corrections -= 1
                self.report.phase = 'align_pickup_view'
                try:
                    self._action('navigate', align, waypoint, navigation_deadline=navigation_deadline)
                except ActionFailure as exc:
                    self._event('pickup_view_continue:{}:{}:{}'.format(
                        waypoint, exc.result.outcome.value, exc.result.evidence))
                    break
                self._event('pickup_view_adjusted:' + waypoint)
        return None

    def _observe_pickup(self, labels):
        return next(self._pickup_candidate_batches(labels), ())

    def _pickup_candidate_batches(self, labels, rejected_ids=()):
        pickup_scenes = getattr(self.robot, 'pickup_scenes', None)
        scenes = pickup_scenes() if callable(pickup_scenes) else (self.robot.detect_objects(),)
        for scene in scenes:
            self._check()
            candidates = [d for d in self.world.observe(scene)
                          if d.label in labels and d.object_id not in rejected_ids
                          and d.graspable is not False and not d.occluded_by
                          and select_target([d], d.label,
                              self.config.target_thresholds.get(d.label, self.config.target_threshold),
                              self.config.target_roi) is not None]
            if not candidates:
                continue
            cost = getattr(self.robot, 'delivery_cost', None)
            if callable(cost) and 'cake' not in labels:
                candidates.sort(key=lambda d: (cost(d, self.report.board[d.label]), -d.score))
            else:
                candidates.sort(key=lambda d: -d.score)
            yield tuple(candidates)

    def _ready_for_pickup(self):
        method = getattr(self.robot, 'ready_for_pickup', None)
        if not callable(method):
            method = getattr(self.robot, 'empty_confirmed', None)
        return callable(method) and method() is True

    def _handling_fits(self):
        recent = self.report.handling_seconds[-3:]
        estimate = max(recent)*1.15 if recent else self.config.initial_cycle_budget_seconds
        return self.end_time-self.clock() >= estimate+self.config.finish_margin_seconds

    def _release_at_zone(self, zone, label, object_id):
        adjust = getattr(self.robot, 'adjust_collection', None)
        adjustment_used = False
        while True:
            repositioned = False
            for attempt in range(2):
                try:
                    return self._action('place', self.robot.drop, zone, label, object_id=object_id)
                except ActionFailure as exc:
                    if exc.result.outcome == Outcome.RELEASED_UNCONFIRMED:
                        return exc.result
                    if exc.result.outcome != Outcome.UNREACHABLE:
                        raise
                    evidence = exc.result.evidence
                    if (not adjustment_used and callable(adjust)
                            and evidence.startswith('collection base adjustment required: ')):
                        adjustment_used = True
                        distance_mm = float(evidence.partition(': ')[2])
                        self._event('placement_base_adjustment:' + zone)
                        try:
                            self._action('navigate', adjust, zone, distance_mm, object_id=object_id)
                        except ActionFailure as nav_failure:
                            if nav_failure.result.outcome != Outcome.UNREACHABLE:
                                raise
                            self._event('placement_base_adjustment_unavailable:' + zone)
                            if nav_failure.result.evidence.startswith('{'):
                                if json.loads(nav_failure.result.evidence).get('motion_goal_sent'):
                                    self._transport(zone, object_id)
                                    repositioned = True
                                    break
                        else:
                            repositioned = True
                            break
                    if not attempt:
                        self._event('retry:placement_observation:' + zone)
            if repositioned:
                continue
            fallback = getattr(self.robot, 'drop_center', None)
            if callable(fallback):
                self._event('placement_center_fallback:' + zone)
                try:
                    return self._action('place', fallback, zone, label, object_id=object_id)
                except ActionFailure as exc:
                    if exc.result.outcome == Outcome.RELEASED_UNCONFIRMED:
                        return exc.result
                    if exc.result.outcome != Outcome.UNREACHABLE:
                        raise
            # A missing release path only delays this operation. Keep the
            # object and destination and try fresh geometry within race time.
            self._event('retry:placement_path_unavailable:' + zone)
            self._check()
            time.sleep(min(.25, max(0., self.end_time-self.clock())))

    def _deliver(self, label, zone, target=None, cycle_started=None, available_labels=None):
        began = self.clock() if cycle_started is None else cycle_started
        target = target or self._find_any({label})
        if target is None:
            self._event("not_found:" + label)
            return False
        # Exhaust eligible candidates at this stopped pose before moving the base.
        eligible = {label} if available_labels is None else available_labels
        alternatives = tuple(d for d in self.pickup_candidates
                             if d.label in eligible and d.object_id != target.object_id)
        self.pickup_candidates = ()
        handling_started = self.clock()
        self.report.phase = 'pick'
        held_state = ObjectState.HELD_CONFIRMED
        candidates = [target, *alternatives]
        candidate_index = 0
        alignment_attempts = 0
        align = getattr(self.robot, 'align_pickup_view', None)
        rejected_ids = set()
        fresh_batches = None
        correction = None
        picked = False
        while candidate_index < len(candidates):
            candidate = candidates[candidate_index]
            self._check()
            self.world.reserve(candidate.object_id)
            self._event("pick:" + candidate.label)
            try:
                result = self._action('pick', self.robot.pick, candidate, candidate.label, object_id=candidate.object_id)
            except ActionFailure as exc:
                if exc.result.outcome == Outcome.ACQUIRED_UNCONFIRMED:
                    target = candidate
                    result = exc.result
                    held_state = ObjectState.HELD_UNCERTAIN
                    self.world.uncertain(candidate.object_id, exc.result.evidence)
                    self._event('continue:pickup_executed_unverified:' + candidate.object_id)
                    picked = True
                    break
                outcome = exc.result.outcome
                if outcome not in (Outcome.NOT_ACQUIRED, Outcome.UNREACHABLE):
                    if not self._ready_for_pickup():
                        self.world.uncertain(candidate.object_id, exc.result.evidence)
                        raise
                    self.world.release_empty(candidate.object_id, exc.result.evidence)
                    break
                if outcome == Outcome.NOT_ACQUIRED:
                    self.attempts[candidate.object_id] = self.attempts.get(candidate.object_id, 0)+1
                exhausted = self.attempts.get(candidate.object_id, 0) > self.config.max_pick_retries
                self.world.release_empty(candidate.object_id, exc.result.evidence, blocked=exhausted)
                if exhausted:
                    self.report.skipped.append({'object_id':candidate.object_id, 'label':candidate.label,
                                                'reason':exc.result.evidence})
                self._event(('skip:' if exhausted else 'reobserve:')+candidate.object_id)
                if outcome == Outcome.NOT_ACQUIRED:
                    if not self._ready_for_pickup():
                        break
                    rejected_ids.add(candidate.object_id)
                    correction = None
                    candidate_index = len(candidates) - 1  # Contact may have changed the scene.
                elif exc.result.evidence == PICKUP_FRAME_EXPIRED:
                    candidate_index = len(candidates) - 1
                else:
                    rejected_ids.add(candidate.object_id)
                    if exc.result.evidence.startswith('pickup base adjustment required:'):
                        suggestion = json.loads(exc.result.evidence.partition(':')[2])
                        if correction is None or suggestion['distance_mm'] < correction['distance_mm']:
                            correction = suggestion
            except Exception as exc:
                self.world.uncertain(candidate.object_id, str(exc))
                raise
            else:
                target = candidate
                picked = True
                break
            candidate_index += 1
            if candidate_index < len(candidates):
                continue

            if (available_labels is not None or outcome == Outcome.NOT_ACQUIRED) and self._ready_for_pickup():
                if fresh_batches is None:
                    self._event('pickup_reobserve_at_same_stop:' + self.report.pickup_station)
                    fresh_batches = self._pickup_candidate_batches(eligible, rejected_ids)
                try:
                    candidates = next(fresh_batches, ())
                except TimeoutError:
                    candidates = ()
                if candidates:
                    candidate_index = 0
                    continue

            if (correction is None or not callable(align) or not self.report.pickup_station
                    or alignment_attempts >= self.config.max_base_alignments):
                break
            alignment_attempts += 1
            self.report.phase = 'align_visible_pickup'
            navigation_deadline = NavigationBudget(
                self.config.navigation_timeout).deadline(self.clock(), self.end_time)
            try:
                self._action('navigate', partial(align, adjustment=correction), self.report.pickup_station,
                             navigation_deadline=navigation_deadline)
            except ActionFailure as exc:
                self._event('pickup_view_continue:{}:{}:{}'.format(
                    self.report.pickup_station, exc.result.outcome.value, exc.result.evidence))
                break
            if callable(getattr(self.robot, 'prepare_observation', None)):
                self.robot.prepare_observation('objects')
            self._event('pickup_view_adjusted_for_visible_target:' + self.report.pickup_station)
            try:
                candidates = self._observe_pickup(eligible)
            except TimeoutError:
                candidates = ()
            candidate_index = 0
            correction = None
            fresh_batches = None
            rejected_ids.clear()
        if not picked:
            self.retry_after_station = self.report.pickup_station
            return False
        if available_labels is not None:
            label = target.label
            zone = self.report.board[label]
        try:
            if held_state == ObjectState.HELD_CONFIRMED:
                self.world.transition(target.object_id, ObjectState.RESERVED, held_state,
                                      result.evidence)
            self._transport(zone, target.object_id)
            self._check()
            self.report.phase = 'place'
            self._event("drop:" + label + ":" + zone)
            result = self._release_at_zone(zone, label, target.object_id)
        except Exception as exc:
            self.world.uncertain(target.object_id, str(exc))
            raise
        confirmed = result.outcome == Outcome.CONFIRMED
        released = result.outcome in (Outcome.CONFIRMED, Outcome.RELEASED_UNCONFIRMED)
        if released:
            self.report.release_attempts[label] += 1
        self.world.transition(target.object_id, held_state,
                              ObjectState.PLACED_CONFIRMED if confirmed else ObjectState.RELEASE_ATTEMPTED,
                              result.evidence, zone)
        if confirmed:
            self.report.delivered[label] += 1
        else:
            self.report.skipped.append({'object_id': target.object_id, 'label': label,
                                        'reason': result.evidence})
            self._event('release_unscored:' + target.object_id)
        stow = getattr(self.robot, 'stow_after_placement', None)
        if callable(stow):
            self._check()
            self.report.phase = ('stow_after_confirmed_placement' if confirmed else 'stow_after_release')
            stow(min(self.end_time, self.clock() + self.config.action_timeout))
        finished = self.clock()
        self.report.handling_seconds.append(finished - handling_started)
        self.report.cycle_seconds.append(finished - began)
        # A completed pump-off release advances the timed mission even when the
        # camera cannot score the landing.  The delivered counter remains tied
        # to independent landing evidence.
        return released

    def run(self):
        if self.report.status != "not_started":
            raise RuntimeError("mission instances are single-use")
        self.end_time = (self.original_deadline if self.original_deadline is not None else
                         (self.clock() if self.started_at is None else self.started_at) + self.config.deadline_seconds)
        self.report.status = "running"
        try:
            if type(self.end_time) not in (int, float) or not math.isfinite(self.end_time):
                raise ValueError('invalid original competition deadline')
            if (not all(math.isfinite(v) and v > 0 for v in
                        (self.config.deadline_seconds, self.config.action_timeout, self.config.observation_max_age))
                    or type(self.config.each_count) is not int or self.config.each_count < 0
                    or type(self.config.board_votes) is not int or self.config.board_votes < 1):
                raise ValueError("invalid mission timeout, count or board vote threshold")
            if any(label not in ("cake",) + OBJECTS or not 0 <= float(value) <= 1
                   for label, value in self.config.target_thresholds.items()):
                raise ValueError("invalid per-class target threshold")
            if (type(self.config.max_pick_retries) is not int or self.config.max_pick_retries < 0
                    or type(self.config.max_cake_search_cycles) is not int
                    or self.config.max_cake_search_cycles < 1
                    or type(self.config.max_board_read_cycles) is not int
                    or self.config.max_board_read_cycles < 1
                    or self.config.board_fallback_zone not in ('B', 'C', 'D')
                    or not math.isfinite(self.config.finish_margin_seconds) or self.config.finish_margin_seconds < 0
                    or not math.isfinite(self.config.initial_cycle_budget_seconds)
                    or self.config.initial_cycle_budget_seconds <= 0):
                raise ValueError('invalid retry or cycle-budget configuration')
            scope = select_scope(self.config.mission_scope, self.config.sorting_points)
            if hasattr(self.robot, 'set_deadline'):
                self.robot.set_deadline(self.end_time)
            self._check()
            board_ready = self._read_board()
            board_read_cycles = 1
            if not board_ready:
                self.report.degraded = True
                self._event('continue:cake_destination_is_A')
            cake_released = False
            cake_degraded = False
            cake_search_cycle = 0
            cake_stations = self.config.cake_sorting_points or self.config.sorting_points
            while not cake_released:
                self._check()
                for station in cake_stations:
                    cake = self._find_any({'cake'}, stations=(station,))
                    if cake is not None and self._deliver('cake', 'A', target=cake):
                        cake_released = True
                        break
                if cake_released:
                    break
                cake_search_cycle += 1
                self._event('retry:cake_not_visible_or_graspable:' + str(cake_search_cycle))
                if (self.config.allow_cake_degradation
                        and cake_search_cycle >= self.config.max_cake_search_cycles
                        and self._ready_for_pickup()):
                    cake_degraded = True
                    self.report.degraded = True
                    self._event('continue:cake_unavailable_ready_for_next_pick')
                    break
            self.retry_after_station = None
            while (scope.regular_labels and not board_ready
                   and board_read_cycles < self.config.max_board_read_cycles):
                self._check()
                board_ready = self._read_board()
                board_read_cycles += 1
                if not board_ready:
                    self._event('retry:classification_mapping_unavailable')
            if scope.regular_labels and not board_ready:
                fallback = self.config.board_fallback_zone
                self.report.board = {label: fallback for label in OBJECTS}
                self.report.board_evidence = dict(
                    self.report.board_evidence,
                    fallback='all_ordinary_to_' + fallback,
                    board_read_cycles=board_read_cycles)
                self.report.degraded = True
                board_ready = True
                self._event('continue:board_unavailable_all_ordinary_to_' + fallback)
            while scope.regular_labels and board_ready:
                self._check()
                labels = {label for label in scope.regular_labels
                          if self.report.release_attempts[label] < self.config.each_count}
                if not labels:
                    break
                began = self.clock()
                target = self._find_any(labels)
                if target is None:
                    self._event('retry:no_remaining_visible_graspable_target')
                    continue
                self._deliver(target.label, self.report.board[target.label], target=target,
                              cycle_started=began, available_labels=labels)
            regular_complete = (board_ready and all(
                self.report.delivered[label] == self.config.each_count
                for label in scope.regular_labels))
            self.report.status = ('completed' if self.report.delivered['cake'] and regular_complete else 'partial')
            self.report.execution_completed = bool(cake_released and all(
                self.report.release_attempts[label] == self.config.each_count for label in scope.regular_labels))
            if cake_degraded and regular_complete:
                self.report.error = 'cake unavailable; nine ordinary blocks completed'
            self.report.phase = 'finished'
        except TransportClearanceUnavailable as exc:
            self.report.status = 'partial'
            self.report.error = str(exc)
            self._event('finish:transport_waiting_clearance')
        except MissionDeadlineReached as exc:
            self.report.status = 'partial'
            self.report.error = str(exc)
            self._event('finish:competition_deadline')
        except (MissionError, ValueError) as exc:
            self.report.status = "aborted"
            self.report.error = str(exc)
            self._event("abort:" + str(exc))
        except Exception as exc:
            self.report.status = "aborted"
            self.report.error = "unexpected {}: {}".format(type(exc).__name__, exc)
            self._event("abort:" + self.report.error)
        finally:
            self.ledger.cancel(self.report.error or self.report.status)
            self.report.actions = list(self.ledger.records)
            self.report.objects = self.world.snapshot()
            try:
                self.robot.stop_motion()
            except Exception as exc:
                self.report.stop_error = str(exc)
                self.report.error = self.report.error or 'stopping failed: ' + self.report.stop_error
                self.report.status = 'aborted'
                self._event('stop_error:' + self.report.stop_error)
        return self.report
