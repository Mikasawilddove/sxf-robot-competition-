"""Competition state machine independent of ROS and the hardware transport."""
import time
import math
import uuid
import json
from statistics import median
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
        self.pickup_station_results = {}
        self.exhausted_pickup_stations = set()
        self.pickup_rescan_release_count = 0
        self.pickup_station_inventory = {}
        self.pickup_candidates = ()
        self.ordinary_cycle_seconds = []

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
        now = self.clock()
        deadline = navigation_deadline if navigation_deadline is not None else (
            NavigationBudget(self.config.navigation_timeout).deadline(now, self.end_time))
        self._action('navigate', self.robot.navigate, name, max(0.0, deadline - now),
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

    def _remember_pickup_station(self, station, outcome):
        if station:
            self.pickup_station_results[station] = outcome
            if outcome != 'reachable':
                self.exhausted_pickup_stations.add(station)
                self.pickup_station_inventory.pop(station, None)
            self._event('pickup_station_result:{}:{}'.format(station, outcome))

    def _ordinary_station_order(self, stations, labels):
        costs = getattr(self.robot, 'pickup_station_costs', None)
        zones = {label: self.report.board[label] for label in sorted(labels)}
        inventories = {name: self.pickup_station_inventory.get(name) for name in stations}
        estimates = costs(stations, zones, inventories) if callable(costs) else {}
        def priority(name):
            result = self.pickup_station_results.get(name, 'unknown')
            inventory = inventories[name]
            if inventory is None:
                rank = 1 if result in ('unknown', 'reachable') else 3
            elif inventory[0] & labels:
                rank = 0
            elif inventory[1] & labels:
                rank = 2
            else:
                rank = 3
            return rank, estimates.get(name, math.inf)
        return sorted(stations, key=priority)

    def _find_any(self, labels, stations=None):
        self.pickup_candidates = ()
        ordinary = labels != {'cake'}
        last_block = ordinary and sum(max(0, self.config.each_count-self.report.release_attempts[kind])
                                      for kind in OBJECTS) == 1
        if stations is None:
            stations = list((self.config.cake_sorting_points or self.config.sorting_points)
                            if not ordinary else self.config.sorting_points)
            if ordinary:
                stations = self._ordinary_station_order(
                    [name for name in stations if name not in self.exhausted_pickup_stations], labels)
            elif self.retry_after_station in stations:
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
            preferred_id = None
            if self.clock() >= navigation_deadline:
                self._event('pickup_station_budget_exhausted')
                break
            arrival_deadline = self._navigate_to_pickup(waypoint, navigation_deadline)
            if arrival_deadline is None:
                if ordinary:
                    self._remember_pickup_station(waypoint, 'arrival_unavailable')
                continue
            navigation_deadline = arrival_deadline
            self.report.pickup_station = waypoint
            while True:
                self._check()
                self.report.phase = 'observe_objects'
                if callable(getattr(self.robot, 'prepare_observation', None)):
                    self.robot.prepare_observation('objects')
                self._check()
                try:
                    candidates = self._observe_pickup(labels, preferred_id=preferred_id)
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
                    recover = align
                    if ordinary and callable(getattr(self.robot, 'align_pickup_view', None)):
                        recover = partial(align, ordinary_labels=labels,
                                          excluded_ids=self._unavailable_pickup_ids(),
                                          allow_floor_probe=not last_block)
                        if last_block:
                            recover = partial(recover, last_block=True)
                    result = self._action('navigate', recover, waypoint, navigation_deadline=navigation_deadline)
                except ActionFailure as exc:
                    self._event('pickup_view_continue:{}:{}:{}'.format(
                        waypoint, exc.result.outcome.value, exc.result.evidence))
                    break
                moved, preferred_id = self._pickup_view_change(result)
                if ordinary and not moved:
                    self._event('pickup_view_reobserved:' + waypoint)
                else:
                    self._event('pickup_view_adjusted:' + waypoint)
            if ordinary:
                self._remember_pickup_station(waypoint, 'no_reachable_target')
        return None

    def _unavailable_pickup_ids(self):
        return {key for key,value in self.world.objects.items() if value.state != ObjectState.LOCALIZED}

    @staticmethod
    def _pickup_view_change(result):
        report = json.loads(result.evidence) if result.evidence.startswith('{') else {}
        start = (report.get('plan') or {}).get('start_pose')
        end = report.get('actual_pose')
        advanced = bool(report.get('motion_goal_sent') and start and end
                        and math.dist(start[:2], end[:2]) >= .005)
        return advanced, report.get('pickup_target_id')

    def _observe_pickup(self, labels, rejected_ids=(), preferred_id=None):
        return next(self._pickup_candidate_batches(labels, rejected_ids, preferred_id), ())

    def _pickup_candidate_batches(self, labels, rejected_ids=(), preferred_id=None):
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
            if preferred_id is not None:
                candidates.sort(key=lambda d: d.object_id != preferred_id)
            yield tuple(candidates)

    def _ready_for_pickup(self):
        method = getattr(self.robot, 'ready_for_pickup', None)
        if not callable(method):
            method = getattr(self.robot, 'empty_confirmed', None)
        return callable(method) and method() is True

    def _handling_fits(self, *, at_pickup=False):
        recent = (self.report.handling_seconds if at_pickup else self.ordinary_cycle_seconds)[-3:]
        estimate = median(recent)*1.10 if recent else self.config.initial_cycle_budget_seconds
        return self.end_time-self.clock() >= estimate+self.config.finish_margin_seconds

    def _release_at_zone(self, zone, label, object_id):
        adjust = getattr(self.robot, 'adjust_collection', None)
        search_view = getattr(self.robot, 'search_collection_view', None)
        view_steps = iter(range(3))
        adjustment_used = False
        failed_rounds = 0
        third_layer_failures = 0
        while True:
            repositioned = False
            for attempt in range(2):
                try:
                    return self._action('place', self.robot.drop, zone, label, object_id=object_id)
                except ActionFailure as exc:
                    if exc.result.outcome == Outcome.RELEASED_UNCONFIRMED:
                        return exc.result
                    if exc.result.outcome == Outcome.STACK_SUPPORT_NOT_VISIBLE and callable(search_view):
                        step = next(view_steps, None)
                        if step is not None:
                            self._event('placement_search_view:' + zone + ':' + str(step + 1))
                            try:
                                self._action('navigate', search_view, zone, step, object_id=object_id)
                            except ActionFailure as nav_failure:
                                if nav_failure.result.outcome != Outcome.UNREACHABLE:
                                    raise
                            else:
                                repositioned = True
                                break
                        self._event('placement_search_fallback:' + zone)
                        return self._release_in_place(zone, label, object_id, after_adjustment=True)
                    if exc.result.outcome not in (Outcome.UNREACHABLE, Outcome.THIRD_LAYER_UNREACHABLE):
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
                                nav = json.loads(nav_failure.result.evidence)
                                if nav.get('motion_goal_sent') and not nav.get('placement_view_valid'):
                                    # Make one bounded plan from the actual stop.
                                    # Transport's usual wait-for-clear loop cannot
                                    # resolve a failed local correction at a zone.
                                    until = min(self.end_time, self.clock() + NavigationBudget().align)
                                    self._nav('Collection_' + zone, object_id=object_id,
                                              navigation_deadline=until)
                        repositioned = True
                        break
                    if adjustment_used:
                        return self._release_in_place(zone, label, object_id, after_adjustment=True)
                    if third_layer_failures or exc.result.outcome == Outcome.THIRD_LAYER_UNREACHABLE:
                        third_layer_failures += 1
                        if third_layer_failures == 3:
                            return self._release_in_place(zone, label, object_id)
                        self._event('retry:placement_third_layer:' + zone)
                        continue
                    if not attempt:
                        self._event('retry:placement_observation:' + zone)
            if repositioned:
                failed_rounds = 0
                third_layer_failures = 0
                continue
            if third_layer_failures:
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
            # Allow fresh observations to recover a missed site, even in manual-stop mode.
            failed_rounds += 1
            if failed_rounds == 3:
                self._event('placement_recovery_required:' + zone)
                raise MissionError('placement recovery required: no safe release path in ' + zone)
            self._event('retry:placement_path_unavailable:' + zone)
            self._check()
            time.sleep(min(.25, max(0., self.end_time-self.clock())))

    def _release_in_place(self, zone, label, object_id, *, after_adjustment=False):
        stage = 'placement_adjustment_pump_only:' if after_adjustment else 'placement_third_layer_pump_only:'
        self._event(stage + zone)
        release = self.robot.drop_in_place
        if after_adjustment:
            release = partial(release, after_adjustment=True)
        try:
            return self._action('place', release, zone, label, object_id=object_id)
        except ActionFailure as exc:
            if exc.result.outcome == Outcome.RELEASED_UNCONFIRMED:
                return exc.result
            raise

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
        retry_id = None
        correction = None
        picked = False
        preview_delivery = getattr(self.robot, 'prepare_delivery_route', None)
        while candidate_index < len(candidates):
            candidate = candidates[candidate_index]
            self._check()
            if callable(preview_delivery):
                destination = zone if available_labels is None else self.report.board[candidate.label]
                route_ready = preview_delivery(destination, candidate.label,
                                               min(self.end_time, self.clock() + self.config.action_timeout))
                if route_ready is False:
                    self._event('pickup_deferred_blocked_departure:' + candidate.object_id)
                    rejected_ids.add(candidate.object_id)
                    candidate_index += 1
                    continue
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
                frame_expired = exc.result.evidence == PICKUP_FRAME_EXPIRED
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
                    if exhausted:
                        rejected_ids.add(candidate.object_id)
                    retry_id = None if exhausted else candidate.object_id
                    fresh_batches = None  # Capture again after retracting from the object.
                    correction = None
                    candidate_index = len(candidates) - 1  # Contact may have changed the scene.
                elif frame_expired:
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

            if ((available_labels is not None and (correction is None or frame_expired))
                    or outcome == Outcome.NOT_ACQUIRED) and self._ready_for_pickup():
                if fresh_batches is None:
                    self._event('pickup_reobserve_at_same_stop:' + self.report.pickup_station)
                    fresh_batches = self._pickup_candidate_batches(eligible, rejected_ids, preferred_id=retry_id)
                try:
                    candidates = next(fresh_batches, ())
                except TimeoutError:
                    candidates = ()
                if candidates:
                    candidate_index = 0
                    continue

            ordinary = available_labels is not None
            if ((correction is None and not ordinary) or not callable(align) or not self.report.pickup_station
                    or alignment_attempts >= self.config.max_base_alignments):
                break
            alignment_attempts += 1
            self.report.phase = 'align_visible_pickup'
            navigation_deadline = NavigationBudget(
                self.config.navigation_timeout).deadline(self.clock(), self.end_time)
            try:
                recover = (partial(align, ordinary_labels=eligible, excluded_ids=self._unavailable_pickup_ids(),
                                   rejected_at_stop=rejected_ids)
                           if ordinary else partial(align, adjustment=correction))
                recovered = self._action('navigate', recover, self.report.pickup_station,
                                         navigation_deadline=navigation_deadline)
            except ActionFailure as exc:
                self._event('pickup_view_continue:{}:{}:{}'.format(
                    self.report.pickup_station, exc.result.outcome.value, exc.result.evidence))
                break
            self._check()
            if callable(getattr(self.robot, 'prepare_observation', None)):
                self.robot.prepare_observation('objects')
            moved, preferred_id = self._pickup_view_change(recovered)
            if moved or not ordinary:
                rejected_ids.clear()
                self._event('pickup_view_adjusted_for_visible_target:' + self.report.pickup_station)
            else:
                self._event('pickup_view_reobserved:' + self.report.pickup_station)
            try:
                candidates = self._observe_pickup(eligible, rejected_ids, preferred_id)
            except TimeoutError:
                candidates = ()
            candidate_index = 0
            correction = None
            fresh_batches = None
        if not picked:
            if available_labels is None:
                self.retry_after_station = self.report.pickup_station
            else:
                self._remember_pickup_station(self.report.pickup_station, 'no_reachable_target')
            return False
        if available_labels is not None:
            label = target.label
            zone = self.report.board[label]
            station = self.report.pickup_station
            inventory = getattr(self.robot, 'remaining_pickup_labels', None)
            labels_left = (inventory(available_labels, self._unavailable_pickup_ids())
                           if callable(inventory) else None)
            if labels_left is not None:
                self.pickup_station_inventory[station] = labels_left
                self._event('pickup_inventory:{}:reachable={}:adjustable={}'.format(
                    station, ','.join(sorted(labels_left[0])), ','.join(sorted(labels_left[1]))))
            else:
                self.pickup_station_inventory.pop(station, None)
            self._remember_pickup_station(station, 'reachable')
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
        retreat = getattr(self.robot, 'retreat_after_placement', None)
        if released and callable(retreat) and retreat(zone):
            self.report.phase = 'retreat_after_release'
            self._event('collection_reverse_after_release:' + zone)
            try:
                self._action('navigate', self.robot.reverse_after_placement, zone, object_id=target.object_id)
            except ActionFailure as exc:
                alternate = getattr(self.robot,'can_depart_with_fixed_arm',None)
                if exc.result.outcome != Outcome.UNREACHABLE or not callable(alternate) or not alternate():
                    raise
                self._event('collection_depart_with_fixed_arm:' + zone)
        stow = getattr(self.robot, 'stow_after_placement', None)
        if callable(stow):
            self._check()
            preview = getattr(self.robot, 'prepare_next_pickup_route', None)
            next_pool = available_labels
            if next_pool is None:
                next_pool = self.report.board if self.config.mission_scope == 'full' else ()
            next_labels = {kind for kind in next_pool
                           if self.report.release_attempts[kind] < self.config.each_count}
            defer = getattr(self.robot, 'defer_stow_after_placement', None)
            stations = []
            if released and next_labels and (callable(preview) or callable(defer)):
                stations = self._ordinary_station_order(
                    [name for name in self.config.sorting_points if name not in self.exhausted_pickup_stations],
                    next_labels)
                if stations and callable(preview):
                    preview(stations[0], min(self.end_time, self.clock() + self.config.action_timeout))
            self.report.phase = ('stow_after_confirmed_placement' if confirmed else 'stow_after_release')
            if not (stations and callable(defer) and defer()):
                stow(min(self.end_time, self.clock() + self.config.action_timeout))
        finished = self.clock()
        self.report.handling_seconds.append(finished - handling_started)
        self.report.cycle_seconds.append(finished - began)
        if available_labels is not None:
            self.ordinary_cycle_seconds.append(finished - began)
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
            if (type(self.end_time) not in (int, float)
                    or math.isnan(self.end_time) or self.end_time == -math.inf):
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
                if not self._handling_fits():
                    self._event('finish:ordinary_cycle_would_exceed_match_budget')
                    break
                began = self.clock()
                target = self._find_any(labels)
                if target is None:
                    release_count = sum(self.report.release_attempts.values())
                    if self.exhausted_pickup_stations and release_count > self.pickup_rescan_release_count:
                        self.pickup_rescan_release_count = release_count
                        self.exhausted_pickup_stations.clear()
                        self._event('retry:pickup_stations_after_field_progress')
                        continue
                    self._event('finish:no_reachable_target_on_remaining_stations')
                    self.report.error = 'no reachable remaining block after checking the available pickup stations'
                    break
                if not self._handling_fits(at_pickup=True):
                    self._event('finish:pickup_and_delivery_would_exceed_match_budget')
                    break
                self._deliver(target.label, self.report.board[target.label], target=target,
                              cycle_started=began, available_labels=labels)
            regular_complete = (board_ready and all(
                self.report.delivered[label] == self.config.each_count
                for label in scope.regular_labels))
            self.report.status = ('completed' if self.report.delivered['cake'] and regular_complete else 'partial')
            self.report.execution_completed = bool(cake_released and all(
                self.report.release_attempts[label] == self.config.each_count for label in scope.regular_labels))
            if cake_degraded and regular_complete:
                self.report.error = ('cake unavailable; nine ordinary blocks completed'
                                     if scope.regular_labels else 'cake unavailable')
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
