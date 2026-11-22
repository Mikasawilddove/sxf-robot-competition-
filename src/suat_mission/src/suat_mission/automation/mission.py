"""Competition state machine independent of ROS and the hardware transport."""
import time
import math
import uuid
from dataclasses import dataclass, field
from typing import Dict, Mapping, Sequence

from suat_mission.vision.perception import OBJECTS, select_target, vote_board
from suat_mission.contracts import ActionLedger, Outcome
from suat_mission.automation.world import ObjectState, WorldModel
from suat_mission.automation.scope import select_scope
from suat_mission.navigation.navigation_budget import NavigationBudget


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
    cake_view_alignment: bool = False
    finish_margin_seconds: float = 0.0
    initial_cycle_budget_seconds: float = 120.0  # Initial estimate, not measured evidence.
    allow_cake_degradation: bool = True


@dataclass
class MissionReport:
    run_id: str = ''
    status: str = "not_started"
    delivered: Dict[str, int] = field(default_factory=lambda: {k: 0 for k in ("cake",) + OBJECTS})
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

    def _navigate_with_replan(self, station, deadline, *, board=False, object_id=''):
        wait = getattr(self.robot, 'wait_for_navigation_replan', None)
        if object_id:
            wait_for_payload = getattr(self.robot, 'wait_for_transport_replan', None)
            wait = None if not callable(wait_for_payload) else lambda until: wait_for_payload(object_id, until)
        for attempt in range(3):
            try:
                self._nav(station, object_id=object_id, navigation_deadline=deadline)
                return
            except ActionFailure as exc:
                if exc.result.outcome != Outcome.UNREACHABLE:
                    raise
                read_here = getattr(self.robot, 'can_read_board_at_stopped_pose', None)
                if board and callable(read_here) and read_here():
                    self._event('board_read_from_stopped_pose:' + station)
                    return
                if attempt == 2 or not callable(wait) or self.clock() >= deadline:
                    raise
                self._event('navigation_wait_stopped_snapshot:' + station)
                if not wait(deadline):
                    raise
                self._event('navigation_replan_from_stop:' + station)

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
                if exc.result.outcome != Outcome.UNREACHABLE:
                    raise
                attempts.append({'station': station, 'status': 'unreachable'})
                self.report.board_evidence = {'station_attempts': attempts}
                self._event('board_station_unreachable:' + station)
                continue
            self.report.phase = 'read_board'
            if callable(getattr(self.robot, 'prepare_observation', None)):
                self.robot.prepare_observation('board')
            self._check()
            if callable(reader):
                args = {'station': station} if callable(station_selector) else {}
                decision = reader(run_id=self.report.run_id, **args)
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
                mapping = dict(vote_board(frames, self.config.zones, self.config.board_votes,
                                          self.config.board_threshold, axis=self.config.board_axis,
                                          reverse=self.config.board_reverse))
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
        deadline = NavigationBudget(self.config.navigation_timeout).deadline(self.clock(), self.end_time)
        self.report.phase = 'transport_to_zone'
        try:
            self._navigate_with_replan('Collection_' + zone, deadline, object_id=object_id)
        except ActionFailure as exc:
            if exc.result.outcome != Outcome.UNREACHABLE:
                raise
            raise TransportClearanceUnavailable('no safe route to ' + zone + ' after replanning; payload retained') from exc

    def _navigate_to_pickup(self, waypoint, navigation_deadline):
        self.report.phase = 'navigate_to_pickup'
        try:
            self._navigate_with_replan(waypoint, navigation_deadline)
            return navigation_deadline
        except ActionFailure as exc:
            if exc.result.outcome != Outcome.UNREACHABLE:
                raise
            self._event('pickup_station_unreachable:' + waypoint)
            return None

    def _find_any(self, labels):
        self.pickup_candidates = ()
        stations = list(self.config.sorting_points)
        if self.retry_after_station in stations:
            index = stations.index(self.retry_after_station) + 1
            stations = stations[index:] + stations[:index]
        self.retry_after_station = None
        navigation_deadline = NavigationBudget(self.config.navigation_timeout).deadline(self.clock(), self.end_time)
        align = getattr(self.robot, 'align_cake_view', None)
        align_cake = labels == {'cake'} and self.config.cake_view_alignment and callable(align)
        keep_observing = align_cake and self.config.mission_scope == 'cake-only'
        for waypoint in stations:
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
                    if keep_observing:
                        continue
                    break
                if candidates:
                    self.pickup_candidates = candidates
                    return candidates[0]
                self._check()
                self._event('pickup_station_no_target:' + waypoint)
                if not align_cake:
                    break
                self.report.phase = 'align_pickup_view'
                try:
                    deadline = self.end_time if keep_observing else navigation_deadline
                    if self.clock() >= deadline:
                        break
                    self._action('navigate', align, waypoint, navigation_deadline=deadline)
                except ActionFailure as exc:
                    if exc.result.outcome != Outcome.UNREACHABLE:
                        raise
                    self._event('pickup_view_unavailable:' + waypoint + ':' + exc.result.evidence)
                    if keep_observing:
                        continue
                    break
                self._event('pickup_view_adjusted:' + waypoint)
        return None

    def _observe_pickup(self, labels):
        pickup_scenes = getattr(self.robot, 'pickup_scenes', None)
        scenes = pickup_scenes() if callable(pickup_scenes) else (self.robot.detect_objects(),)
        for scene in scenes:
            self._check()
            candidates = [d for d in self.world.observe(scene)
                          if d.label in labels and d.graspable is not False and not d.occluded_by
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
            return tuple(candidates)
        return ()

    def _empty_confirmed(self):
        method = getattr(self.robot, 'empty_confirmed', None)
        return callable(method) and method() is True

    def _handling_fits(self):
        recent = self.report.handling_seconds[-3:]
        estimate = max(recent)*1.15 if recent else self.config.initial_cycle_budget_seconds
        return self.end_time-self.clock() >= estimate+self.config.finish_margin_seconds

    def _deliver(self, label, zone, target=None, cycle_started=None):
        began = self.clock() if cycle_started is None else cycle_started
        target = target or self._find_any({label})
        if target is None:
            self._event("not_found:" + label)
            return False
        # Keep the same stopped frame and delivery zone for planning-only fallback.
        alternatives = tuple(d for d in self.pickup_candidates
                             if d.label == label and d.object_id != target.object_id)
        self.pickup_candidates = ()
        handling_started = self.clock()
        self.report.phase = 'pick_and_verify_hold'
        for candidate in (target, *alternatives):
            self._check()
            self.world.reserve(candidate.object_id)
            self.attempts[candidate.object_id] = self.attempts.get(candidate.object_id, 0)+1
            self._event("pick:" + label)
            try:
                result = self._action('pick', self.robot.pick, candidate, label, object_id=candidate.object_id)
            except ActionFailure as exc:
                if exc.result.outcome not in (Outcome.NOT_ACQUIRED, Outcome.UNREACHABLE):
                    self.world.uncertain(candidate.object_id, str(exc))
                    raise
                exhausted = self.attempts[candidate.object_id] > self.config.max_pick_retries
                self.world.release_empty(candidate.object_id, exc.result.evidence, blocked=exhausted)
                if exhausted:
                    self.report.skipped.append({'object_id':candidate.object_id, 'label':label,
                                                'reason':exc.result.evidence})
                self._event(('skip:' if exhausted else 'reobserve:')+candidate.object_id)
                if exc.result.outcome == Outcome.NOT_ACQUIRED:
                    return False
            except Exception as exc:
                self.world.uncertain(candidate.object_id, str(exc))
                raise
            else:
                target = candidate
                break
        else:
            self.retry_after_station = self.report.pickup_station
            return False
        try:
            self.world.transition(target.object_id, ObjectState.RESERVED, ObjectState.HELD_CONFIRMED,
                                  result.evidence)
            self._transport(zone, target.object_id)
            self._check()
            self.report.phase = 'place_and_verify_landing'
            self._event("drop:" + label + ":" + zone)
            try:
                result = self._action('place', self.robot.drop, zone, label, object_id=target.object_id)
            except ActionFailure as exc:
                if exc.result.outcome != Outcome.RELEASED_UNCONFIRMED:
                    raise
                result = exc.result
        except Exception as exc:
            self.world.uncertain(target.object_id, str(exc))
            raise
        confirmed = result.outcome == Outcome.CONFIRMED
        self.world.transition(target.object_id, ObjectState.HELD_CONFIRMED,
                              ObjectState.PLACED_CONFIRMED if confirmed else ObjectState.BLOCKED,
                              result.evidence, zone if confirmed else '')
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
        return confirmed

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
                    or not math.isfinite(self.config.finish_margin_seconds) or self.config.finish_margin_seconds < 0
                    or not math.isfinite(self.config.initial_cycle_budget_seconds)
                    or self.config.initial_cycle_budget_seconds <= 0):
                raise ValueError('invalid retry or cycle-budget configuration')
            scope = select_scope(self.config.mission_scope, self.config.sorting_points)
            if hasattr(self.robot, 'set_deadline'):
                self.robot.set_deadline(self.end_time)
            self._check()
            board_ready = self._read_board(single_visit=scope.name == 'cake-only')
            if not board_ready:
                self.report.degraded = True
                self._event('continue:cake_destination_is_A')
            cake_delivered = False
            for attempt in range(self.config.max_pick_retries+1):
                cake = self._find_any({'cake'}) if scope.name == 'cake-only' else None
                if scope.name == 'cake-only' and cake is None:
                    self.report.skipped.append({'label':'cake','reason':'no graspable cake after pickup views'})
                    break
                if self._deliver('cake', 'A', target=cake):
                    cake_delivered = True
                    break
            if not cake_delivered and scope.name != 'cake-only':
                if not self.config.allow_cake_degradation or not self._empty_confirmed():
                    raise MissionError('cake failed; empty-hand continuation is not established')
                self.report.degraded = True
                self._event('degraded:cake_not_delivered')
            if scope.regular_labels and not board_ready:
                board_ready = self._read_board()
                if not board_ready:
                    self.report.skipped.extend({'label':label,'reason':'classification mapping unavailable'}
                                               for label in scope.regular_labels)
            rescanned = False
            while scope.regular_labels and board_ready:
                self._check()
                labels = {label for label in scope.regular_labels
                          if self.report.delivered[label] < self.config.each_count}
                if not labels:
                    break
                began = self.clock()
                target = self._find_any(labels)
                if target is None:
                    if not rescanned and self._handling_fits():
                        rescanned = True
                        self._event('pickup_rescan:no_candidate_in_first_pass')
                        continue
                    self._event('finish:no_remaining_feasible_target')
                    break
                rescanned = False
                if not self._handling_fits():
                    self._event('finish:no_handling_time_at_pickup')
                    break
                self._deliver(target.label, self.report.board[target.label], target=target, cycle_started=began)
            self.report.status = ('completed' if cake_delivered and (board_ready or not scope.regular_labels) and all(
                self.report.delivered[label] == self.config.each_count for label in scope.regular_labels) else 'partial')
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
