"""One exclusive SwiftPro connection for a complete experimental mission.

The original ROS writer is paused once and restored after the pump is off.
Joint readings are device feedback, not independent cup calibration or proof of holding.
"""
import base64
from dataclasses import asdict
from functools import partial
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import struct
import subprocess
import tempfile
import termios
import time
import threading
import xmlrpc.client

import rospy
from suat_mission.manipulation.arm_feedback import SwiftProParser
from suat_mission.manipulation.arm_path import travel_dwell
from suat_mission.manipulation.arm_recovery import (
    ArmTargetMissed, matched_reply_or_fault, pose_tolerance_mm, recover_pose,
)
from suat_mission.contracts import ActionContext


class SerialPort:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.write_incomplete = False
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.original = termios.tcgetattr(self.fd)
            cfg = termios.tcgetattr(self.fd)
            cfg[0] = cfg[1] = cfg[3] = 0
            cfg[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
            cfg[4] = cfg[5] = termios.B115200
            cfg[6][termios.VMIN] = cfg[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, cfg)
        except BaseException:
            os.close(self.fd)
            raise

    def read(self):
        if not select.select([self.fd], [], [], .05)[0]:
            return b''
        count = struct.unpack('I', fcntl.ioctl(self.fd, termios.FIONREAD, struct.pack('I', 0)))[0]
        try:
            return os.read(self.fd, max(1, min(count, 8192)))
        except BlockingIOError:
            return b''

    def write(self, data):
        if self.write_incomplete:
            raise OSError('arm serial has an unfinished command')
        deadline = time.monotonic() + .3
        sent = 0
        try:
            while sent < len(data):
                remaining = deadline - time.monotonic()
                if remaining <= 0. or not select.select([], [self.fd], [], remaining)[1]:
                    raise TimeoutError('arm serial write timed out')
                try:
                    count = os.write(self.fd, data[sent:])
                except (BlockingIOError, InterruptedError):
                    continue
                if count == 0:
                    raise OSError('arm serial write returned no bytes')
                sent += count
        except OSError:
            # The controller may still have a prefix. Appending a different
            # command to it cannot establish safe framing.
            self.write_incomplete = sent > 0
            raise

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        finally:
            os.close(self.fd)


class ArmSession:
    """Serial backend retained across all empty and loaded arm motions."""
    READ_ONLY_FIELDS = {'P2234': 'V', 'P2231': 'V', 'P2200': 'BLR', 'M2200': 'V',
                        'M2221': 'XYZ', 'M2222': 'V'}
    REPLY_ATTEMPTS = 3
    REPLY_RETRY_PAUSE_S = .05
    MOTION_POLL_INTERVAL_S = .02
    SWEEP_STAGES = frozenset(('unfold_empty_arm', 'pickup_camera_left', 'hold_view', 'hold_view_stage',
                             'withdraw', 'withdraw_above', 'withdraw_left_high', 'released_left'))

    def __init__(self, run_dir, feed=1000., *, serial_device=None):
        self.run = Path(run_dir)
        self.feed = feed
        self.correction_tolerance_mm=5.
        self.port = None
        self.serial_device = serial_device
        self.paused = False
        self.pump_may_be_on = False
        self.startup_pump_unread = False
        self.handle = None
        self.owner_fd = None
        self.initialized = False
        self.sequence = 0
        self.active_deadline = None
        self.settled_pose = None
        self.permitted = None
        self.write_if_running = None
        self.parser = SwiftProParser()
        self.records = []
        self.record_sweep = os.environ.get('SUAT_RECORD_ARM_SWEEP') == 'true'
        self.sweep_stage = None
        self.io_lock = threading.RLock()
        self.master = xmlrpc.client.ServerProxy(os.environ.get('ROS_MASTER_URI', 'http://localhost:11311'))

    def now(self):
        return time.monotonic()

    def _receive(self):
        data = self.handle.read()
        if not data:
            return []
        at = self.now()
        self.records.append({'time': at, 'received_base64': base64.b64encode(data).decode()})
        frames = self.parser.feed(data, at)
        if self.sweep_stage is not None:
            self.records.extend({'event': 'ARM_SWEEP_POSITION', 'stage': self.sweep_stage,
                                 'time': frame.received_at, 'tip_mm': frame.values[:3]}
                                for frame in frames if frame.kind == 'position_report')
        return frames

    def ask(self, command, timeout=2., *, numbered=True, recovery=False):
        with self.io_lock:
            return self._ask(command,timeout,numbered,recovery)

    def _record_serial_health(self, event, **details):
        entry = dict(time=self.now(), event=event, **details)
        self.records.append(entry)
        try:
            with (self.run/'arm_serial_health.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(entry)+'\n')
        except OSError as exc:
            self.records.append(dict(time=self.now(), event='ARM_LIVE_LOG_ERROR', error=str(exc)))

    def _ask(self, command, timeout, numbered, recovery):
        if not command.split() or '\r' in command or '\n' in command:
            raise ValueError('one serial command is required')
        if recovery and command != 'M2231 V0':
            raise ValueError('only pump off is supported for explicit recovery')
        fields = self.READ_ONLY_FIELDS.get(command.split()[0])
        read_only = fields is not None
        stopping = command == 'M2000'
        expected_fields = '' if stopping else fields
        guarded = not read_only and not stopping and command != 'M2120 V0' and not recovery
        if guarded and self.permitted is not None and not self.permitted():
            raise RuntimeError('competition action was stopped before arm command')
        if guarded and command != 'M17' and not self.initialized:
            raise RuntimeError('arm motion must be initialized before task commands')
        at = self.now()
        deadline = at + timeout
        if self.active_deadline is not None and not stopping:
            deadline = min(deadline, self.active_deadline)
        if at >= deadline:
            raise TimeoutError('arm action deadline reached')
        retryable = numbered and expected_fields is not None
        attempts = self.REPLY_ATTEMPTS if retryable else 1
        event_prefix = 'ARM_STOP' if stopping else 'ARM_QUERY'
        for attempt in range(attempts):
            if numbered:
                self.sequence += 1
            sequence = self.sequence if numbered else None
            wire = '#%d %s' % (sequence, command) if numbered else command
            sent_at = self.now()

            def transmit():
                if self.now() >= deadline:
                    raise TimeoutError('arm action deadline reached')
                self.records.append({'time': sent_at, 'sequence': sequence, 'command': command})
                if command.split() == ['M2231', 'V1']:
                    self.pump_may_be_on = True  # A partial write can also turn on suction.
                try:
                    self.handle.write((wire + '\r\n').encode('ascii'))
                except OSError as exc:
                    self._record_serial_health('ARM_WRITE_FAULT', command=command,
                                               expected_sequence=sequence, error=str(exc))
                    raise

            if guarded and self.write_if_running is not None:
                self.write_if_running(transmit)
            else:
                transmit()
            reply_deadline = sent_at + (deadline - sent_at) / (attempts - attempt)
            retry_reason = 'reply_timeout'
            wrong_sequence = None
            while self.now() < reply_deadline:
                if guarded and self.permitted is not None and not self.permitted():
                    raise RuntimeError('competition action was stopped while waiting for arm reply')
                frames = self._receive()
                damaged = []
                if retryable:
                    # Retry a query or stop with a new sequence. Explicit
                    # firmware errors still take precedence over damaged lines.
                    damaged = [frame for frame in frames if frame.received_at >= sent_at and (
                        frame.kind == 'invalid' or (frame.kind == 'unknown' and (
                            frame.raw.startswith(('$', 'echo:Unknown command:'))
                            or re.match(r'^\d+\s+ok\b', frame.raw))))]
                    if damaged:
                        frames = [frame for frame in frames if frame not in damaged]
                frame = matched_reply_or_fault(frames, sequence, sent_at)
                if damaged:
                    retry_reason = 'damaged_reply'
                    break
                if frame is not None and frame.received_at <= deadline:
                    if expected_fields is not None:
                        if frame.payload and re.fullmatch(r'E\d+', frame.payload[0]):
                            raise ValueError('arm command rejected: '+frame.raw)
                        try:
                            values = self.values(frame, expected_fields)
                            if expected_fields == 'V' and values[0] not in (0., 1.):
                                raise ValueError('invalid arm status value')
                        except ValueError:
                            if not retryable:
                                raise
                            retry_reason = 'invalid_reply_fields'
                            break
                    self.records.append({'time': self.now(), 'reply': asdict(frame)})
                    return frame
                if retryable:
                    unexpected = next((reply.sequence for reply in frames if reply.kind == 'reply'
                                       and reply.first_byte_at >= sent_at and reply.sequence != sequence), None)
                    if unexpected is not None:
                        wrong_sequence = unexpected
                        retry_reason = 'wrong_sequence'
            if attempt + 1 == attempts or self.now() >= deadline:
                break
            self._record_serial_health(event_prefix + '_RETRY', command=command, expected_sequence=sequence,
                                       received_sequence=wrong_sequence, reason=retry_reason)
            self.parser = SwiftProParser()
            time.sleep(max(0., min(self.REPLY_RETRY_PAUSE_S, deadline-self.now())))
            if self.now() >= deadline:
                break
        raise TimeoutError('no valid arm reply for %s (%s)' % (command, retry_reason))

    @staticmethod
    def values(frame, names):
        if len(frame.payload) != len(names) or [part[0] for part in frame.payload] != list(names):
            raise ValueError('unexpected arm reply fields')
        values = [float(part[1:]) for part in frame.payload]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('invalid arm numeric reply')
        return values

    def _claim_port(self):
        # Lock before opening the tty. A competing open can reset the controller.
        device = Path(self.port).resolve().name
        path = Path(tempfile.gettempdir()) / ('suat-arm-' + device + '.lock')
        fd = os.open(path, os.O_CREAT | os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0), 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            os.close(fd)
            raise
        self.owner_fd = fd

    def _release_port(self):
        if self.owner_fd is not None:
            fd, self.owner_fd = self.owner_fd, None
            os.close(fd)

    def open(self, *, preparing=False, check_preparing=None):
        def check():
            if check_preparing is not None:
                check_preparing()

        with self.io_lock:
            check()
            if self.handle is None:
                if self.owner_fd is not None:
                    raise RuntimeError('previous serial initialization requires cleanup')
                try:
                    self._open_port(check)
                except BaseException:
                    if self.handle is None and not self.paused:
                        self._release_port()
                    raise
            if not preparing:
                self.enable_motion()

    def enable_motion(self):
        with self.io_lock:
            if not self.initialized:
                self.settled_pose = None
                # A pose read during Prepare can leave an expired action
                # deadline. Start uses the current run deadline and reply limit.
                self.active_deadline = None
                self.ask('M17')
                if self.values(self.ask('M2200'), 'V') != [0.]:
                    raise RuntimeError('arm did not become idle after initialization')
                self.initialized = True

    def _open_port(self, check):
        if not shutil.which('fuser'):
            raise RuntimeError('cannot verify exclusive access to the arm serial port')
        if self.serial_device:
            self.port = str(self.serial_device)
        else:
            source = Path('/home/spark/spark_noetic/src/spark_driver/arm/uArm/swiftpro/src/swiftpro_write_node.cpp')
            ports = re.findall(r'_serial\.setPort\("([^"\n]+)"\)', source.read_text())
            if len(ports) != 1:
                raise RuntimeError('cannot identify the existing arm serial port')
            self.port = ports[0]
        if not Path(self.port).is_char_device():
            raise RuntimeError('arm controller serial device unavailable: ' + self.port)
        self._claim_port()
        check()
        state = self.master.getSystemState(rospy.get_name())[2]
        publishers = dict(state[0])
        topics = ('position_write_topic', 'swiftpro_status_topic', 'angle4th_topic', 'gripper_topic', 'pump_topic')
        if any(publishers.get('/' + topic) for topic in topics):
            raise RuntimeError('another arm command publisher is active')
        code, _, uri = self.master.lookupNode(rospy.get_name(), '/swiftpro_write_node')
        if code == 1:
            owner = xmlrpc.client.ServerProxy(uri)
            pid = owner.getPid(rospy.get_name())[2]
            check()
            owner.shutdown(rospy.get_name(), 'one continuous measured arm session')
            self.paused = True
            until = self.now() + 4
            while Path('/proc/%d' % pid).exists() and self.now() < until:
                check()
                time.sleep(.05)
            if Path('/proc/%d' % pid).exists():
                raise RuntimeError('old arm owner did not exit')
        held = subprocess.run(['fuser', self.port], stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=3)
        if held.returncode != 1 or held.stdout.strip():
            raise RuntimeError('arm serial device still in use')
        check()
        self.handle = SerialPort(self.port)
        # Until the device reports its state, do not assume suction is off.
        self.pump_may_be_on = True
        self.startup_pump_unread = True
        until = self.now() + 4
        while self.now() < until:
            check()
            self._receive()
        self.sequence = int(self.now() * 1000) % 100000000 + 1000
        if self.values(self.ask('P2234'), 'V') != [1.]:
            raise RuntimeError('arm power not present')
        self.pump_may_be_on = self.values(self.ask('P2231'), 'V') != [0.]
        self.startup_pump_unread = False
        if self.pump_may_be_on:
            raise RuntimeError('pump not off at mission start')
        check()
        if self.values(self.ask('M2200'), 'V') != [0.]:
            raise RuntimeError('arm already moving')
        # Disable periodic telemetry here. Servo attach waits for Start.
        check()
        self.ask('M2120 V0')
        self.records.append({'time': self.now(), 'event': 'CONTINUOUS_SESSION_OPEN'})

    def validate_target(self, xyz, deadline):
        self.active_deadline = deadline
        return self.values(self.ask('M2222 X%.4f Y%.4f Z%.4f' % tuple(xyz)), 'V') == [1.]

    def read_pose(self, deadline):
        self.active_deadline = deadline
        joint = self.ask('P2200')
        angles = self.values(joint, 'BLR')
        fk = self.ask('M2221 B%.4f L%.4f R%.4f' % tuple(angles))
        return {'xyz': self.values(fk, 'XYZ'), 'source': 'P2200+M2221', 'joints_deg': angles,
                'joint_sequence': joint.sequence, 'fk_sequence': fk.sequence,
                'joint_received_at': joint.received_at, 'received_at': fk.received_at}

    def move(self, xyz, deadline, *, start_pose=None, tolerance_mm=None, sweep_stage=None):
        self.active_deadline = deadline
        if tolerance_mm is None:
            tolerance_mm = self.correction_tolerance_mm
        if self.values(self.ask('M2200'), 'V') != [0.]:
            raise RuntimeError('arm moving before a new command')
        start = (start_pose if start_pose is not None else self.read_pose(deadline))['xyz']
        started = self.now()
        # The stock writer and the successful field unfold use this bare G0.
        self.ask('G0 X%.2f Y%.2f Z%.2f F%.0f' % (*xyz, self.feed), timeout=30, numbered=False)
        earliest_settled = started + travel_dwell(math.dist(start,xyz), self.feed)
        moved = False
        next_sample = started
        while self.now() < deadline:
            if self.permitted is not None and not self.permitted():
                raise RuntimeError('competition action was stopped during arm travel')
            moving = self.values(self.ask('M2200'), 'V') != [0.]
            moved = moved or moving
            if sweep_stage and moving and self.now() >= next_sample:
                joint = self.ask('P2200')
                self.records.append({'event': 'ARM_SWEEP_SAMPLE', 'stage': sweep_stage,
                                     'time': joint.received_at, 'command_started_at': started,
                                     'joints_deg': self.values(joint, 'BLR')})
                next_sample = joint.received_at + .125
            if not moving and (moved or self.now() >= earliest_settled):
                feedback = self.read_pose(deadline)
                if (math.dist(feedback['xyz'], xyz) <= tolerance_mm
                        or self.now() >= earliest_settled):
                    return feedback
            time.sleep(self.MOTION_POLL_INTERVAL_S)
        raise TimeoutError('arm did not finish the command before deadline')

    def stop(self, deadline):
        with self.io_lock:
            self.settled_pose = None
            if self.handle is None:
                return {'acknowledged': False, 'controller_idle': False}
            self.active_deadline = deadline
            status = {'acknowledged': False, 'controller_idle': False, 'idle_samples': 0}
            try:
                frame = self.ask('M2000')
                status.update(acknowledged=frame.kind == 'reply' and not frame.payload,
                              stop_sequence=frame.sequence)
                if not status['acknowledged']:
                    return status
                while self.now() < deadline:
                    try:
                        idle = self.values(self.ask('M2200', timeout=.5), 'V') == [0.]
                    except TimeoutError:
                        idle = False
                    status['idle_samples'] = status['idle_samples'] + 1 if idle else 0
                    if status['idle_samples'] == 2:
                        status['controller_idle'] = True
                        break
                    time.sleep(max(0., min(self.MOTION_POLL_INTERVAL_S, deadline-self.now())))
                return status
            except (OSError, RuntimeError, ValueError) as exc:
                status['error'] = str(exc)
                raise
            finally:
                self._record_serial_health('ARM_STOP_CONFIRM', **status)

    def go(self, stage, xyz, *, loaded=False, deadline=None, target_prevalidated=False):
        end=min(self.now()+75., deadline) if deadline is not None else self.now()+75.
        ctx = ActionContext(self.run.name, stage, 'arm_pose', '', 0, end)
        tolerance_mm = pose_tolerance_mm(stage, self.correction_tolerance_mm, loaded=loaded)
        max_moves = 2 if stage == 'unfold_empty_arm' and not loaded and not self.pump_may_be_on else 1
        settled_start, self.settled_pose = self.settled_pose, None
        move = partial(self.move, tolerance_mm=tolerance_mm)
        sweep_requested = self.record_sweep and stage in self.SWEEP_STAGES
        if sweep_requested:
            try:
                self.ask('M2120 V0.125', timeout=.5)
                self.sweep_stage = stage
            except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                self.records.append({'event': 'ARM_SWEEP_STREAM_UNAVAILABLE', 'stage': stage,
                                     'reason': str(exc)})
                move = partial(move, sweep_stage=stage)
        try:
            result = recover_pose(self, xyz, ctx, tolerance_mm=tolerance_mm,
                                  max_moves=max_moves, stop_budget_s=3., stop_after_success=False,
                                  target_prevalidated=target_prevalidated,
                                  move_with_feedback=move,
                                  settled_start=settled_start)
        finally:
            self.active_deadline = None
            if sweep_requested:
                self.sweep_stage = None
                try:
                    self.ask('M2120 V0', timeout=.5)
                except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                    self.records.append({'event': 'ARM_SWEEP_STREAM_STOP_UNCONFIRMED', 'stage': stage,
                                         'reason': str(exc)})
        self.records.append({'event': 'POSE_RESULT', 'stage': stage, 'loaded': loaded,
                             'requested_feed_mm_min': self.feed,
                             'travel_feed_mm_min': self.feed, 'result': result})
        if result['outcome'] != 'measured_target_reached':
            error = result.get('error', 'measured pose did not reach target')
            if result.get('final_error_mm') is not None:
                error += ' (measured error %.4f mm; tolerance %.4f mm)' % (result['final_error_mm'], tolerance_mm)
            stop = result.get('stop', {})
            if (stage in ('approach', 'contact', 'lift', 'hold_view', 'hold_view_stage',
                          'placement_stage', 'placement_lift',
                          'placement_high_stage', 'place_approach', 'release_height')
                    and result['outcome'] == 'failed' and result.get('target_missed')
                    and not result.get('stop_error') and stop.get('acknowledged') is True
                    and stop.get('controller_idle') is True):
                raise ArmTargetMissed(stage + ': ' + error, result['measurements'][-1]['xyz'])
            raise RuntimeError(stage + ': ' + error)
        if result['moves']:
            self.settled_pose = result['measurements'][-1]
        return result

    def pump(self, on, *, deadline=None, recovery=False, wait_for_current=True):
        self.active_deadline = deadline
        self.ask('M2231 V%d' % (1 if on else 0), recovery=recovery)
        if on and not wait_for_current:
            return
        end = self.now()+(2.5 if on else 3.)
        if deadline is not None:
            end = min(end, deadline)
        while True:
            raw = self.values(self.ask('P2231'), 'V')[0]
            if bool(raw) == on or self.now() >= end:
                break
            if on and self.permitted is not None and not self.permitted():
                raise RuntimeError('pump action interrupted; holding remains uncertain')
            time.sleep(.05)
        self.records.append({'event': 'PUMP_CURRENT', 'requested_on': on, 'value': raw,
                             'interpretation': 'pump current only; holding not established'})
        if on and raw == 0:
            raise RuntimeError('pump reports stopped or low current')
        if not on:
            if raw != 0:
                raise RuntimeError('pump still reports current after off command')
            self.pump_may_be_on = False
        return raw

    def close(self):
        """Do not restart the serial driver if an object might still be held."""
        with self.io_lock:
            return self._close()

    def _close(self):
        status = {'pump_may_be_on': self.pump_may_be_on, 'factory_restored': False}
        if self.handle is not None:
            try:
                status['stop'] = self.stop(self.now()+3.)
                if not (status['stop']['acknowledged'] and status['stop']['controller_idle']):
                    status['stop_error'] = 'arm stop/idle unconfirmed at close'
            except Exception as exc:
                status['stop_error'] = str(exc)
            if self.startup_pump_unread:
                try:
                    self.pump_may_be_on = self.values(self.ask('P2231'), 'V') != [0.]
                    self.startup_pump_unread = False
                    status['pump_may_be_on'] = self.pump_may_be_on
                except Exception as exc:
                    status['startup_pump_query_error'] = str(exc)
            if not self.pump_may_be_on and not status.get('stop_error'):
                self.handle.close()
                self.handle = None
                self.initialized = False
        if self.paused and self.handle is None and not self.pump_may_be_on and self.write_if_running is not None:
            # The factory driver sends M17 when launched. In a formal session
            # teardown must release ownership without restarting that driver.
            self.paused = False
            status['factory_restart_deferred'] = True
        if self.paused and self.handle is None and not self.pump_may_be_on:
            held = subprocess.run(['fuser', self.port], stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=3)
            if held.returncode != 1 or held.stdout.strip():
                raise RuntimeError('arm serial port still held; writer not restarted')
            with (self.run / 'arm_writer_restore.log').open('wb') as output:
                proc = subprocess.Popen(['rosrun', 'swiftpro', 'swiftpro_write_node'], stdout=output,
                                        stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
            time.sleep(4)
            status.update(factory_restored=proc.poll() is None, factory_pid=proc.pid)
            if status['factory_restored']:self.paused=False
        if self.handle is None and not self.paused:
            self._release_port()
        status['ownership_retained'] = self.owner_fd is not None
        (self.run / 'arm_serial_trace.json').write_text(json.dumps(self.records, indent=2), encoding='utf-8')
        return status
