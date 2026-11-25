#!/usr/bin/env python3
"""Prepare the field stack and start the competition mission."""
import argparse
import atexit
from functools import partial
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time
import uuid
from urllib.parse import urlsplit


CAMERA_TOPICS = {
    '/camera/color/image_raw': 'sensor_msgs/Image',
    '/camera/aligned_depth_to_color/image_raw': 'sensor_msgs/Image',
    '/camera/color/camera_info': 'sensor_msgs/CameraInfo',
}

AMCL_COMPARISON = {
    'baseline': {'update_min_d': .25, 'update_min_a': .20},
    'fine': {'update_min_d': .05, 'update_min_a': .05},
}


_OWNED_COMPONENTS = []
_CLEANUP_RUNNING = False
_LAUNCH_ID = uuid.uuid4().hex


def _request_ros_stop(owned):
    """Stop this launcher's mission/navigation before its child groups exit."""
    if 'mission' in owned and shutil.which('rostopic'):
        try:
            subprocess.run(
                ['rostopic', 'pub', '-1', '/suat/mission/stop', 'std_msgs/Bool', 'data: true'],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass
    if 'navigation' in owned and shutil.which('rosservice'):
        try:
            subprocess.run(
                ['rosservice', 'call', '/suat_navigation_gate/stop'],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass


def _owned_processes():
    """Find this run's descendants, including ROS nodes in separate sessions."""
    marker = b'SUAT_FIELD_LAUNCH_ID=' + _LAUNCH_ID.encode('ascii')
    component = b'SUAT_FIELD_COMPONENT='
    owned = {}
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            environ = (proc / 'environ').read_bytes().split(b'\0')
        except OSError:
            continue
        if marker in environ:
            name = next((item[len(component):].decode('ascii', errors='replace')
                         for item in environ if item.startswith(component)), '')
            owned[int(proc.name)] = name
    return owned


def cleanup_spawned_components():
    """Stop and reap the processes started by this launcher."""
    global _CLEANUP_RUNNING
    if _CLEANUP_RUNNING:
        return

    def live():
        tagged = _owned_processes()
        direct = {p.pid: (name, p) for name, p in _OWNED_COMPONENTS if p.poll() is None}
        return tagged, direct

    tagged, direct = live()
    if not tagged and not direct:
        return
    _CLEANUP_RUNNING = True
    try:
        owned = set(tagged.values()) | {name for name, _ in direct.values()}
        _request_ros_stop(owned)
        for sig, wait_seconds in ((signal.SIGINT, 2.), (signal.SIGTERM, 1.), (signal.SIGKILL, 1.)):
            tagged, direct = live()
            for pid in reversed(sorted(set(tagged) | set(direct))):
                try:
                    if pid in direct:
                        direct[pid][1].send_signal(sig)
                    else:
                        os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + wait_seconds
            while time.monotonic() < deadline:
                tagged, direct = live()
                if not tagged and not direct:
                    print('This run\'s background processes have stopped.', flush=True)
                    return
                time.sleep(.05)
        tagged, direct = live()
        remaining = sorted(set(tagged) | set(direct))
        if remaining:
            print('This run still has background processes: ' + str(remaining),
                  file=sys.stderr, flush=True)
    finally:
        _CLEANUP_RUNNING = False


def install_cleanup_handlers():
    atexit.register(cleanup_spawned_components)

    def exit_after_cleanup(signum, _frame):
        if _CLEANUP_RUNNING:
            return
        cleanup_spawned_components()
        raise SystemExit(128 + signum)

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, exit_after_cleanup)


def spawn_logged_component(root, logs, name, command, env=None):
    child_env = dict(os.environ if env is None else env)
    child_env.update(SUAT_FIELD_LAUNCH_ID=_LAUNCH_ID, SUAT_FIELD_COMPONENT=name)
    with (logs / (name + '.log')).open('w') as output:
        process = subprocess.Popen(command, cwd=str(root), stdin=subprocess.DEVNULL, stdout=output,
                                   stderr=subprocess.STDOUT, start_new_session=True, env=child_env)
    _OWNED_COMPONENTS.append((name,process))
    return process


def ready(check, process, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            return False
        if check():
            return True
        time.sleep(.2)
    return False


def ensure_ros_master(spawn, allow_start=True):
    import rosgraph

    if rosgraph.is_master_online():
        return
    if not allow_start:
        raise RuntimeError('calibration preview requires a running ROS master')
    uri = rosgraph.get_master_uri()
    port = urlsplit(uri).port or 11311
    print('Starting ROS master at '+uri+'.', flush=True)
    master = spawn('roscore', ['roscore', '-p', str(port)])
    if not ready(rosgraph.is_master_online, master, 15.):
        raise RuntimeError('ROS master startup failed at '+uri+'; see roscore.log in the run directory')


def missing_camera_topics(published, color_only=False):
    return [topic for topic, kind in CAMERA_TOPICS.items() if published.get(topic) != kind
            and (not color_only or topic == '/camera/color/image_raw')]


def start_rgbd_camera(spawn, nodes, topics, color_only=False):
    if (not missing_camera_topics(topics, color_only)
            or any(name.startswith('/camera/') for name in nodes)
            or any(topic.startswith('/camera/') for topic in topics)):
        return None
    print('Starting the D435 RGB-D camera.', flush=True)
    return spawn('camera', ['roslaunch', 'realsense2_camera', 'rs_camera.launch',
        'enable_color:=true', 'enable_depth:=true', 'align_depth:=true', 'enable_infra:=false',
        'enable_infra1:=false', 'enable_infra2:=false', 'enable_pointcloud:=false', 'publish_tf:=false',
        'publish_odom_tf:=false', 'color_width:=640', 'color_height:=480', 'color_fps:=30',
        'depth_width:=640', 'depth_height:=480', 'depth_fps:=30'])


def open_observation_windows(root, spawn, nodes):
    gui = os.environ.copy()
    if not gui.get('DISPLAY') and Path('/tmp/.X11-unix/X0').is_socket():
        gui['DISPLAY'] = ':0'
        authority = Path.home() / '.Xauthority'
        if authority.is_file():
            gui.setdefault('XAUTHORITY', str(authority))
    if not gui.get('DISPLAY'):
        print('No desktop display found; continuing with the RGB-D driver and run logs.', flush=True)
        return
    views = (
        ('camera_view', [sys.executable, 'tools/mission_camera_view.py'],
         {'/suat_mission_camera_view'}),
        ('rviz', ['rviz', '-d', str(root / 'src/suat_mission/config/mission_monitor.rviz'),
                  '__name:=suat_mission_rviz'],
         {'/rviz', '/suat_mapping_view', '/suat_localization_view', '/suat_four_sides_rviz', '/suat_mission_rviz'}),
    )
    for name, command, existing in views:
        if set(nodes).isdisjoint(existing):
            try:
                spawn(name, command, env=gui)
            except OSError as exc:
                print('Optional ' + name + ' window failed to launch: ' + str(exc), file=sys.stderr, flush=True)


def set_amcl_comparison(profile, report_path):
    from dynamic_reconfigure.client import Client
    client = Client('/amcl', timeout=3.)
    requested = AMCL_COMPARISON[profile]
    config = client.get_configuration(timeout=3.)
    before = {name:config[name] for name in requested}
    report = {'profile':profile, 'before':before, 'requested':requested}

    def save():
        report_path.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')

    if before != requested:
        def restore():
            try:
                restored = client.update_configuration(before)
                report['restored'] = {name:restored[name] for name in before}
                if report['restored'] != before:
                    raise RuntimeError('AMCL readback differs from the original thresholds')
            except Exception as exc:
                report['restore_error'] = str(exc)
                print('AMCL comparison cleanup: '+str(exc),file=sys.stderr,flush=True)
            save()

        atexit.register(restore)
        config = client.update_configuration(requested)
    report['applied'] = {name:config[name] for name in requested}
    save()
    if report['applied'] != requested:
        raise RuntimeError('AMCL comparison thresholds were not applied')


def require_driver_port(device):
    if not Path(device).is_char_device():
        raise RuntimeError('field driver serial device is missing: '+device)
    owner=subprocess.run(['fuser',device],capture_output=True)
    if owner.returncode!=1 or owner.stdout.strip() or owner.stderr.strip():
        raise RuntimeError('field driver cannot open '+device+'; serial port ownership is not clear')


def missing_base_command(nodes, topics):
    """Restore only the missing base; the existing lidar keeps its serial lease."""
    if '/odom' in topics or '/spark_base_server' in nodes:
        return None
    if '/cmd_vel' in topics:
        raise RuntimeError('cannot start the missing base driver while /cmd_vel has a publisher')
    device='/dev/sparkBase'
    require_driver_port(device)
    description={'/robot_state_publisher','/joint_state_publisher'}.intersection(nodes)
    if not description:
        return ['roslaunch','spark_bringup','driver_bringup.launch','start_base:=true',
                'start_camera:=false','enable_arm_tel:=false','arm_type_tel:=uarm',
                'camera_type_tel:=d435','lidar_type_tel:=ydlidar_g2']
    return ['roslaunch','spark_base','spark_base.launch','serialport:='+device]


def restore_g2_transform(spawn):
    import rospy
    from sensor_msgs.msg import LaserScan
    import tf2_ros
    import yaml

    buffer=tf2_ros.Buffer()
    listener=tf2_ros.TransformListener(buffer)
    try:
        scan=rospy.wait_for_message('/scan',LaserScan,timeout=5.)
        frame=scan.header.frame_id.lstrip('/')
        if buffer.can_transform('base_footprint',frame,rospy.Time(0),rospy.Duration(1.)):
            return
        if (frame != 'laser_frame' or frame in (yaml.safe_load(buffer.all_frames_as_yaml()) or {})
                or not buffer.can_transform('base_footprint','base_link',rospy.Time(0),rospy.Duration(1.))):
            raise RuntimeError('field model is missing a connected TF from base_footprint to '+frame)
        # ydlidar_g2/urdf/ydlidar.urdf: base_link -> lidar_link is 80 mm;
        # lidar_link -> laser_frame is 31.72 mm, both without rotation.
        print('Restoring G2 laser_frame for the existing Spark description.',flush=True)
        tf=spawn('lidar_tf',['rosrun','tf2_ros','static_transform_publisher',
                            '0','0','0.11172','0','0','0','base_link','laser_frame',
                            '__name:=suat_g2_laser_frame'])
        if not ready(lambda:buffer.can_transform('base_footprint',frame,rospy.Time(0)),tf,5.):
            raise RuntimeError('G2 laser TF did not start; see lidar_tf.log')
    finally:
        listener.unregister()


def start_field_localization(spawn, logs, *, at_start_a):
    import rosnode
    import rospy

    nodes=set(rosnode.get_node_names())
    topics=dict(rospy.get_published_topics())
    need_localization='/map' not in topics and not {'/map_server','/amcl'}.intersection(nodes)
    if need_localization and not at_start_a:
        raise RuntimeError('automatic localization startup requires the robot at the saved A pose and --at-start-a')

    have_base='/odom' in topics or '/spark_base_server' in nodes
    have_lidar='/scan' in topics or '/ydlidar_g2_node' in nodes
    if need_localization and not (have_base or have_lidar):
        print('Starting field localization.',flush=True)
        return spawn('localization',[sys.executable,'tools/start_field_localization.py',
                                     '--start','--at-start-a','--defer-settle'])

    base_command=missing_base_command(nodes,topics)
    if base_command:
        print('Restoring Spark base while keeping the existing field nodes.',flush=True)
        base=spawn('base_recovery',base_command)
        if not ready(lambda: '/odom' in dict(rospy.get_published_topics()),base,12.):
            raise RuntimeError('Spark base did not restore /odom; see '+str(logs/'base_recovery.log'))
    if not have_lidar:
        require_driver_port('/dev/ydlidar')
        print('Starting the missing lidar while keeping the existing Spark base and TF.',flush=True)
        lidar=spawn('lidar_recovery',['roslaunch','ydlidar_g2','lidar.launch'])
        if not ready(lambda: '/scan' in dict(rospy.get_published_topics()),lidar,12.):
            raise RuntimeError('Lidar did not restore /scan; see '+str(logs/'lidar_recovery.log'))
    restore_g2_transform(spawn)
    if need_localization:
        print('Starting map and AMCL with the running field drivers.',flush=True)
        return spawn('localization',[sys.executable,'tools/start_localization.py',
                                     '--start','--at-start-a','--defer-settle'])
    return None


def _node_workspace(node_name):
    """Return the catkin workspace recorded in a local ROS node environment."""
    import rosgraph
    import xmlrpc.client

    caller = '/suat_competition_pre_enter_check'
    uri = rosgraph.Master(caller).lookupNode(node_name)
    code, message, pid = xmlrpc.client.ServerProxy(uri).getPid(caller)
    if code != 1:
        raise RuntimeError('cannot read PID for %s: %s' % (node_name, message))
    environ = Path('/proc/%d/environ' % int(pid)).read_bytes().split(b'\0')
    values = {}
    for item in environ:
        if b'=' in item:
            key, value = item.split(b'=', 1)
            values[key.decode(errors='replace')] = value.decode(errors='replace')
    for source in values.get('ROS_PACKAGE_PATH', '').split(':'):
        path = Path(source)
        if path.name == 'src' and (path.parent / 'devel').exists():
            return path.parent.resolve()
    return None


def preflight_before_enter(root, configuration, *, to_board=False, wait_for_arm=False):
    """Reject deterministic robot-environment faults before consuming Enter."""
    if not to_board:
        serial_device = configuration.get('arm_serial_device')
        if not serial_device:
            raise RuntimeError('mission configuration has no arm_serial_device')
        device = Path(serial_device)
        if not device.is_char_device() or not os.access(str(device), os.R_OK | os.W_OK):
            if not wait_for_arm:
                raise RuntimeError('arm controller serial device is unavailable before Enter: '
                                   + str(device))
            print('Waiting for arm controller USB before the first Enter. '
                  'Connect and power the arm controller, or press Ctrl+C to cancel.', flush=True)
            while not device.is_char_device() or not os.access(str(device), os.R_OK | os.W_OK):
                time.sleep(.5)
            print('Arm controller USB is ready.', flush=True)

    import rosgraph
    if not rosgraph.is_master_online():
        return
    import rosnode
    nodes = set(rosnode.get_node_names())
    if to_board and '/suat_mission' in nodes:
        raise RuntimeError('an existing mission node is running before Enter')
    foreign = []
    for name in ('/suat_mission', '/suat_navigation_gate', '/move_base'):
        if name not in nodes:
            continue
        try:
            workspace = _node_workspace(name)
        except Exception as exc:
            raise RuntimeError('cannot verify the existing %s before Enter: %s' % (name, exc))
        if workspace is not None and workspace != root.resolve():
            foreign.append('%s=%s' % (name, workspace))
    if foreign:
        raise RuntimeError('existing ROS nodes belong to another workspace before Enter: '
                           + ', '.join(foreign))


def navigate_to_board(root, configuration, keepout_file, logs, planner, station_id=None, *, speed, entered_at):
    """Run the normal navigation leg without starting the mission node."""
    from suat_mission.contracts import ActionContext
    from suat_mission.navigation.board_stations import board_station_candidates
    from suat_mission.navigation.navigation_budget import NavigationBudget
    from suat_mission.navigation.navigation_ros import NavigationPlanError, Navigator
    from suat_mission.navigation.stations import mission_stations

    nav = None
    started = time.monotonic()
    outcome = {'passed': False, 'run_id': logs.name, 'scope': 'to-board',
               'speed': speed, 'planner': planner, 'requested_station': station_id,
               'station_attempts': []}
    try:
        nav = Navigator(root, speed, owner='/suat_mission', planner_mode=planner,
                        keepout_file=keepout_file, comparison=True, trace_directory=logs)
        nav.connect_control()
        station = mission_stations(root,configuration,nav.binding)['Classification_area']['pose']
        if configuration.get('board_station_records_file'):
            records = json.loads((root / configuration['board_station_records_file']).read_text(encoding='utf-8'))
            candidates = board_station_candidates(station, nav.binding, records, forward_4cm=True)[:1]
        else:
            candidates = ({'id': 'active_route', 'pose': station},)
        if station_id is not None:
            candidates = tuple(item for item in candidates if item['id'] == station_id)
            if not candidates:
                raise ValueError('board station not present in this map: ' + station_id)
        budget = NavigationBudget(float(configuration.get('navigation_timeout', 60.)))
        competition_deadline = (entered_at + float(configuration.get('mission_timeout', 600.))
                                - float(configuration.get('startup_delay', 0.))
                                - float(configuration.get('stop_margin', 0.)))
        deadline = budget.deadline(started, competition_deadline)
        outcome.update(budget_s=vars(budget), competition_deadline=competition_deadline,
                       navigation_deadline=deadline)
        for candidate in candidates:
            if time.monotonic() + nav.executor_stop_budget() >= deadline:
                raise TimeoutError('navigation budget exhausted before the next board station')
            planned_at = time.monotonic()
            name = 'Classification_area__' + candidate['id']
            pose = list(candidate['pose'])
            attempt = dict(candidate)
            outcome['station_attempts'].append(attempt)
            start = nav.pose()
            outcome['actual_pose'] = start
            try:
                plan = nav.plan(start, pose, nav.grid())
            except NavigationPlanError as exc:
                attempt.update(error=str(exc), rejected_plan=exc.plan, first_failure_stage='planning',
                               elapsed_s=time.monotonic()-planned_at, actual_pose=start)
                outcome.setdefault('first_failure_stage','planning')
                if str(exc) not in NavigationPlanError.STATION_ERRORS:
                    raise
                continue
            outcome.update(station=name, start_pose=start, goal_pose=pose)
            context = ActionContext(logs.name, name, 'navigate', '', 0, deadline)
            print('Navigating to ' + name, flush=True)
            result = nav.execute_leg({'name': name, 'pose': pose}, plan,
                                     context=context, station_approach=True, budget=budget)
            outcome.update(passed=result['passed'], navigation=result)
            outcome['actual_pose'] = result.get('actual_pose', start)
            if not result['passed']:
                outcome.setdefault('first_failure_stage',result.get('first_failure_stage','navigation'))
            attempt['navigation'] = result
            if not outcome['passed'] and nav.can_try_next_station(result, context):
                continue
            if not outcome['passed']:
                outcome['error'] = result.get('error', 'arrival and stop were not confirmed')
            break
        else:
            outcome['error'] = (outcome.get('navigation', {}).get('error')
                                or 'no classification station had a clear route from Start_A')
    except (Exception, KeyboardInterrupt) as exc:
        outcome['error'] = str(exc) or type(exc).__name__
        outcome.setdefault('first_failure_stage','navigation_prepare')
    finally:
        outcome['elapsed_s'] = time.monotonic()-started
        outcome.setdefault('actual_pose',None)
        phases = []
        for attempt in outcome['station_attempts']:
            leg = attempt.get('navigation')
            if not leg:
                continue
            if leg.get('initial_contact_prefix'):
                phases.append(leg['initial_contact_prefix'])
            phases.append(leg)
        outcome['comparison_metrics'] = {
            'elapsed_s': outcome['elapsed_s'],
            'planned_distance_m': sum((phase.get('plan') or {}).get('path_length_m',0.) for phase in phases),
            'odom_distance_m': sum(phase.get('travel_m',phase.get('distance_m',0.)) or 0. for phase in phases),
            'timeouts': sum(bool(phase.get('timed_out','deadline' in (phase.get('error') or ''))) for phase in phases),
            'odom_turn_reversals': sum(phase.get('odom_turn_reversals',0) for phase in phases),
            'max_observed_cmd_vel_gap_s': max(
                (phase['output_max_gap_s'] for phase in phases if phase.get('output_max_gap_s') is not None),default=None),
            'output_messages': sum(phase.get('output_messages',0) for phase in phases),
        }
        try:
            if nav is not None:
                nav.close()
        finally:
            (logs/'result.json').write_text(json.dumps(outcome,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    message = 'ARRIVED AND STOPPED' if outcome['passed'] else 'NAVIGATION DID NOT PASS: '+outcome['error']
    print(message + ' | ' + str(logs/'result.json'), flush=True)
    return 0 if outcome['passed'] else 1


def main():
    install_cleanup_handlers()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scope',choices=('full','cake-only'),nargs='?',default='full')
    parser.add_argument('--speed',choices=('fast',),default='fast')
    parser.add_argument('--planner',choices=('path',),default='path')
    parser.add_argument('--at-start-a',action='store_true',
                        help='automatically align at the saved A placement after Enter, before motion')
    parser.add_argument('--confirm-start', action='store_true',
                        help='wait for a second Enter after the full test has been prepared')
    parser.add_argument('--to-board',action='store_true',
                        help='one Enter for Start_A to the board station at the selected speed')
    parser.add_argument('--central-survey', action='store_true',
                        help='one Enter for W, N, E, S stationary RGB-D captures')
    parser.add_argument('--board-station', help='fix the recorded station ID for a --to-board comparison')
    parser.add_argument('--amcl-profile', choices=tuple(AMCL_COMPARISON),
                        help='set and record the AMCL thresholds for this A-start run')
    parser.add_argument('--mission-config',type=Path,
                        help='select an alternate mission configuration, including its geometry')
    parser.add_argument('--geometry',type=Path,help='explicit existing measured/baseline geometry resource')
    parser.add_argument('--calibration',type=Path,help='optional factory coefficient profile, read once for this run')
    parser.add_argument('--grasp-source',choices=('official-planar','rgbd-top'),default='official-planar',
                        help='Choose calibrated thefile.txt XY or the measured RGB-D top coordinates')
    parser.add_argument('--calibration-preview',action='store_true',
                        help='launch observations and return without preparing or starting arm/task execution')
    args=parser.parse_args()
    navigation_only = args.to_board or args.central_survey
    if args.confirm_start and (navigation_only or args.calibration_preview or not args.at_start_a):
        parser.error('--confirm-start requires a full A-start test')
    if args.central_survey and args.to_board:
        parser.error('select one navigation survey')
    if navigation_only and (not args.at_start_a or args.calibration_preview):
        parser.error('navigation-only entries require --at-start-a and exclude --calibration-preview')
    if args.board_station and not args.to_board:
        parser.error('--board-station requires --to-board')
    if args.amcl_profile and not args.at_start_a:
        parser.error('--amcl-profile requires --at-start-a')
    root=Path(__file__).resolve().parents[1]
    import yaml
    default_config = 'mission.yaml'
    mission_config=(root/(args.mission_config or Path('src/suat_mission/config')/default_config).expanduser()).resolve()
    if not mission_config.is_file():
        parser.error('mission configuration missing: '+str(mission_config))
    configuration=yaml.safe_load(mission_config.read_text(encoding='utf-8'))
    geometry = None
    if not navigation_only:
        configured_geometry = args.geometry or configuration.get('pickup_geometry_file')
        if not configured_geometry:
            parser.error('mission configuration requires pickup_geometry_file')
        geometry = (root / Path(configured_geometry).expanduser()).resolve()
        if not geometry.is_file():
            parser.error('geometry resource missing: ' + str(geometry))
    sys.path.insert(0,str(root/'src/suat_mission/src'))
    package = str(root/'src/suat_mission')
    result = subprocess.run(['rospack', 'find', 'suat_mission'],
                            capture_output=True, text=True, timeout=10.)
    if result.returncode or Path(result.stdout.strip()).resolve() != Path(package).resolve():
        found = result.stdout.strip() or result.stderr.strip()
        raise RuntimeError('suat_mission resolves to %s; source the devel/setup.bash under %s'
                           % (found, root))
    if not navigation_only:
        from suat_mission.vision.experimental_vision import TEMPLATE_FILES
        templates = root/'src/suat_mission/assets/templates'
        missing = [str(templates/name) for files in TEMPLATE_FILES.values()
                   for name in files if not (templates/name).is_file()]
        if missing:
            raise RuntimeError('missing grasp template files: ' + ', '.join(missing))
    from suat_mission.automation.mission_console import discard_pending_input, main as run_console
    from suat_mission.navigation.navigation_profiles import (
        configured_global_planner, local_planner_settings, speed_profile,
    )
    from suat_mission.navigation.pickup_keepout import KEEP_OUT_FILE
    keepout_file=configuration.get('navigation_keepout_file',KEEP_OUT_FILE)
    original_geometry = geometry
    profile = values = None
    if not navigation_only:
        from suat_mission.automation.scope import select_scope
        from suat_mission.manipulation.official_calibration import bind_official_geometry
        from suat_mission.manipulation.pickup_geometry import PickupGeometry

        configured_profile = args.calibration or configuration.get('official_calibration_profile')
        if not configured_profile:
            parser.error('mission configuration requires official_calibration_profile')
        profile = (root / Path(configured_profile).expanduser()).resolve()
        values = bind_official_geometry(yaml.safe_load(geometry.read_text(encoding='utf-8')),
                                        profile, args.grasp_source)
        binding = PickupGeometry(values)
        models = values['official_planar']['planes']
        missing = [label for label in select_scope(args.scope).labels
                   if binding.grasp_source(label) == 'official-planar'
                   and not any(label in plane['labels'] and plane['top_z_mm'] is not None
                               and plane['image_size'] is not None for plane in models)]
        if missing:
            parser.error('missing thefile.txt calibration for ' + ', '.join(missing))
    entered_at=None
    if not args.calibration_preview:
        if not sys.stdin.isatty():
            parser.error('a live terminal is required for the operator confirmations')
        preflight_before_enter(root, configuration, to_board=navigation_only,
                               wait_for_arm=args.confirm_start)
        # The operator may place the robot after opening the A-start console.
        # Use that Enter for both the localization setup and the prepared run.
        if args.at_start_a:
            discard_pending_input()
            prompt = ('Press Enter once to align at A and navigate to the board station: '
                      if args.to_board else
                      'Place Spark at A facing D. Press Enter once to start: ')
            if args.central_survey:
                prompt = 'Place Spark at A facing D. Press Enter once for W, N, E, S survey: '
            if args.confirm_start:
                prompt = 'Place Spark at A facing D. Press Enter to prepare and align: '
            if input(prompt)!='':
                parser.error('press Enter on an empty line')
            entered_at=time.monotonic()
    entry_scope = 'central-survey' if args.central_survey else 'to-board' if args.to_board else args.scope
    prefix = {'central-survey':'central_array_capture_', 'to-board':'a_to_board_acceptance_'}.get(
        entry_scope, 'competition_start_')
    logs=root/'reports/runs'/(prefix+time.strftime('%Y%m%d_%H%M%S'))
    logs.mkdir(parents=True,exist_ok=False)
    alignment_report=logs/'start_localization.json' if args.at_start_a else None
    geometry=logs/'resolved_geometry.json'
    if values is not None:
        geometry.write_text(json.dumps(values,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    (logs/'resource_selection.json').write_text(json.dumps({
        'scope':entry_scope,
        'workspace_root':str(root), 'ros_package_path':package,
        'base_geometry_file':str(original_geometry) if values is not None else None,
        'resolved_geometry_file':str(geometry) if values is not None else None,
        'mission_config_file':str(mission_config),
        'navigation_keepout_file':keepout_file,
        'official_profile':str(profile) if profile else None,'grasp_xy_source':args.grasp_source,
        'official_files':(values or {}).get('official_planar',{}).get('planes',[]),
        'operator_enter_monotonic':entered_at,
        'navigation_cruise_profile':args.speed,'navigation_planner_mode':args.planner,
        'tracking_runtime':'ros2-jazzy' if os.environ.get('SUAT_ROS2_TRACKER_SOCKET') else 'ros1-noetic',
        'path_control_hz':int(os.environ.get('SUAT_PATH_CONTROL_HZ', '20')),
        'fast_perception':os.environ.get('SUAT_FAST_PERCEPTION')=='true',
        'fast_handoff':os.environ.get('SUAT_FAST_HANDOFF')=='true',
        'parallel_arm':os.environ.get('SUAT_PARALLEL_ARM')=='true',
        'requested_board_station':args.board_station,
        'navigation_sampling':local_planner_settings(args.planner),
        'start_localization_report':str(alignment_report) if alignment_report else None,
        'physical_accuracy':'NOT_TESTED_BY_LOADING'},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print('Run logs: '+str(logs),flush=True)
    spawn = partial(spawn_logged_component, root, logs)

    import rospy
    import rosnode
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    ensure_ros_master(spawn, allow_start=not args.calibration_preview)
    if navigation_only and '/suat_mission' in rosnode.get_node_names():
        raise RuntimeError('an existing mission node owns the official navigation name')
    rospy.init_node('suat_mission' if navigation_only else 'suat_competition_launcher',
                    anonymous=not navigation_only,disable_signals=True)
    def message(topic,timeout=1.):
        try:return json.loads(rospy.wait_for_message(topic,String,timeout=timeout).data)
        except rospy.ROSException:return None
    state=message('/suat/mission/state',.5)
    mission_exists='/suat_mission' in rosnode.get_node_names()
    if (mission_exists and state is not None
            and state.get('workspace_root') not in (None,str(root))):
        raise RuntimeError('the existing mission belongs to another workspace: '
                           + str(state.get('workspace_root')))
    if not navigation_only and mission_exists and state is None:
        raise RuntimeError('existing mission state is unavailable; refusing to replace it')
    if state and any(state.get(key) for key in ('worker_id','preparing','prepared','recovery_required')):
        raise RuntimeError('existing mission is prepared, active or requires recovery; no second worker started')
    nav=message('/suat/navigation/state',1.)
    if (nav and nav.get('workspace_root') not in (None,str(root))):
        raise RuntimeError('the running navigation stack belongs to another workspace: '
                           + str(nav.get('workspace_root')))
    if nav and (nav.get('state')=='ARMED' or nav.get('active_goal')):
        raise RuntimeError('another navigation leg is active')
    if not navigation_only and mission_exists:
        rosnode.kill_nodes(['/suat_mission'])
        time.sleep(.5)
    if not args.calibration_preview:
        def missing_camera():
            return missing_camera_topics(dict(rospy.get_published_topics()), color_only=args.to_board)

        localization=start_field_localization(spawn,logs,at_start_a=args.at_start_a)
        camera=start_rgbd_camera(spawn,rosnode.get_node_names(),dict(rospy.get_published_topics()),
                                 color_only=args.to_board)
        field_topics={'/map','/scan','/odom'}
        if not ready(lambda: field_topics <= dict(rospy.get_published_topics()).keys()
                     and '/amcl' in rosnode.get_node_names(),localization,30.):
            missing=sorted(field_topics-dict(rospy.get_published_topics()).keys())
            raise RuntimeError('field localization unavailable; missing topics=%s, AMCL=%s; logs: %s'
                               % (missing,'/amcl' in rosnode.get_node_names(),logs))
        if not ready(lambda: not missing_camera(),camera,20.):
            raise RuntimeError('RGB-D camera is missing '+', '.join(missing_camera())+'; logs: '+str(logs))

        from sensor_msgs.msg import Image
        image_topics=('/camera/color/image_raw',) if args.to_board else (
            '/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw')
        for topic in image_topics:
            try:
                frame=rospy.wait_for_message(topic,Image,timeout=5.)
            except rospy.ROSException as exc:
                raise RuntimeError('camera topic has no frames before task preparation: '+topic) from exc
            if not frame.width or not frame.height:
                raise RuntimeError('camera topic returned an empty frame: '+topic)

        open_observation_windows(root,spawn,rosnode.get_node_names())
    if alignment_report:
        if any(topic=='/cmd_vel' for topic,_ in rospy.get_published_topics()):
            raise RuntimeError('cannot restore Start_A while a base command source is running')
        if args.amcl_profile:
            set_amcl_comparison(args.amcl_profile,logs/'amcl_profile.json')
        from suat_mission.navigation.localization_settler import restore_start_a
        print('Automatically aligning Start_A while stopped.',flush=True)
        alignment=restore_start_a(root,alignment_report)
        print('Start_A localization '+alignment['status']+': '+str(alignment_report),flush=True)
    expected_global=configured_global_planner(root,'rollout' if args.to_board else args.planner)
    config_dir = root/'src/suat_mission/config'
    expected_grid_path = None
    if expected_global == 'global_planner/GlobalPlanner':
        planner_config = yaml.safe_load((config_dir/'navigation_test.yaml').read_text(encoding='utf-8'))
        expected_grid_path = planner_config['GlobalPlanner']['use_grid_path']
    limits = speed_profile(args.speed)
    def desired_navigation(state):
        return (state and state.get('owner')=='/suat_mission'
                and state.get('speed_profile')=='fast' and state.get('profile')=='field_path'
                and state.get('health') is None
                and state.get('active_goal') is False
                and state.get('inputs_clear') is True
                and state.get('state') in ('DISARMED','LATCHED')
                and state.get('continuous_station_heading') is True
                and state.get('tracking_runtime','ros1-noetic') ==
                    ('ros2-jazzy' if os.environ.get('SUAT_ROS2_TRACKER_SOCKET') else 'ros1-noetic')
                and state.get('fast_handoff',False) ==
                    (os.environ.get('SUAT_FAST_HANDOFF')=='true')
                and state.get('execution_obstacle_policy')=='fixed_map_plan_only'
                and state.get('loaded_footprint_routes') is True
                and state.get('workspace_root') == str(root)
                and state.get('mission_keepout') is True
                and state.get('keepout_file',KEEP_OUT_FILE)==keepout_file
                and state.get('lease_linear_cap_mps')==limits['linear']
                and state.get('lease_angular_cap_radps')==limits['angular']
                and rospy.get_param('/move_base/base_global_planner',None)==expected_global
                and (expected_grid_path is None or
                     rospy.get_param('/move_base/GlobalPlanner/use_grid_path',None)==expected_grid_path))

    nav=message('/suat/navigation/state',1.)
    if (nav and nav.get('workspace_root') not in (None,str(root))):
        raise RuntimeError('the running navigation stack belongs to another workspace: '
                           + str(nav.get('workspace_root')))
    if nav and (nav.get('state')=='ARMED' or nav.get('active_goal')):
        raise RuntimeError('another navigation leg is active')
    if nav is None and '/suat_navigation_gate' in rosnode.get_node_names():
        raise RuntimeError('the running navigation gate did not publish its state')
    if nav and not desired_navigation(nav):
        stopped = rospy.ServiceProxy('/suat_navigation_gate/stop',Trigger)()
        if not stopped.success:
            raise RuntimeError('could not stop the existing navigation stack: '+stopped.message)
        rosnode.kill_nodes([n for n in rosnode.get_node_names() if n in
            ('/move_base','/suat_navigation_gate','/suat_navigation_nodelet_manager','/suat_navigation_smoother')])
        rospy.sleep(1.);nav=None
    proc=None
    if nav is None:
        command=[sys.executable,'tools/start_field_navigation.py','--start','--speed',args.speed,
                 '--planner',args.planner,'--owner','mission','--keepout',keepout_file]
        proc=spawn('navigation',command)
    deadline=time.monotonic()+20.
    while time.monotonic()<deadline:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError('navigation startup failed: '+str(logs/'navigation.log'))
        nav=message('/suat/navigation/state',1.)
        if nav and (nav.get('state')=='ARMED' or nav.get('active_goal')):
            raise RuntimeError('another navigation leg is active')
        if desired_navigation(nav) and nav.get('health') is None:break
    else:
        actual=rospy.get_param('/move_base/base_global_planner',None)
        raise RuntimeError('navigation did not become ready; global planner expected=%s actual=%s; '
                           'gate=%s; see %s' % (expected_global,actual,json.dumps(nav),logs))
    if args.central_survey:
        from central_array_survey import run
        return run(root,configuration,keepout_file,logs,args.planner,speed=args.speed,entered_at=entered_at)
    if args.to_board:
        return navigate_to_board(root,configuration,keepout_file,logs,args.planner,args.board_station,
                                 speed=args.speed,entered_at=entered_at)
    old_scene='/suat_mission_scene'
    if old_scene in rosnode.get_node_names():rosnode.kill_nodes([old_scene]);rospy.sleep(.3)
    mission_command=['roslaunch',str(root/'src/suat_mission/launch/mission.launch'),'workspace_root:='+str(root),
                     'navigation_speed:='+args.speed,
                     'navigation_planner_mode:='+args.planner,'geometry_file:='+str(geometry),
                     'config:='+str(mission_config),
                     'observation_target:=clock']
    process=spawn('mission',mission_command)
    deadline=time.monotonic()+15.
    while time.monotonic()<deadline:
        if process.poll() is not None:raise RuntimeError('formal launch failed: '+str(logs/'mission.log'))
        launched=message('/suat/mission/state',.7)
        if (launched and launched.get('workspace_root') == str(root)
                and launched.get('pickup_geometry_file') == str(geometry)):
            break
    else:raise RuntimeError('formal node did not start: '+str(logs/'mission.log'))
    print('Formal startup logs: '+str(logs),flush=True)
    if args.calibration_preview:
        print('Observation preview only: mission was not prepared or started; no arm task was opened.',flush=True)
        return 0
    sigint_handler = signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        # For a two-Enter start, preparation is outside the budget unless
        # the referee clock was already running at the first Enter.
        clock_anchor = (entered_at if not args.confirm_start or
                        configuration.get('judge_clock_already_running') else None)
        result=run_console(['--scope',args.scope], entered_at=clock_anchor, confirm_start=args.confirm_start)
    finally:
        signal.signal(signal.SIGINT, sigint_handler)
    print('No per-stage commands are needed. Result code: '+str(result),flush=True)
    if result == 1:
        print('Mission finished with an incomplete result. See the saved run report.',flush=True)
    elif result == 130:
        print('Operator stopped the mission. See the saved run report.',flush=True)
    elif result:
        print('Mission ended with an error. See '+str(logs/'mission.log'),flush=True)
    return result


if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:raise SystemExit(130)
    except (EOFError,OSError,RuntimeError,ValueError,subprocess.TimeoutExpired) as exc:print(str(exc),file=sys.stderr);raise SystemExit(2)
