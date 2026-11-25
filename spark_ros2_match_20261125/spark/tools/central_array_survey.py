"""Visit the four recorded pickup sides and capture each stationary view."""
import json
import math
from pathlib import Path
import subprocess
import sys
import time

from suat_mission.contracts import ActionContext
from suat_mission.navigation.navigation_budget import NavigationBudget
from suat_mission.navigation.navigation_ros import NavigationPlanError, Navigator
from suat_mission.navigation.stations import mission_stations


STATIONS = tuple('Sorting_' + side for side in 'WNES')


def run(root, config, keepout_file, logs, planner, *, speed, entered_at):
    result = dict(stations={}, completed=False)
    nav = None
    budget = NavigationBudget(float(config.get('navigation_timeout', 60.)))
    deadline = entered_at + float(config.get('mission_timeout', 600.))
    try:
        nav = Navigator(root, speed, owner='/suat_mission', planner_mode=planner,
                        keepout_file=keepout_file, comparison=True)
        nav.connect_control()
        stations = mission_stations(root, config, nav.binding)
        for station in STATIONS:
            entry = result['stations'][station] = dict(attempts=[], captured=False)
            x, y, yaw = stations[station]['pose']
            until = budget.deadline(time.monotonic(), deadline)
            print('Survey station ' + station, flush=True)
            for index, backoff in enumerate((0., .05, .10, .15, .20)):
                if time.monotonic() + nav.executor_stop_budget() >= until:
                    break
                goal = [x - backoff * math.cos(yaw), y - backoff * math.sin(yaw), yaw]
                attempt = dict(pose=goal, backoff_m=backoff)
                entry['attempts'].append(attempt)
                try:
                    plan = nav.plan(nav.pose(), goal, nav.grid(), align_goal_yaw=True)
                except NavigationPlanError as exc:
                    attempt.update(error=str(exc))
                    if (str(exc) not in NavigationPlanError.STATION_ERRORS
                            and str(exc) != 'goal body overlaps central pickup keepout'):
                        raise
                    continue
                context = ActionContext(logs.name, station + ':' + str(index), 'navigate', '', 0, until)
                report = nav.execute_leg({'name': station, 'pose': goal}, plan,
                                         context=context, station_approach=True, budget=budget)
                attempt['navigation'] = report
                if report.get('passed') and report.get('stationary') and report.get('output_released'):
                    with (logs / (station + '_capture.log')).open('w') as output:
                        capture = subprocess.run([sys.executable, '-B',
                            str(Path(__file__).with_name('capture_central_station.py')),
                            station, '--output', str(logs)], stdout=output, stderr=subprocess.STDOUT, timeout=27.)
                    entry['captured'] = capture.returncode == 0
                    print(('Captured ' if entry['captured'] else 'Capture failed at ') + station, flush=True)
                    break
                if not nav.can_try_next_station(report, context):
                    raise RuntimeError(report.get('error') or 'could not verify the base stopped and released')
            if not entry['captured']:
                print('No usable capture for ' + station + '. See the station report.', flush=True)
        result['completed'] = all(entry['captured'] for entry in result['stations'].values())
    except Exception as exc:
        result['error'] = str(exc)
        print('Survey stopped: ' + str(exc), flush=True)
    finally:
        try:
            if nav is not None:
                nav.close()
        finally:
            (logs / 'survey_result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('Survey report: ' + str(logs / 'survey_result.json'), flush=True)
    return 0 if result['completed'] else 1
