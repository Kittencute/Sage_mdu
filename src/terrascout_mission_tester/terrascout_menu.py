

#!/usr/bin/env python3
"""TerraScout interactive ROS 2 mission tester; no external Python packages."""
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import time
from datetime import datetime
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parent
NAMESPACE = os.environ.get('TERRASCOUT_NAMESPACE', 'terrascout1').strip('/')
BASE = ['ros2', 'run', 'fleet_common', 'send_mission.py', '--namespace', NAMESPACE]
LOG_DIR = ROOT / 'logs'
RESULTS_DIR = ROOT / 'mission_results'
LOCAL_TIMEZONE = ZoneInfo('Europe/Stockholm')
MISSION_ROUTES = {
    '1': ('Mission 1', ['WP1', 'WP2', 'WP3', 'WP4', 'WP5', 'WP6']),
    '2': ('Mission 2', ['WP7', 'WP8', 'WP9', 'WP10', 'WP11', 'WP12']),
    '3': ('Mission 3', ['WP13', 'WP14', 'WP15', 'WP16', 'WP17', 'WP18']),
    '4': ('Mission 4', [
        'WP1', 'WP12', 'WP5', 'WP18', 'WP9', 'WP3', 'WP16', 'WP7', 'WP14', 'WP2',
        'WP20', 'WP11', 'WP4', 'WP17', 'WP8', 'WP19', 'WP6', 'WP13', 'WP10', 'WP15',
    ]),
    '5': ('Västerås 1', ['Vasteras WP1', 'Vasteras WP2']),
    '6': ('Västerås 2', [
        'Vasteras 2 WP06-F', 'Vasteras 2 WP05-E', 'Vasteras 2 WP04-D',
        'Vasteras 2 WP03-C', 'Vasteras 2 WP02-B', 'Vasteras 2 WP01-A',
    ]),
    '7': ('Västerås 3', [
        'Vasteras 3 WP06-F', 'Vasteras 3 WP05-E', 'Vasteras 3 WP04-D',
        'Vasteras 3 WP03-C', 'Vasteras 3 WP02-B', 'Vasteras 3 WP01-A',
    ]),
    '8': ('Västerås 326 P', [
        'Vasteras 326 P WP06-F', 'Vasteras 326 P WP05-E', 'Vasteras 326 P WP04-D',
        'Vasteras 326 P WP03-C', 'Vasteras 326 P WP02-B', 'Vasteras 326 P WP01-A',
    ]),
}


def command_in_ros_environment(args):
    ros2 = shutil.which('ros2')
    if ros2:
        package = subprocess.run([ros2, 'pkg', 'prefix', 'fleet_common'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 check=False)
        if package.returncode == 0:
            return args
    make = shutil.which('make')
    if not make:
        raise FileNotFoundError('ROS 2 cannot find fleet_common and make is unavailable')
    return [make, 'exec', f'COMMAND={shlex.join(args)}']


def load_waypoints():
    with (ROOT / 'waypoints.json').open(encoding='utf-8') as f:
        raw = json.load(f)
    result = {}
    for name, pair in raw.items():
        lat, lon = map(float, pair)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f'Invalid coordinates for {name}')
        result[name] = f'{lat:.8f},{lon:.8f}'
    return result


def choose_waypoints(waypoints, multiple=True):
    names = list(waypoints)
    print('\nAvailable test waypoints:')
    for i, name in enumerate(names, 1):
        print(f'  {i}. {name}: {waypoints[name]}')
    prompt = 'Waypoint numbers (e.g. 1 3 5; Enter to cancel): ' if multiple else 'Waypoint number (Enter to cancel): '
    tokens = input(prompt).replace(',', ' ').split()
    if not tokens:
        return []
    try:
        indices = [int(x) for x in tokens]
        if not multiple and len(indices) != 1:
            raise ValueError('Choose exactly one waypoint')
        if not all(1 <= i <= len(names) for i in indices):
            raise ValueError('Waypoint number out of range')
        if len(set(indices)) != len(indices):
            raise ValueError('Duplicate waypoints are not allowed')
    except ValueError as exc:
        print(f'Invalid selection: {exc}')
        return []
    selected = [(names[i - 1], waypoints[names[i - 1]]) for i in indices]
    print('Selected:', ' -> '.join(name for name, _ in selected))
    return selected


def run_command(args):
    try:
        command = command_in_ros_environment(args)
        print('\nRunning:', ' '.join(command))
        return subprocess.run(command, check=False).returncode
    except FileNotFoundError as exc:
        print(f'Cannot run ROS command: {exc}. Start the stack with make up first.')
        return 127
    except KeyboardInterrupt:
        print('\nCommand interrupted.')
        return 130


def start_mission(args, run_dir=None):
    log_dir = run_dir if run_dir is not None else LOG_DIR
    log_dir.mkdir(parents=True, exist_ok=True)
    logfile = log_dir / 'mission_client.log' if run_dir is not None else log_dir / f'mission_{time.strftime("%Y%m%d_%H%M%S")}.log'
    print('Mission output:', logfile)
    try:
        command = command_in_ros_environment(args)
        print('\nStarting:', ' '.join(command))
        with logfile.open('w', encoding='utf-8') as output:
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
        print(f'Mission client started (PID {process.pid}). This does NOT confirm mission acceptance.')
        print('Check Foxglove and the log for acceptance/navigation status.')
    except FileNotFoundError as exc:
        print(f'Cannot start mission: {exc}. Start the stack with make up first.')


def send_mission(waypoints, mode):
    print('\nSelect mission route:')
    for key, (name, _) in MISSION_ROUTES.items():
        print(f'  {key}. {name}')
    mission_choice = input('Mission [1]: ').strip() or '1'
    if mission_choice not in MISSION_ROUTES:
        print('Cancelled: invalid mission')
        return
    mission_name, route = MISSION_ROUTES[mission_choice]
    missing = [name for name in route if name not in waypoints]
    if missing:
        print(f'Cannot send {mission_name}; missing waypoints: {", ".join(missing)}')
        return
    selected = [(name, waypoints[name]) for name in route]
    if not selected:
        print('No test waypoints are configured.')
        return
    print(f'\nSending {mission_name} ({mode}) with {len(selected)} waypoints.')
    print('\nFinal destination:')
    print('  1. Return to mission start (default)')
    print('  2. Saved Home')
    print('  3. No explicit return/home flag')
    choice = input('Select [1]: ').strip() or '1'
    if choice not in ('1', '2', '3'):
        print('Cancelled: invalid destination')
        return
    destination = {'1': ['--return'], '2': ['--home'], '3': []}[choice]
    args = BASE + [f'--{mode}'] + destination + [coord for _, coord in selected]
    started = datetime.now(LOCAL_TIMEZONE)
    run_dir = RESULTS_DIR / f"mission_{started.strftime('%Y%m%d_%H%M%S')}"
    run_dir.mkdir(parents=True, exist_ok=False)
    route = {
        'mission_name': mission_name,
        'mission_preset': mission_choice,
        'ordering_mode': mode,
        'final_destination_option': {'1': 'return_to_start', '2': 'saved_home', '3': 'none'}[choice],
        'waypoints': [{'name': name, 'coordinates': list(map(float, coord.split(',')))}
                      for name, coord in selected],
    }
    (run_dir / 'waypoints.json').write_text(json.dumps(route, indent=2) + '\n', encoding='utf-8')
    metadata = {
        'bundle_created_at': started.isoformat(timespec='seconds'),
        'namespace': NAMESPACE,
        'mission_name': mission_name,
        'mission_preset': mission_choice,
        'ordering_mode': mode,
        'final_destination_option': route['final_destination_option'],
        'mission_client_status': 'started_unconfirmed',
        'mission_client_log': 'mission_client.log',
    }
    (run_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
    print('Mission result bundle:', run_dir)
    start_mission(args, run_dir)


def add_waypoint(waypoints):
    selected = choose_waypoints(waypoints, multiple=False)
    if not selected:
        return
    print('Add mode: 1. Ordered (append after unvisited)  2. Unordered (request reorder)')
    choice = input('Select [1]: ').strip() or '1'
    if choice not in ('1', '2'):
        print('Cancelled')
        return
    mode = 'ordered' if choice == '1' else 'unordered'
    run_command(BASE + ['--add', f'--{mode}', selected[0][1]])
    print('Note: the add command publishes a topic; verify it was received in mission server logs.')


def send_map_clicked_mission():
    print('\nIn Foxglove, use the 3D panel Publish Point or Publish Pose tool.')
    print('Repeat once per destination, then confirm the numbered markers are visible.')
    print('  1. Send in click order')
    print('  2. Reorder as unordered')
    choice = input('Select [1] (Enter cancels): ').strip()
    if choice not in ('1', '2'):
        print('Cancelled.')
        return
    mode = 'ordered' if choice == '1' else 'unordered'
    confirm = input(
        f'Send the Foxglove-staged {mode} mission? This may move the robot. '
        'Press 1 to confirm (Enter cancels): '
    ).strip()
    if confirm != '1':
        print('Cancelled.')
        return
    service = f'/{NAMESPACE}/mission_waypoints/send_{mode}'
    args = ['ros2', 'service', 'call', service, 'std_srvs/srv/Trigger', '{}']
    try:
        command = command_in_ros_environment(args)
        print('\nRunning:', ' '.join(command))
        result = subprocess.run(command, check=False, capture_output=True, text=True)
        output = result.stdout + result.stderr
        print(output, end='' if output.endswith('\n') else '\n')
        if result.returncode != 0:
            print('Could not call the map-click mission service.')
        elif 'success=False' in output:
            if 'no clicked waypoints collected' in output:
                print(
                    'No map-click waypoints reached the mission server. '
                    'In the 3D panel, use Publish Point or Publish Pose; repeat for each '
                    'destination and check that numbered waypoint markers appear before sending.'
                )
            else:
                print('The mission server rejected the request; no mission was submitted.')
        elif 'success=True' in output:
            waypoint_match = re.search(r'WAYPOINTS_JSON=(\[\[.*?\]\])', output)
            if waypoint_match:
                try:
                    coordinates = json.loads(waypoint_match.group(1))
                    started = datetime.now(LOCAL_TIMEZONE)
                    run_dir = RESULTS_DIR / f"mission_{started.strftime('%Y%m%d_%H%M%S')}"
                    run_dir.mkdir(parents=True, exist_ok=False)
                    route = {
                        'mission_name': 'Foxglove map-click mission',
                        'mission_preset': 'foxglove_clicks',
                        'ordering_mode': mode,
                        'final_destination_option': 'return_to_start',
                        'waypoints': [
                            {'name': f'Click {index}', 'coordinates': pair}
                            for index, pair in enumerate(coordinates, start=1)
                        ],
                    }
                    (run_dir / 'waypoints.json').write_text(
                        json.dumps(route, indent=2) + '\n', encoding='utf-8'
                    )
                    metadata = {
                        'bundle_created_at': started.isoformat(timespec='seconds'),
                        'namespace': NAMESPACE,
                        'mission_name': route['mission_name'],
                        'mission_preset': route['mission_preset'],
                        'ordering_mode': mode,
                        'final_destination_option': 'return_to_start',
                        'mission_client_status': 'submitted_unconfirmed',
                        'mission_client_log': 'mission_client.log',
                        'submission_response': output.strip(),
                    }
                    (run_dir / 'metadata.json').write_text(
                        json.dumps(metadata, indent=2) + '\n', encoding='utf-8'
                    )
                    (run_dir / 'mission_client.log').write_text(
                        output, encoding='utf-8'
                    )
                    print(f'Clicked waypoint bundle saved: {run_dir}')
                except (ValueError, OSError) as exc:
                    print(f'Could not save clicked waypoint bundle: {exc}')
            else:
                print('Waypoint coordinates were not returned by the mission server; no bundle was saved.')
            print(
                'The server accepted the request. This is not confirmation that the '
                'mission action was accepted or completed; verify mission state in Foxglove.'
            )
        else:
            print('Service response was inconclusive; verify mission state in Foxglove.')
    except FileNotFoundError as exc:
        print(f'Cannot run ROS command: {exc}. Start the stack with make up first.')
    except KeyboardInterrupt:
        print('\nCommand interrupted.')


def clear_map_clicked_waypoints():
    confirm = input(
        'Clear staged Foxglove waypoint clicks? Enter 1 to confirm: '
    ).strip()
    if confirm != '1':
        print('Cancelled.')
        return
    service = f'/{NAMESPACE}/mission_waypoints/clear'
    run_command(['ros2', 'service', 'call', service, 'std_srvs/srv/Trigger', '{}'])


def set_home(waypoints):
    selected = choose_waypoints(waypoints, multiple=False)
    if selected:
        run_command(BASE + ['--sethome', selected[0][1]])
        print('Saved Home may reset when the mission server restarts.')


def manage_keepout(waypoints):
    print('\nKeepout zone: 1. Create/update  2. List all  3. Delete  0. Cancel')
    action = input('Action: ').strip()
    if action == '0' or not action:
        return
    if action not in ('1', '2', '3'):
        print('Choose 1, 2, 3, or 0.')
        return
    if action == '2':
        run_command([
            'ros2', 'run', 'fleet_common', 'keepout_zone.py',
            '--namespace', NAMESPACE, '--list',
        ])
        return
    label = input('Zone label (any name, e.g. tree_line or test_zone): ').strip()
    if not label:
        print('Cancelled: label is required.')
        return
    args = ['ros2', 'run', 'fleet_common', 'keepout_zone.py', '--namespace', NAMESPACE,
            '--label', label]
    if action == '3':
        run_command(args + ['--clear'])
        return

    print('\nZone center: 1. Use a test waypoint  2. Enter latitude/longitude')
    location_choice = input('Location [1]: ').strip() or '1'
    if location_choice == '1':
        selected = choose_waypoints(waypoints, multiple=False)
        if not selected:
            return
        name, coord = selected[0]
        latitude, longitude = coord.split(',')
        center_description = f'{name} ({latitude}, {longitude})'
    elif location_choice == '2':
        name = None
        try:
            latitude = input('Latitude (WGS84 degrees): ').strip()
            longitude = input('Longitude (WGS84 degrees): ').strip()
            latitude_value, longitude_value = float(latitude), float(longitude)
            if not math.isfinite(latitude_value) or not -90 <= latitude_value <= 90:
                raise ValueError('latitude must be finite and between -90 and 90')
            if not math.isfinite(longitude_value) or not -180 <= longitude_value <= 180:
                raise ValueError('longitude must be finite and between -180 and 180')
            latitude, longitude = str(latitude_value), str(longitude_value)
            center_description = f'({latitude}, {longitude})'
        except ValueError as exc:
            print(f'Cancelled: invalid coordinates ({exc}).')
            return
    else:
        print('Cancelled: choose 1 or 2.')
        return
    try:
        x_length = float(input('X length in metres: ').strip())
        y_length = float(input('Y length in metres: ').strip())
        yaw = float(input('Yaw in degrees [0]: ').strip() or '0')
        if not all(map(math.isfinite, (x_length, y_length, yaw))):
            raise ValueError('dimensions and yaw must be finite numbers')
        if x_length <= 0 or y_length <= 0:
            raise ValueError('zone lengths must be greater than zero')
    except ValueError as exc:
        print(f'Cancelled: invalid zone geometry ({exc}).')
        return
    print(f'Upserting {label!r} centered on {center_description}.')
    run_command(args + [
        '--latitude', latitude, '--longitude', longitude,
        '--x-length', str(x_length), '--y-length', str(y_length), '--yaw-deg', str(yaw),
    ])


def control_mission(request):
    return run_command([
        'ros2', 'service', 'call', f'/{NAMESPACE}/control_mission',
        'fleet_interfaces/srv/ControlMission', f'{{request: {request}}}',
    ])


def set_localization_fault(inject):
    """Control the simulation-only GNSS shim fault gate."""
    action = "INJECT" if inject else "CLEAR"
    if inject:
        print("WARNING: this intentionally makes simulated localization invalid.")
        print("An active autonomous mission should stop/abort; use only in simulation.")
        if input("Type INJECT to continue: ").strip() != "INJECT":
            print("Cancelled.")
            return 1
    result = run_command([
        'ros2', 'service', 'call',
        f'/{NAMESPACE}/gnss_shim/set_localization_fault',
        'std_srvs/srv/SetBool', f'{{data: {str(bool(inject)).lower()}}}',
    ])
    if result != 0:
        print(f'{action} failed. This service is available only when the simulation GNSS shim is running.')
    return result


def resume_autonomy():
    result = run_command([
        'ros2', 'service', 'call',
        f'/{NAMESPACE}/resume_autonomy', 'std_srvs/srv/Trigger', '{}',
    ])
    if result != 0:
        print('Autonomy unlock failed. Keep stopped and inspect service logs.')
        return result
    print('Requesting mission resume (requires cleared localization fault and a fresh valid path).')
    return control_mission(2)


def inspect_mission_state():
    print(f'\nMission state for /{NAMESPACE}/mission_state (waiting up to 5 seconds):')
    args = [
        'ros2', 'topic', 'echo', '--once', '--timeout', '5.0',
        '--qos-durability', 'transient_local',
        f'/{NAMESPACE}/mission_state', 'fleet_interfaces/msg/MissionState',
    ]
    try:
        command = command_in_ros_environment(args)
        result = subprocess.run(command, check=False, capture_output=True, text=True, timeout=8)
    except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
        print(f'Could not get mission state: {exc}')
        return 1
    if result.returncode != 0 or not result.stdout.strip():
        detail = result.stderr.strip()
        print('No mission state received. Check that mission_server is running and publishing.')
        if detail:
            print(f'Detail: {detail.splitlines()[-1]}')
        return result.returncode or 1

    message = result.stdout

    def scalar(name, default='?'):
        match = re.search(rf'(?m)^{re.escape(name)}:\s*(.*)$', message)
        return match.group(1).strip().strip("'\"") if match else default

    def sequence(name):
        match = re.search(rf'(?ms)^{re.escape(name)}:\s*\n((?:\s+-\s+.*\n?)*)', message)
        if not match:
            return []
        return [item.strip() for item in re.findall(r'^\s+-\s+(.*)$', match.group(1), re.M)]

    mission_labels = {
        '0': 'IDLE', '1': 'RUNNING', '2': 'PAUSED',
        '3': 'FINISHED', '4': 'FAILED', '5': 'ABORTED',
    }
    command_labels = {
        '0': 'WAITING', '1': 'RUNNING', '2': 'PAUSED',
        '3': 'FINISHED', '4': 'FAILED', '5': 'ABORTED',
    }
    mission_status = scalar('mission_status')
    current_id = scalar('current_command_id')
    ready = scalar('ready').lower() == 'true'
    print(f"Mission: {scalar('mission_id')} — {mission_labels.get(mission_status, f'UNKNOWN ({mission_status})')}")
    print(f"Current command: {current_id}")
    print(f"Readiness: {'READY' if ready else 'NOT READY'}")
    if not ready and scalar('not_ready_reason', ''):
        print(f"  Reason: {scalar('not_ready_reason')}")
    if scalar('failure_reason', ''):
        print(f"Failure: {scalar('failure_reason')}")

    command_ids = sequence('command_ids')
    command_statuses = sequence('command_status')
    if command_ids:
        print('Commands:')
        for index, command_id in enumerate(command_ids):
            status = command_statuses[index] if index < len(command_statuses) else '?'
            marker = '  < current' if command_id == current_id else ''
            label = command_labels.get(status, f'UNKNOWN ({status})')
            print(f'  #{command_id}: {label}{marker}')
    return 0


def main():
    try:
        waypoints = load_waypoints()
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f'Cannot load waypoints.json: {exc}', file=sys.stderr)
        return 1
    while True:
        print(f'''\n========== TERRASCOUT MISSION TESTER ({NAMESPACE}) ==========
     1. Send ORDERED mission       2. Send UNORDERED mission
     3. Add waypoint               4. Clear / cancel mission
     5. Go to saved Home           6. Set saved Home
     7. Resume autonomy            8. Show test waypoints
     9. Suspend mission           10. Show mission state
    11. Keepout zone CRUD          12. Inject localization fault
    13. Clear localization fault  14. Send Foxglove map clicks
    15. Clear staged map clicks    0. Exit''')
        try:
            choice = input('Select: ').strip()
            if choice == '1':
                send_mission(waypoints, 'ordered')
            elif choice == '2':
                send_mission(waypoints, 'unordered')
            elif choice == '3':
                add_waypoint(waypoints)
            elif choice == '4':
                run_command(BASE + ['--clear'])
            elif choice == '5':
                start_mission(BASE + ['--home'])
            elif choice == '6':
                set_home(waypoints)
            elif choice == '7':
                resume_autonomy()
            elif choice == '8':
                for name, coord in waypoints.items():
                    print(f'{name}: {coord}')
            elif choice == '9':
                control_mission(1)
            elif choice == '10':
                inspect_mission_state()
                print(f'Persistent snapshots are in /run/sage/{NAMESPACE}/ inside the robot container.')
                print('Files: mission_state.json and keepout_zones.json')
            elif choice == '11':
                manage_keepout(waypoints)
            elif choice == '12':
                set_localization_fault(True)
            elif choice == '13':
                set_localization_fault(False)
            elif choice == '14':
                send_map_clicked_mission()
            elif choice == '15':
                clear_map_clicked_waypoints()
            elif choice == '0':
                return 0
            else:
                print('Choose an option from 0 to 13.')
        except (KeyboardInterrupt, EOFError):
            print('\nExiting menu (any started mission client may continue).')
            return 0


if __name__ == '__main__':
    sys.exit(main())

