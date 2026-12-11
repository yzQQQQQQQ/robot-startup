#!/usr/bin/env python3
"""Start ROS drivers, cameras, navigation and the optional arm stack on one board."""
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
MACHINE_ID = Path('/etc/machine-id')
ARM_NODES = ('/controller_manager', '/move_group')
ARM_CONTROLLERS = {
    'joint_state_broadcaster', 'left_arm_controller', 'right_arm_controller',
    'left_gripper_controller', 'right_gripper_controller',
}


@dataclass(frozen=True)
class Group:
    args: tuple
    nodes: tuple
    lifecycle: tuple = ()


def launch(package, entry, nodes, *args, lifecycle=(), invocation='launch'):
    return Group(('ros2', invocation, package, entry, *args), tuple(nodes), lifecycle)


def service_plan(profile, arm):
    if profile['role'] == 'x5':
        if arm != 'off':
            raise ValueError('The arm stack runs on Orin')
        groups = {
            'base': launch('turn_on_wheeltec_robot', 'turn_on_wheeltec_robot.launch.py', ['/wheeltec_robot']),
            'lidar': launch('turn_on_wheeltec_robot', 'wheeltec_lidar.launch.py', ['/scan_filter_chain']),
            'lift': launch('em_lift_driver', 'lift_control.launch.py', ['/lift_controller']),
            'pan_tilt': launch('em_pan_tilt_driver', 'servo_launch.py', ['/servo_serial_node']),
            'tts': launch('em_sherpa_tts', 'tts_launch.py', ['/tts_node']),
            'localization': launch('em_robot_navigation', 'localization.launch.py', ['/map_server', '/amcl'],
                                   'map:=' + str(Path(profile.get('map_file', '')).expanduser().resolve()),
                                   lifecycle=('map_server', 'amcl')),
            'navigation': launch('em_robot_navigation', 'navigation.launch.py',
                                 ['/bt_navigator', '/controller_server', '/planner_server'],
                                 lifecycle=('bt_navigator', 'controller_server', 'planner_server')),
        }
    else:
        c = profile['camera']
        dims = ('color_width', 'color_height', 'depth_width', 'depth_height')
        if any(type(c[k]) is not int or c[k] <= 0 for k in (*dims, 'fps')):
            raise ValueError('Camera sizes and frame rate must be positive integers')
        groups = {
            'head': launch('orbbec_camera', 'gemini2.launch.py', ['/camera/camera'],
                           'camera_name:=camera', 'depth_registration:=true', 'enable_frame_sync:=true',
                           *(f'{k}:={c[k]}' for k in dims),
                           f'color_fps:={c["fps"]}', f'depth_fps:={c["fps"]}',
                           'enable_ir:=false', 'enable_accel:=false', 'enable_gyro:=false',
                           'enable_sync_output_accel_gyro:=false', 'enable_point_cloud:=false', 'publish_tf:=false'),
            'wrists': launch('usb_cam', 'dual_camera.launch.py', ['/left/camera', '/right/camera']),
            'led': launch('rgb_light_driver', 'rgb_light_node', ['/rgb_light_node'], invocation='run'),
            'asr': launch('em_sherpa_asr', 'asr.launch.py', ['/voice_node']),
        }
    selected = profile['components']
    if (not isinstance(selected, list) or not selected or len(selected) != len(set(selected))
            or not set(selected).issubset(groups)):
        raise ValueError(f'Invalid component list. Choices: {", ".join(groups)}')
    for group, needs in (('localization', {'base', 'lidar'}), ('navigation', {'localization'})):
        if group in selected and not needs.issubset(selected):
            raise ValueError(f'{group} requires {", ".join(sorted(needs))} in components')
    plan = [(name, group) for name, group in groups.items() if name in selected]
    if arm == 'planning':
        plan.append(('arm', Group(('ros2', 'launch', str(ROOT/'arm_services.launch.py')), ARM_NODES)))
    if arm == 'real':
        plan.append(('arm', launch('em_robot_moveit_config', 'demo.launch.py', ARM_NODES,
                                   'simulation:=false', 'hardware:=can', 'use_rviz:=false')))
    return plan


def read_profile(path, bound=True):
    profile = json.loads(path.read_text(encoding='utf-8-sig'))
    if profile.get('role') not in ('orin', 'x5'):
        raise ValueError('Set role to orin or x5')
    domain = profile.get('domain_id')
    if type(domain) is not int or not 0 <= domain <= 101:
        raise ValueError('Use the same ROS domain between 0 and 101 on both boards')
    service_plan(profile, 'off')
    if bound and profile.get('machine_id') != MACHINE_ID.read_text().strip():
        raise ValueError('Profile is not enrolled on this board')
    return profile


def require_file(value, description):
    path = Path(value or '.').expanduser().resolve()
    if not path.is_file() or not os.access(path, os.R_OK):
        raise ValueError(f'{description} is not a readable file: {path}')
    return path


def ros_environment(profile):
    setups = [require_file(path, 'ROS setup file') for path in
              ['/opt/ros/humble/setup.bash', *profile['overlays']]]
    dds = require_file(profile.get('dds_file'), 'DDS XML')
    if not any(e.tag.rsplit('}', 1)[-1] == 'Domain' for e in ET.parse(dds).getroot().iter()):
        raise ValueError(f'Cyclone DDS XML has no Domain: {dds}')
    keys = {'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH',
            'ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION', 'CYCLONEDDS_URI', 'ROS_DOMAIN_ID',
            'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'LD_LIBRARY_PATH'}
    env = {key: value for key, value in os.environ.items() if key not in keys}
    settings = dict(ROS_DOMAIN_ID=str(profile['domain_id']), ROS_LOCALHOST_ONLY='0',
                    RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=dds.as_uri())
    env.update(settings)
    result = subprocess.run(
        ['bash', '--noprofile', '--norc', '-c',
         'for setup in "$@"; do source "$setup" >&2 || exit $?; done; env -0',
         'robot-startup', *map(str, setups)], env=env, check=True, capture_output=True, timeout=25)
    resolved = dict(item.split('=', 1) for item in result.stdout.decode().split('\0') if item)
    resolved.update(settings)
    return resolved


def probe(env, mode):
    result = subprocess.run([sys.executable, str(ROOT/'ros_probe.py'), mode], env=env,
                            capture_output=True, text=True, timeout=20)
    if result.returncode or not result.stdout.strip():
        raise RuntimeError(f'ROS probe failed: {result.stderr.strip()}')
    return json.loads(result.stdout.strip().splitlines()[-1])


def processes():
    for p in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            yield p.read_bytes().decode(errors='replace').rstrip('\0').split('\0')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def launch_present(group):
    args = group.args[1:4]
    return any(Path(word).name == 'ros2' and tuple(p[i+1:i+1+len(args)]) == args
               for p in processes() for i, word in enumerate(p))


def arm_process_present():
    return any(Path(p[0]).name in {'ros2_control_node', 'move_group'} for p in processes())


def can_settings(role):
    if role == 'x5':
        return {'can0': ('bitrate', '1000000', 'dbitrate', '5000000', 'fd', 'on')}
    return {d: ('bitrate', '500000', 'restart-ms', '100') for d in ('can1', 'can2')}


def ip_details(dev):
    return subprocess.check_output(['ip', '-details', 'link', 'show', 'dev', dev], text=True)


def can_is_up(output):
    flags = re.search(r'<([^>]+)>', output)
    return bool(flags and 'UP' in flags.group(1).split(','))


def can_matches(dev, setting, output):
    speed = re.search(r'(?m)^\s+bitrate (\d+)\b', output)
    if not can_is_up(output) or 'state ERROR-ACTIVE' not in output or not speed or speed[1] != setting[1]:
        return False
    if dev == 'can0':
        data = re.search(r'(?m)^\s+dbitrate (\d+)\b', output)
        return bool(data and data[1] == setting[3] and 'can <FD>' in output)
    return bool(re.search(r'\brestart-ms 100\b', output) and re.search(r'\bqlen 1000\b', output)
                and 'can <FD>' not in output)


def require_can(role, empty_queue=False):
    for dev, setting in can_settings(role).items():
        if not can_matches(dev, setting, ip_details(dev)):
            raise RuntimeError(f'{dev} is down, faulty, or differs from the vendor CAN configuration')
        if empty_queue:
            queue = subprocess.check_output(['tc', '-s', 'qdisc', 'show', 'dev', dev], text=True)
            if not re.search(r'\bbacklog 0b 0p\b', queue):
                raise RuntimeError(f'{dev} send queue is not empty')


def configure_can(role):
    driver = 'ros2_control_node' if role == 'orin' else 'lift_controller_node'
    if any(Path(p[0]).name == driver for p in processes()):
        raise RuntimeError('A controller is running. CAN was left unchanged.')
    pending = []
    for dev, setting in can_settings(role).items():
        details = ip_details(dev)
        if can_matches(dev, setting, details):
            continue
        if can_is_up(details):
            raise RuntimeError(f'{dev} is already up with a fault or other settings. Use the recovery procedure.')
        pending.append((dev, setting))
    for dev, setting in pending:
        subprocess.run(['sudo', 'ip', 'link', 'set', 'dev', dev, 'type', 'can', *setting], check=True)
        if role == 'orin':
            subprocess.run(['sudo', 'ip', 'link', 'set', 'dev', dev, 'txqueuelen', '1000'], check=True)
        subprocess.run(['sudo', 'ip', 'link', 'set', 'dev', dev, 'up'], check=True)
    require_can(role)
    print('CAN is ready. No enable command sent.')


def startup_can(profile, arm):
    role = profile['role']
    enabled = 'lift' in profile['components'] if role == 'x5' else arm == 'real'
    return can_settings(role) if enabled else {}


def configure_startup_can(profile, arm):
    if any(not can_is_up(ip_details(device)) for device in startup_can(profile, arm)):
        configure_can(profile['role'])


def graph_status(group, state):
    expected = set(group.nodes)
    duplicates = expected.intersection(state['duplicates'])
    if duplicates:
        raise RuntimeError(f'Duplicate ROS nodes: {", ".join(sorted(duplicates))}')
    found = expected.intersection(state['nodes'])
    return 'present' if found == expected else 'partial' if found else 'missing'


def ready(name, group, state, arm, map_path):
    if graph_status(group, state) != 'present':
        return False
    if name == 'arm':
        hardware = state.get('hardware')
        if not isinstance(hardware, list) or not hardware:
            return False
        if arm == 'planning':
            return state.get('execution') is False and all(x['state'] == 'unconfigured' for x in hardware)
        controllers = state.get('controllers', {})
        return all(x['state'] == 'active' for x in hardware) and all(
            controllers.get(name) == 'active' for name in ARM_CONTROLLERS)
    if name == 'localization':
        configured = state.get('map_file')
        if not isinstance(configured, str) or not configured:
            return False
        if Path(configured).resolve() != map_path:
            raise RuntimeError(f'Map server is configured for {configured}; expected {map_path}')
    return all(state.get(key) == 'active' for key in group.lifecycle)


def wait_ready(name, group, env, arm, map_path, seconds, child=None):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        if child is not None and child.poll() is not None:
            raise RuntimeError(f'{name} launch exited with code {child.returncode}. Check its log.')
        state = probe(env, 'state' if group.lifecycle or name == 'arm' else 'graph')
        if ready(name, group, state, arm, map_path):
            print(f'{name}: ready', flush=True)
            return
    raise RuntimeError(f'{name} is not ready. Check the driver log and status before retrying.')


def start(profile, plan, env, arm, map_path, *, confirm_home=True):
    if datetime.now().year < 2025:
        raise RuntimeError('Board clock is unset. Synchronize Orin and X5 first.')
    if profile['role'] == 'x5' and startup_can(profile, arm):
        require_can('x5')
    logs = ROOT/'logs'
    logs.mkdir(exist_ok=True)
    for name, group in plan:
        status = graph_status(group, probe(env, 'graph'))
        if status == 'present':
            print(f'{name}: existing nodes found', flush=True)
            wait_ready(name, group, env, arm, map_path, 15)
            if name == 'arm' and arm == 'real':
                require_can('orin', empty_queue=True)
            continue
        if status == 'partial' or launch_present(group) or (name == 'arm' and arm_process_present()):
            raise RuntimeError(f'{name} has a partial or starting instance. Check it before retrying.')
        if name == 'arm' and arm == 'real':
            require_can('orin', empty_queue=True)
            print('Real startup homes both arms and grippers. Verify clearance and emergency stop access.')
            if confirm_home and (not sys.stdin.isatty() or input('Type HOME to start: ').strip() != 'HOME'):
                raise RuntimeError('Arm startup cancelled')
            require_can('orin', empty_queue=True)
            if arm_process_present() or launch_present(group) or graph_status(group, probe(env, 'graph')) != 'missing':
                raise RuntimeError('An arm stack appeared during startup preflight')
        path = logs/f'{profile["role"]}_{name}_{datetime.now():%Y%m%d_%H%M%S_%f}.log'
        with path.open('xb') as log:
            child = subprocess.Popen(group.args, env=env, cwd=ROOT, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        print(f'{name}: pid {child.pid}; log {path}', flush=True)
        wait_ready(name, group, env, arm, map_path, 85 if name == 'arm' else 45, child)
        if name == 'arm' and arm == 'real':
            require_can('orin', empty_queue=True)


@contextmanager
def lock_board(role):
    import fcntl

    state = ROOT/'state'
    state.mkdir(exist_ok=True)
    with (state/(role + '.lock')).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another startup command is active on this board') from exc
        yield


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('command', choices=('enroll', 'plan', 'can-setup', 'start', 'status'))
    parser.add_argument('--arm', choices=('off', 'planning', 'real'), default='off')
    parser.add_argument('--prepare-can', action='store_true', help='Configure inactive CAN links required by startup')
    args = parser.parse_args()
    try:
        profile = read_profile(args.profile, bound=args.command not in ('enroll', 'plan'))
        plan = service_plan(profile, args.arm)
        if args.command == 'enroll':
            output = args.profile.with_name(profile['role'] + '.local.json')
            profile['machine_id'] = MACHINE_ID.read_text().strip()
            with output.open('x', encoding='utf-8') as stream:
                json.dump(profile, stream, indent=2)
                stream.write('\n')
            print(f'Created {output}. Verify domain, map and paths on this board.')
        elif args.command == 'plan':
            for name, group in plan:
                print(f'{name}: {shlex.join(group.args)}')
        elif args.command == 'can-setup':
            with lock_board(profile['role']):
                configure_can(profile['role'])
        else:
            map_path = (require_file(profile.get('map_file'), 'map_file')
                        if 'localization' in profile['components'] else None)
            env = ros_environment(profile)
            if args.command == 'status':
                state = probe(env, 'data')
                state['components'] = {}
                for name, group in plan:
                    try:
                        state['components'][name] = {
                            'nodes': graph_status(group, state),
                            'startup_ready': ready(name, group, state, args.arm, map_path)}
                    except RuntimeError as exc:
                        state['components'][name] = {'startup_ready': False, 'reason': str(exc)}
                state['can'] = {}
                can = startup_can(profile, args.arm) if profile['role'] == 'x5' else can_settings(profile['role'])
                for dev, settings in can.items():
                    try:
                        details = ip_details(dev)
                        queue = subprocess.check_output(['tc', '-s', 'qdisc', 'show', 'dev', dev], text=True)
                        match = re.search(r'can (?:<[^>]+> )?state ([-A-Z]+)', details)
                        backlog = re.search(r'\bbacklog \d+b (\d+)p\b', queue)
                        state['can'][dev] = {
                            'matches_profile': can_matches(dev, settings, details),
                            'state': match[1] if match else None,
                            'send_queue_frames': int(backlog[1]) if backlog else None,
                        }
                    except (OSError, subprocess.SubprocessError) as exc:
                        state['can'][dev] = {'error': str(exc)}
                state['fresh_arm_joints'] = sum(
                    f'{side}_arm_joint{i}' in state['fresh_joints'] for side in ('left', 'right') for i in range(1, 8))
                state['head_rgbd_ready'] = (
                    state['rgbd_aligned_profile'] and state['rgbd_pairs_20ms'] >= 3 and
                    all(state['topics'][topic]['fresh'] for topic in
                        ('/camera/color/image_raw', '/camera/depth/image_raw', '/camera/color/camera_info'))
                )
                state['board_time'] = datetime.now().astimezone().isoformat(timespec='seconds')
                print(json.dumps(state, ensure_ascii=False, indent=2))
            else:
                with lock_board(profile['role']):
                    if args.prepare_can:
                        configure_startup_can(profile, args.arm)
                    confirm_home = os.environ.get('LSJQR_START_ALL_AUTO_HOME') != '1'
                    start(profile, plan, env, args.arm, map_path, confirm_home=confirm_home)
                print('Startup finished. Run status to check live data.')
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, EOFError,
            ET.ParseError, subprocess.SubprocessError) as exc:
        print(f'Stopped: {exc}', file=sys.stderr)
        if isinstance(exc, subprocess.CalledProcessError) and exc.stderr:
            print(exc.stderr.decode(errors='replace') if isinstance(exc.stderr, bytes) else exc.stderr,
                  file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
