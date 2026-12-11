#!/usr/bin/env python3
"""Start the X5 services and both Orin arms from a terminal on Orin."""

import argparse
import base64
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SSH_DIR = Path.home() / '.ssh' / 'lsjqr_start_all'
KEY = SSH_DIR / 'id_ed25519'
PEER_FILE = SSH_DIR / 'peer'
KNOWN_HOSTS = SSH_DIR / 'known_hosts'
DEFAULT_PEER = 'sunrise@192.168.127.10'
REMOTE_MODES = {'start', 'plan', 'status', 'domain', 'clock'}
MIN_EPOCH = datetime(2025, 1, 1, tzinfo=timezone.utc).timestamp()
MAX_EPOCH = datetime(2100, 1, 1, tzinfo=timezone.utc).timestamp()
CLOCK_TOLERANCE = 1.0
ROBOT_CONTROLLERS = {'ros2_control_no', 'controller_serv', 'wheeltec_robot_', 'lift_controller'}

INSTALL_X5 = r'''
import base64
import fcntl
import ipaddress
import os
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile


def replace(path, data, mode):
    with NamedTemporaryFile(dir=path.parent, delete=False) as output:
        staged = Path(output.name)
        try:
            os.fchmod(output.fileno(), mode)
            output.write(data)
            output.flush()
            staged.replace(path)
        finally:
            staged.unlink(missing_ok=True)


home = Path.home()
root = home / 'LSJQR'
if (root / '.startup_board').read_text().strip() != 'x5' or not (root / 'start.sh').is_file():
    raise SystemExit('Expected the existing LSJQR startup package on X5')
launcher = root / 'robot-startup' / 'start_all.py'
peer_ip = str(ipaddress.ip_address(sys.argv[3] if len(sys.argv) > 3 else os.environ['SSH_CONNECTION'].split()[0]))
public_key = base64.b64decode(sys.argv[1], validate=True).decode('ascii').split()
if len(public_key) < 2 or public_key[0] != 'ssh-ed25519':
    raise SystemExit('Expected the dedicated Ed25519 public key')
kind, blob = public_key[:2]
base64.b64decode(blob, validate=True)
options = f'restrict,from="{peer_ip}",command="/usr/bin/python3 {launcher} --x5-bridge"'
entry = f'{options} {kind} {blob} lsjqr-start-all'
ssh_dir = home / '.ssh'
ssh_dir.mkdir(mode=0o700, exist_ok=True)
auth = ssh_dir / 'authorized_keys'
source = base64.b64decode(sys.argv[2], validate=True)
compile(source, str(launcher), 'exec')
with (ssh_dir / '.lsjqr_start_all.lock').open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    previous = auth.read_text() if auth.exists() else ''
    matching = [line for line in previous.splitlines() if blob in line.split()]
    if matching and matching != [entry]:
        raise SystemExit('The dedicated key already has a different restriction on X5')
    replace(launcher, source, 0o644)
    if not matching:
        separator = '\n' if previous and not previous.endswith('\n') else ''
        replace(auth, (previous + separator + entry + '\n').encode(), 0o600)
print(f'Installed the restricted X5 startup endpoint for Orin at {peer_ip}')
'''


def profile_domain(role):
    with (HERE / 'profiles' / f'{role}.local.json').open(encoding='utf-8') as profile:
        domain = json.load(profile)['domain_id']
    if type(domain) is not int or not 0 <= domain <= 101:
        raise ValueError(f'Invalid ROS domain on {role}')
    return str(domain)


def ssh_command(peer, *, restricted=True):
    options = ['ssh', '-T', '-o', 'ConnectTimeout=6', '-o', 'ServerAliveInterval=15',
               '-o', 'ServerAliveCountMax=3', '-o', 'StrictHostKeyChecking=yes']
    if restricted:
        options.extend(['-o', 'BatchMode=yes', '-o', 'IdentitiesOnly=yes', '-i', str(KEY)])
        if KNOWN_HOSTS.is_file():
            options.extend(['-o', f'UserKnownHostsFile={KNOWN_HOSTS}', '-o', 'GlobalKnownHostsFile=/dev/null'])
    return [*options, '--', peer]


def peer_command(peer, mode, *, capture=False):
    return subprocess.run([*ssh_command(peer), f'lsjqr-{mode}'],
                          check=True, text=True, capture_output=capture)


def plausible_epoch(epoch):
    return isinstance(epoch, (int, float)) and MIN_EPOCH <= epoch < MAX_EPOCH


def read_board_clock():
    try:
        rtc = int(Path('/sys/class/rtc/rtc0/since_epoch').read_text().strip())
    except (OSError, ValueError):
        rtc = None
    programs = subprocess.check_output(['ps', '-e', '-o', 'comm='], text=True).split()
    return dict(rtc=rtc, controllers=sorted(ROBOT_CONTROLLERS.intersection(programs)), system=time.time())


def read_x5_clock(peer):
    before = time.monotonic()
    result = peer_command(peer, 'clock', capture=True)
    after = time.monotonic()
    return json.loads(result.stdout), (before + after) / 2


def choose_clock_reference(local, remote, explicit=None):
    if explicit is not None:
        return explicit[0], explicit[1], 'provided time'
    for sample, label in ((local, 'Orin'), (remote, 'X5')):
        data, read_at = sample
        for key in ('system', 'rtc'):
            if plausible_epoch(data[key]):
                return data[key], read_at, f'{label} {key}'
    raise ValueError('Both board clocks and RTCs are unset. Supply an accurate ISO-8601 --reference-time with a timezone.')


def parse_reference(value):
    stamp = datetime.fromisoformat(value.replace('Z', '+00:00'))
    if stamp.tzinfo is None or not plausible_epoch(stamp.timestamp()):
        raise ValueError('--reference-time must contain a valid date, time and timezone')
    return stamp.timestamp(), time.monotonic()


def require_clock_can_step(board, data):
    if data['controllers']:
        raise ValueError(f'{board} clock needs correction while controllers are running: '
                         + ', '.join(data['controllers']))


def set_board_clock(epoch):
    if not plausible_epoch(epoch):
        raise ValueError('Clock correction is outside the supported date range')
    require_clock_can_step('This board', read_board_clock())
    subprocess.run(['sudo', '-n', '--', '/usr/bin/date', '--utc', '--set', f'@{epoch:.6f}', '+%FT%TZ'], check=True)
    rtc = Path('/dev/rtc0')
    if rtc.exists():
        write_rtc = subprocess.run(['sudo', '-n', '--', '/usr/sbin/hwclock', '--systohc', '--utc', '--rtc', str(rtc)],
                                   capture_output=True, text=True)
        if write_rtc.returncode:
            print('System time corrected. RTC write failed: ' + write_rtc.stderr.strip(), file=sys.stderr)


def synchronize_clocks(peer, explicit):
    remote = read_x5_clock(peer)
    local = read_board_clock(), time.monotonic()
    reference, read_at, label = choose_clock_reference(local, remote, explicit)

    def expected(at):
        return reference + at - read_at

    def needs_step(sample):
        data, at = sample
        return not plausible_epoch(data['system']) or abs(data['system'] - expected(at)) > CLOCK_TOLERANCE

    local_needs_step, remote_needs_step = needs_step(local), needs_step(remote)
    if local_needs_step:
        require_clock_can_step('Orin', local[0])
    if remote_needs_step:
        require_clock_can_step('X5', remote[0])
    if local_needs_step:
        cached = subprocess.run(['sudo', '-n', '-v'], capture_output=True)
        if cached.returncode:
            if not sys.stdin.isatty():
                raise ValueError('Orin requires sudo authorization to correct its clock. Run from its terminal.')
            subprocess.run(['sudo', '-v'], check=True)
        print('Correcting Orin clock', flush=True)
        set_board_clock(expected(time.monotonic()))
    if remote_needs_step:
        current_x5 = read_x5_clock(peer)
        if needs_step(current_x5):
            print('Correcting X5 clock', flush=True)
            peer_command(peer, f'clock-set:{expected(time.monotonic()):.6f}')

    remote = read_x5_clock(peer)
    local = read_board_clock(), time.monotonic()
    difference = remote[0]['system'] - local[0]['system'] + local[1] - remote[1]
    if needs_step(local) or needs_step(remote) or abs(difference) > CLOCK_TOLERANCE:
        raise ValueError(f'Clock check failed after synchronization (X5 minus Orin: {difference:+.3f}s)')
    utc = datetime.fromtimestamp(local[0]['system'], timezone.utc).isoformat(timespec='seconds')
    print(f'Clock check passed: {utc} (source: {label}; X5 minus Orin: {difference:+.3f}s)', flush=True)


def setup(peer):
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*@[a-zA-Z0-9][a-zA-Z0-9.-]*', peer):
        raise ValueError('Expected X5 SSH address in user@host form')
    Path.home().joinpath('.ssh').mkdir(mode=0o700, exist_ok=True)
    SSH_DIR.mkdir(mode=0o700, exist_ok=True)
    if not KEY.exists():
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', str(KEY)], check=True)
    public_key = KEY.with_suffix('.pub').read_bytes()
    source = Path(__file__).read_bytes()
    args = [base64.b64encode(value).decode('ascii') for value in (public_key, source)]
    subprocess.run([*ssh_command(peer, restricted=False), '/usr/bin/python3', '-', *args],
                   input=INSTALL_X5, text=True, check=True)
    if peer_command(peer, 'domain', capture=True).stdout.strip() != profile_domain('orin'):
        raise ValueError('Orin and X5 are configured for different ROS domains')
    PEER_FILE.write_text(peer + '\n', encoding='utf-8')
    print('Both boards are configured for this startup command.')


def run_both(peer, mode, reference=None):
    remote_domain = peer_command(peer, 'domain', capture=True).stdout.strip()
    if remote_domain != profile_domain('orin'):
        raise ValueError(f'Orin and X5 are configured for different ROS domains (X5: {remote_domain})')
    if mode in ('start', 'clock'):
        synchronize_clocks(peer, reference)
    if mode == 'clock':
        return
    print(f'X5 {mode}', flush=True)
    peer_command(peer, mode)
    print(f'Orin {mode}', flush=True)
    env = os.environ.copy()
    if mode == 'start':
        env['LSJQR_START_ALL_AUTO_HOME'] = '1'
    subprocess.run(['bash', str(ROOT / 'start.sh'), mode], env=env, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', nargs='?', default='start', choices=('start', 'plan', 'status', 'clock', 'setup'))
    parser.add_argument('--x5-peer', default=DEFAULT_PEER, help='X5 SSH user and address for setup')
    parser.add_argument('--reference-time', help='accurate current ISO-8601 time with timezone if both clocks are unset')
    parser.add_argument('--x5-bridge', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        role = (ROOT / '.startup_board').read_text().strip()
        if args.x5_bridge:
            prefix, _, mode = os.environ.get('SSH_ORIGINAL_COMMAND', '').partition('-')
            if role != 'x5' or prefix != 'lsjqr':
                raise ValueError('Unknown X5 startup request')
            if mode == 'domain':
                print(profile_domain(role))
            elif mode == 'clock':
                print(json.dumps(read_board_clock()))
            elif re.fullmatch(r'clock-set:[0-9]{10}(\.[0-9]{1,6})?', mode):
                set_board_clock(float(mode.split(':', 1)[1]))
            elif mode in REMOTE_MODES:
                subprocess.run(['bash', str(ROOT / 'start.sh'), mode], check=True)
            else:
                raise ValueError('Unknown X5 startup request')
        elif role != 'orin':
            raise ValueError('Run this command on Orin')
        elif args.mode == 'setup':
            setup(args.x5_peer)
        else:
            import fcntl

            if not PEER_FILE.is_file() or not KEY.is_file():
                raise ValueError('Set up the dedicated X5 SSH endpoint once with start_all.py setup')
            if args.reference_time and args.mode not in ('start', 'clock'):
                raise ValueError('--reference-time is available for start and clock')
            reference = parse_reference(args.reference_time) if args.reference_time else None
            with (SSH_DIR / 'start_all.lock').open('a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                run_both(PEER_FILE.read_text().strip(), args.mode, reference)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        if isinstance(exc, subprocess.CalledProcessError) and exc.stderr:
            print(exc.stderr.rstrip(), file=sys.stderr)
        print(f'Stopped: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
