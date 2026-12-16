#!/usr/bin/env python3
"""Build the two/three-drone map merge firmware for one drone, and flash it.

  python3 scripts/prepare_team.py --slot A --drone-id 8 --build
  python3 scripts/prepare_team.py --slot A --drone-id 8 --flash /dev/ttyACM0

Load the ESP-IDF environment first. Hardware and laptop settings come from the
tracked sdkconfig, the Wi-Fi name and password from config/sdkconfig.secrets
(gitignored, as in prepare_experiment.py); each slot gets its own folder, build-experiments/team-A
and so on, so the drones' builds never mix.

The firmware is the props-off "manual" build: it records and merges, but the
navigation and mission tasks do not exist in it, so it never sends setpoints.
With --head it also sends PX4 a heading (not a position).
A pilot can fly the drone by RC with it.
"""
import argparse
import ipaddress
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Default start boxes: north (m), east (m), nose direction (deg from north)
BOXES = {'A': (1.0, 1.0, 0), 'B': (1.0, 2.5, 0), 'C': (1.0, 4.0, 0)}


def setting(text, key):
    m = re.search(rf'^{key}="?([^"\n]*)"?$', text, re.M)
    return m.group(1) if m else ''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--slot', required=True, choices=sorted(BOXES), help='A, B or C: different for every drone')
    ap.add_argument('--drone-id', required=True, type=int, help='0-30: different for every drone')
    ap.add_argument('--ip', help='static IP (default: the hotspot network, ending in the drone id)')
    ap.add_argument('--start', nargs=3, type=float, metavar=('NORTH_M', 'EAST_M', 'HEADING_DEG'),
                    help='measured start box (defaults: ' +
                         ', '.join(f'{s} {b[0]} {b[1]} {b[2]}' for s, b in BOXES.items()) + ')')
    ap.add_argument('--no-selftest', action='store_true', help='skip the start-up self-test')
    ap.add_argument('--head', action='store_true',
                    help='correct the heading from wall directions and send it to PX4 (needs EKF2_EV_CTRL = 8)')
    ap.add_argument('--head-log-only', action='store_true', help='the same, but PX4 gets nothing')
    ap.add_argument('--build', action='store_true')
    ap.add_argument('--flash', metavar='PORT', help='build, flash and open the monitor')
    args = ap.parse_args()

    if not 0 <= args.drone_id <= 30:
        ap.error('--drone-id must be 0-30')
    start = args.start or BOXES[args.slot]
    if not (-10 <= start[0] <= 100 and -10 <= start[1] <= 100 and -360 <= start[2] <= 360):
        ap.error('--start: metres, metres, degrees')

    if args.head and args.head_log_only:
        ap.error('use only one of --head, --head-log-only')

    secrets_file = ROOT / 'config' / 'sdkconfig.secrets'
    if not secrets_file.is_file():
        ap.error(f'{secrets_file} is missing: put CONFIG_WIFI_SSID="..." and CONFIG_WIFI_PASSWORD="..." '
                 'there (it is gitignored; the tracked sdkconfig keeps them empty)')
    secrets = dict(line.split('=', 1) for line in secrets_file.read_text().splitlines()
                   if line.startswith('CONFIG_') and '=' in line)

    base = (ROOT / 'sdkconfig').read_text()
    gateway, mask, host = (setting(base, 'CONFIG_' + k) for k in
                           ('WIFI_STATIC_GATEWAY', 'WIFI_STATIC_NETMASK', 'HOST_IPV4_ADDR'))
    net = ipaddress.ip_network(f'{gateway}/{mask}', strict=False)
    ip = ipaddress.ip_address(args.ip) if args.ip else net.network_address + args.drone_id
    if ip not in net or ip in (net.network_address, net.broadcast_address) or str(ip) in (gateway, host):
        ap.error(f'{ip} cannot be used on {net} (gateway {gateway}, laptop {host}): choose another with --ip')

    settings = {
        'BENCH_MODE': 'y', 'EXPERIMENT_MISSION_ENABLED': 'n', 'EXPERIMENT_WITHOUT_TOF': 'n',
        'APRILTAG_CAMERA_ENABLED': 'n', 'TOF_LEGACY_DEBUG': 'n',
        # Drone 8's measured sensor angles would break the self-test, and scans are
        # sent without angles, so every drone must use the same (nominal) table.
        'TOF_RING_CAL': 'n',
        'TOF_GRID_SIZE': '8', 'TOF_RATE_HZ': '15',
        'NANOSLAM_ENABLED': 'y', 'NANOSLAM_RECORD_DISARMED': 'y',
        'DRONE_ID': str(args.drone_id), 'DRONE_STATIC_IPV4_ADDR': f'"{ip}"', 'WIFI_STATIC_IP': 'y',
        'TEAMMERGE_ENABLED': 'y', 'TEAMMERGE_SLOT': str('ABC'.index(args.slot)),
        'TEAMMERGE_START_N_CM': str(round(start[0] * 100)),
        'TEAMMERGE_START_E_CM': str(round(start[1] * 100)),
        'TEAMMERGE_START_HEADING_DEG': str(round(start[2])),
        'TEAMMERGE_SELFTEST': 'n' if args.no_selftest else 'y',
        'HEAD_ENABLED': 'n', 'LOC_ENABLED': 'n',
        'TEAMMERGE_HEADING': 'y' if args.head or args.head_log_only else 'n',
    }
    if args.head or args.head_log_only:
        settings['TEAMMERGE_HEADING_SEND'] = 'y' if args.head else 'n'
    keys = {f'CONFIG_{k}' for k in settings}
    kept = [line for line in base.splitlines()
            if not any(line.startswith(k + '=') or line == f'# {k} is not set' for k in keys)]
    kept += [f'# CONFIG_{k} is not set' if v == 'n' else f'CONFIG_{k}={v}' for k, v in settings.items()]
    # Credentials last, so they replace the empty values in the tracked sdkconfig
    kept = [line for line in kept if not any(line.startswith(k + '=') for k in secrets)]
    kept += [f'{k}={v}' for k, v in secrets.items()]
    folder = ROOT / 'build-experiments' / (f'team-{args.slot}' + ('-head' if args.head else '-headlog' if args.head_log_only else ''))
    folder.mkdir(parents=True, exist_ok=True)
    config = folder / 'sdkconfig'
    config.write_text('\n'.join(kept) + '\n')
    os.chmod(config, 0o600)  # holds the Wi-Fi password
    print(f'Slot {args.slot}: drone {args.drone_id}, IP {ip}, reports to laptop {host}, '
          f'start box N {start[0]:.2f} m, E {start[1]:.2f} m, heading {start[2]:.0f} deg, wall heading ' +
          ('SENT TO PX4' if args.head else 'logged only' if args.head_log_only else 'off'))
    if not (args.build or args.flash):
        return 0

    idf = os.environ.get('IDF_PATH')
    if not idf:
        sys.exit('ESP-IDF is not loaded in this terminal')
    env = os.environ.get('IDF_PYTHON_ENV_PATH')
    python = Path(env) / 'bin' / 'python' if env else Path(sys.executable)
    cmd = [str(python), f'{idf}/tools/idf.py', '-B', str(folder), '-D', f'SDKCONFIG={config}']
    cmd += ['-p', args.flash, 'build', 'flash', 'monitor'] if args.flash else ['build']
    return subprocess.call(cmd, cwd=ROOT)


if __name__ == '__main__':
    sys.exit(main())
