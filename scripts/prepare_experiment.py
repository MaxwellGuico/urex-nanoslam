#!/usr/bin/env python3
"""Create an isolated experiment build configuration. Never flashes hardware."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--stage',choices=['manual','takeoff-land','rectangle','record'],default='manual')
    ap.add_argument('--profile',choices=['off','8x8_15','4x4_30','4x4_60'],
                    help='Default: off for takeoff-land/rectangle, 8x8_15 for manual/record')
    ap.add_argument('--slam',action='store_true',
                    help='Run onboard NanoSLAM (ICP + PGO) and upload the graph to the laptop after landing; '
                         'needs a ToF profile (8x8_15, 4x4_30 or 4x4_60). Receive with laptop/mapping/nanoslam_receive.py')
    ap.add_argument('--loc',choices=['ndt','icp','mcl','amcl'],
                    help='Onboard localisation against the map in maps/ (applies config/sdkconfig.<method>); '
                         'sends VISION_POSITION_ESTIMATE to PX4 and uploads a log after landing to '
                         'laptop/localisation/loc_receive.py. Needs a ToF profile; not with --slam')
    ap.add_argument('--loc-map',
                    help='Map prefix in maps/ for --loc (default run11: the SLAM map; room: the tape-measured '
                         'room from laptop/localisation/measured_map.py). The start box pose stays CONFIG_LOC_START_*')
    ap.add_argument('--loc-start',nargs=2,type=float,metavar=('FWD','RIGHT'),
                    help='Start box moved FWD m forward / RIGHT m right of the run 11 start box '
                         '(maps/room_measured.json start_box_in_map); sets CONFIG_LOC_START_*. '
                         'e.g. 0 -1.5 for a box 1.5 m to the left')
    ap.add_argument('--loc-start-map',nargs=3,type=float,metavar=('NORTH','EAST','YAW_DEG'),
                    help='Start box pose in the map frame (metres, degrees clockwise from map north); sets '
                         'CONFIG_LOC_START_*. Needed for maps outside the run 11 / room frame, e.g. a SLAM map: '
                         'use the mapping run\'s first pose and put the drone where that run took off')
    ap.add_argument('--ring-cal',choices=('auto','on','off'),default='auto',
                    help='CONFIG_TOF_RING_CAL (drone 8 sensor angles). auto: off for --loc against a SLAM map '
                         '(those maps are projected on the laptop with the nominal angles, so live scans must '
                         'use them too), otherwise the Kconfig default (on)')
    ap.add_argument('--slam-interval-ms',type=int,
                    help='NanoSLAM pose interval (default 1500). The graph holds 64 poses, so '
                         'flights longer than ~90 s need e.g. 2000')
    ap.add_argument('--tof-integration-ms',type=int,
                    help='VL53L5CX integration time (default 5; at most 1000/Hz - 6)')
    ap.add_argument('--tof-debug',action='store_true',
                    help='Also stream raw 8x8 frames of all sensors to the laptop on UDP 5007 at 10 Hz '
                         '(CONFIG_TOF_LEGACY_DEBUG) for laptop/tof_heatmap.py and laptop/tof_bench_capture.py; '
                         'needs --profile 8x8_15')
    ap.add_argument('--head',action='store_true',
                    help='Wall-direction heading (main/head_task.c): heading corrected from wall directions and '
                         'sent to PX4 as yaw-only external vision (PX4 EKF2_EV_CTRL = 8); state to head.csv. '
                         'Mission stages only, needs a ToF profile, not with --loc')
    ap.add_argument('--head-log-only',action='store_true',
                    help='As --head but nothing is sent to PX4 (logging-only flight)')
    ap.add_argument('--head-bench',action='store_true',
                    help='As --head, plus bench mode: references 3 s after boot with no arming or mission, then '
                         'heading sent to PX4, to check EKF2 accepts it with the drone in hand. Arming ends it; '
                         'not a flight build')
    ap.add_argument('--yaw-to-travel',action='store_true',
                    help='Rectangle legs flown nose-first: turn on the spot at each corner to face the next leg, '
                         'turn back to the takeoff heading before landing (CONFIG_EXPERIMENT_YAW_TO_TRAVEL)')
    ap.add_argument('--yaw-rate',type=int,metavar='DEG_S',
                    help='Corner turn rate with --yaw-to-travel, 5-90 deg/s (default 30)')
    ap.add_argument('--name',help='Suffix for the build directory, keeping other builds intact')
    ap.add_argument('--build',action='store_true',help='Build after preparing; source ESP-IDF export.sh first')
    args=ap.parse_args()
    if args.profile is None:
        args.profile='off' if args.stage in ('takeoff-land','rectangle') else '8x8_15'
    without_tof=args.profile=='off'
    if without_tof and args.stage in ('manual','record'):
        ap.error('--profile off requires --stage takeoff-land or rectangle')
    if sum((args.head,args.head_log_only,args.head_bench))>1:
        ap.error('use only one of --head, --head-log-only, --head-bench')
    head=args.head or args.head_log_only or args.head_bench
    if head and (args.profile=='off' or args.stage not in ('takeoff-land','rectangle')):
        ap.error('--head / --head-log-only need a mission stage (takeoff-land, rectangle) and a ToF profile')
    if head and args.loc:
        ap.error('--head / --head-log-only cannot be combined with --loc: both send external vision to EKF2')
    if args.loc_start and args.loc_start_map:
        ap.error('use only one of --loc-start and --loc-start-map')
    if (args.loc_start or args.loc_start_map) and not args.loc:
        ap.error('--loc-start / --loc-start-map need --loc')
    if args.loc and args.loc_map and not args.loc_start_map and not args.loc_map.startswith(('run11','room')) \
            and not (ROOT/'maps'/f'{args.loc_map}_measured.json').exists():
        ap.error(f'--loc-map {args.loc_map} is not in the run 11 / room frame: give the start box pose in that map '
                 'with --loc-start-map NORTH EAST YAW_DEG (for a SLAM map, the mapping run\'s first pose)')
    if args.loc and (args.slam or args.profile=='off'):
        ap.error('--loc needs a ToF profile and cannot be combined with --slam')
    if args.tof_debug and args.profile!='8x8_15':
        ap.error('--tof-debug needs --profile 8x8_15 (raw frames are only sent for 8x8)')
    if args.slam and args.profile=='off':
        ap.error('--slam needs a ToF profile (8x8_15, 4x4_30 or 4x4_60)')
    if args.tof_integration_ms is not None:
        if without_tof: ap.error('--tof-integration-ms needs a ToF profile')
        rate=int(args.profile.split('_')[1])
        if not 2<=args.tof_integration_ms<=1000//rate-6:
            ap.error(f'--tof-integration-ms must be 2-{1000//rate-6} at {rate} Hz')
    side,hz=(8,15) if without_tof else (int(args.profile[0]),int(args.profile.split('_')[1]))
    if args.slam_interval_ms is not None and (not args.slam or not 600<=args.slam_interval_ms<=10000):
        ap.error('--slam-interval-ms needs --slam and must be 600-10000')
    if args.yaw_to_travel and args.stage not in ('takeoff-land','rectangle'):
        ap.error('--yaw-to-travel needs a mission stage (takeoff-land, rectangle)')
    if args.yaw_rate is not None and (not args.yaw_to_travel or not 5<=args.yaw_rate<=90):
        ap.error('--yaw-rate needs --yaw-to-travel and must be 5-90')
    if args.name and not args.name.replace('-','').replace('_','').isalnum():
        ap.error('--name may only contain letters, digits, - and _')
    secrets_file=ROOT/'config'/'sdkconfig.secrets'
    if not secrets_file.is_file():
        ap.error(f'{secrets_file} is missing: put CONFIG_WIFI_SSID="..." and CONFIG_WIFI_PASSWORD="..." '
                 'there (it is gitignored; the tracked sdkconfig keeps them empty)')
    secrets={}
    for line in secrets_file.read_text().splitlines():
        if line.startswith('CONFIG_') and '=' in line:
            key,value=line.split('=',1); secrets[key]=value
    directory=ROOT/'build-experiments'/f'{args.stage}-{args.profile}{"-slam" if args.slam else ""}{"-loc-"+args.loc if args.loc else ""}{"-"+args.loc_map if args.loc and args.loc_map else ""}{"-start" if args.loc and args.loc_start else ""}{"-startmap" if args.loc and args.loc_start_map else ""}{"-head" if args.head else ""}{"-headlog" if args.head_log_only else ""}{"-headbench" if args.head_bench else ""}{"-yaw" if args.yaw_to_travel else ""}{"-"+args.name if args.name else ""}'
    directory.mkdir(parents=True,exist_ok=True)
    config=directory/'sdkconfig'
    # Start with the local working hardware/network settings; never print credentials.
    text=(ROOT/'sdkconfig').read_text()
    settings={
        'CONFIG_BENCH_MODE':'y' if args.stage=='manual' else 'n',
        'CONFIG_EXPERIMENT_MISSION_ENABLED':'n' if args.stage=='manual' else 'y',
        'CONFIG_EXPERIMENT_WITHOUT_TOF':'y' if without_tof else 'n',
        'CONFIG_NANOSLAM_ENABLED':'y' if args.slam else 'n','CONFIG_APRILTAG_CAMERA_ENABLED':'n',
        'CONFIG_TOF_GRID_SIZE':str(side),'CONFIG_TOF_RATE_HZ':str(hz),
        'CONFIG_TOF_LEGACY_DEBUG':'y' if args.tof_debug else 'n','CONFIG_DATA_TELEM_HZ':'100',
        'CONFIG_PX4_POSE_RATE_HZ':'100',
        'CONFIG_HEAD_ENABLED':'y' if head else 'n',
        **({'CONFIG_HEAD_SEND':'n' if args.head_log_only else 'y',
            'CONFIG_HEAD_BENCH':'y' if args.head_bench else 'n'} if head else {}),
        'CONFIG_EXPERIMENT_YAW_TO_TRAVEL':'y' if args.yaw_to_travel else 'n',
        **({'CONFIG_EXPERIMENT_YAW_RATE_DPS':str(args.yaw_rate or 30)} if args.yaw_to_travel else {}),
        **({'CONFIG_NANOSLAM_RECORD_INTERVAL_MS':str(args.slam_interval_ms)} if args.slam_interval_ms else {}),
        **({'CONFIG_TOF_INTEGRATION_MS':str(args.tof_integration_ms)} if args.tof_integration_ms else {}),
        'CONFIG_VL53L5CX_NB_TARGET_PER_ZONE':'1',
        'CONFIG_VL53L5CX_DISABLE_DISTANCE_MM':'n','CONFIG_VL53L5CX_DISABLE_TARGET_STATUS':'n',
        'CONFIG_VL53L5CX_DISABLE_NB_TARGET_DETECTED':'n',
    }
    for field in ('AMBIENT_PER_SPAD','NB_SPADS_ENABLED','SIGNAL_PER_SPAD','RANGE_SIGMA_MM','REFLECTANCE_PERCENT','MOTION_INDICATOR'):
        settings['CONFIG_VL53L5CX_DISABLE_'+field]='y'
    lines=[line for line in text.splitlines() if not any(line.startswith(k+'=') or line==f'# {k} is not set' for k in settings)]
    lines += [f'# {k} is not set' if v=='n' else f'{k}={v}' for k,v in settings.items()]
    ring_cal=args.ring_cal
    if ring_cal=='auto' and args.loc:
        import json
        info=ROOT/'maps'/f'{args.loc_map or "run11"}_maps.json'
        source=json.loads(info.read_text()).get('source','') if info.exists() else ''
        ring_cal='off' if source.endswith('.npz') else 'auto'
        if ring_cal=='off':
            print(f'ToF ring calibration OFF: maps/{args.loc_map or "run11"} is a SLAM map projected with the nominal '
                  'sensor angles (--ring-cal on to override)')
    if ring_cal!='auto':
        lines=[line for line in lines if not (line.startswith('CONFIG_TOF_RING_CAL=') or line=='# CONFIG_TOF_RING_CAL is not set')]
        lines.append('CONFIG_TOF_RING_CAL=y' if ring_cal=='on' else '# CONFIG_TOF_RING_CAL is not set')
    if args.loc:
        # Method fragment on top: CONFIG_X=value or '# CONFIG_X is not set' lines
        fragment={}
        for line in (ROOT/'config'/f'sdkconfig.{args.loc}').read_text().splitlines():
            line=line.strip()
            if line.startswith('CONFIG_') and '=' in line: fragment[line.split('=',1)[0]]=line
            elif line.startswith('# CONFIG_') and line.endswith(' is not set'): fragment[line[2:-11]]=line
        if args.loc_start_map:
            n,e,yd=args.loc_start_map
            fragment['CONFIG_LOC_START_X_MM']=f'CONFIG_LOC_START_X_MM={round(n*1000)}'
            fragment['CONFIG_LOC_START_Y_MM']=f'CONFIG_LOC_START_Y_MM={round(e*1000)}'
            fragment['CONFIG_LOC_START_YAW_CDEG']=f'CONFIG_LOC_START_YAW_CDEG={round(yd*100)}'
            print(f'start box in the map: ({n:.3f}, {e:.3f}), {yd:.2f} deg')
        elif args.loc_map and not args.loc_start and (ROOT/'maps'/f'{args.loc_map}_measured.json').exists():
            import json
            sb=json.loads((ROOT/'maps'/f'{args.loc_map}_measured.json').read_text())['start_box_in_map']
            fragment['CONFIG_LOC_START_X_MM']=f'CONFIG_LOC_START_X_MM={round(sb["x"]*1000)}'
            fragment['CONFIG_LOC_START_Y_MM']=f'CONFIG_LOC_START_Y_MM={round(sb["y"]*1000)}'
            fragment['CONFIG_LOC_START_YAW_CDEG']=f'CONFIG_LOC_START_YAW_CDEG={round(sb["yaw_deg"]*100)}'
            print(f'start box from maps/{args.loc_map}_measured.json: ({sb["x"]:.3f}, {sb["y"]:.3f}), {sb["yaw_deg"]:.2f} deg')
        if args.loc_start:
            import json, math
            measured=ROOT/'maps'/f'{args.loc_map}_measured.json' if args.loc_map else None
            if measured is None or not measured.exists(): measured=ROOT/'maps'/'room_measured.json'
            sb=json.loads(measured.read_text())['start_box_in_map']
            yaw=math.radians(sb['yaw_deg']); fw,rt=args.loc_start
            x=sb['x']+math.cos(yaw)*fw-math.sin(yaw)*rt; y=sb['y']+math.sin(yaw)*fw+math.cos(yaw)*rt
            fragment['CONFIG_LOC_START_X_MM']=f'CONFIG_LOC_START_X_MM={round(x*1000)}'
            fragment['CONFIG_LOC_START_Y_MM']=f'CONFIG_LOC_START_Y_MM={round(y*1000)}'
            fragment['CONFIG_LOC_START_YAW_CDEG']=f'CONFIG_LOC_START_YAW_CDEG={round(sb["yaw_deg"]*100)}'
            print(f'start box {fw:+.2f} m forward, {rt:+.2f} m right of {measured.name}\'s: map ({x:.3f}, {y:.3f}), {sb["yaw_deg"]:.2f} deg')
        if args.loc_map:
            kind={'ndt':'ndt','icp':'icp','mcl':'field5','amcl':'field5'}[args.loc]
            blob=f'{args.loc_map}_{kind}.bin'
            if not (ROOT/'maps'/blob).exists(): sys.exit(f'maps/{blob} not found')
            fragment['CONFIG_LOC_MAP_FILE']=f'CONFIG_LOC_MAP_FILE="{blob}"'
        lines=[line for line in lines if not any(line.startswith(k+'=') or line==f'# {k} is not set' for k in fragment)]
        lines += list(fragment.values())
    # Credentials last, so they replace the empty values in the tracked sdkconfig.
    lines=[line for line in lines if not any(line.startswith(k+'=') for k in secrets)]
    lines += [f'{k}={v}' for k,v in secrets.items()]
    config.write_text('\n'.join(lines)+'\n'); os.chmod(config,0o600)
    label='ToF OFF (no obstacle checks)' if without_tof else f'{side}x{side} {hz} Hz'
    print(f"Prepared {args.stage}, {label}{', NanoSLAM on' if args.slam else ''}{', localisation '+args.loc if args.loc else ''}{', wall heading (sending to PX4)' if args.head else ''}{', wall heading LOGGING ONLY' if args.head_log_only else ''}{', wall heading BENCH MODE (not for flight)' if args.head_bench else ''}{f', yaw to travel at {args.yaw_rate or 30} deg/s' if args.yaw_to_travel else ''}: {config}")
    if args.build:
        return subprocess.call([str(ROOT/'scripts/idf_logged.sh'),'-B',str(directory),'-D',f'SDKCONFIG={config}','build'],cwd=ROOT)
    return 0
if __name__=='__main__': sys.exit(main())
