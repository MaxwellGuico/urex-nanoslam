#!/usr/bin/env python3
"""One receiver records telemetry and native ToF; autonomous flight runs onboard.

Manual recording: python3 laptop/run_experiment.py --mode manual --record-tof
Preview mission:  python3 laptop/run_experiment.py --mode rectangle
Execute mission:  python3 laptop/run_experiment.py --mode rectangle --execute
"""
from __future__ import annotations
import argparse
import base64
import csv
from dataclasses import asdict, fields
from datetime import datetime
import json
import math
from pathlib import Path
import secrets
import selectors
import socket
import subprocess
import time
from contextlib import ExitStack
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent / 'common'))
from protocol import TelemetryPacket, parse_telemetry, CommandPacket, build_command, CMD_LAND
from experiment_protocol import (decode_native, build_experiment, mission_waypoints, PHASES, HEAD_FIELDS, parse_head,
    check_px4_params, expected_flow_scale, EV_PROFILES, check_start_pose,
                                 map_to_start, read_loc_start)
from run_naming import next_run_name, profile_label

TELEM_FIELDS=['host_receive_ns','host_monotonic_ns','source_ip']+[f.name for f in fields(TelemetryPacket)]
TOF_FIELDS=['host_receive_ns','host_monotonic_ns','source_ip','drone_id','boot_id','sensor','side','hz',
    'sequence','streamcount','queue_drops','flags','frame_reference_esp_us','reference_method',
    'readiness_halfwidth_us','frame_reference_px4_us','ready_before_us','ready_after_us',
    'read_start_us','read_end_us','previous_not_ready_us','send_us','clock_offset_us',
    'sync_locked','sync_rtt_us','sync_age_us','sync_samples','transfer_bytes']+[
    f'distance_mm_{i:02}' for i in range(64)]+[f'status_{i:02}' for i in range(64)]

class ParamCheckError(RuntimeError):
    """PX4 parameters are wrong for this test: the mission was not sent."""

def healthy(packet):
    return (packet.sync_locked==1 and packet.sync_rtt_us is not None and packet.sync_rtt_us<=5000
        and packet.sync_age_us<=2_000_000 and packet.px4_link_ok
        and packet.px4_pos_age_ms<250 and packet.px4_att_age_ms<250
        and all(v is not None and math.isfinite(v) for v in
                (packet.ned_x,packet.ned_y,packet.ned_z,packet.ned_vx,packet.ned_vy,packet.ned_vz,packet.heading_rad)))

def frame_row(frame, received, monotonic, source):
    row={k:v for k,v in asdict(frame).items() if k not in ('distances','statuses')}
    row.update(host_receive_ns=received,host_monotonic_ns=monotonic,source_ip=source,
        frame_reference_esp_us=frame.frame_reference_us,reference_method=frame.reference_method,
        readiness_halfwidth_us=frame.readiness_halfwidth_us,sync_locked=int(frame.sync_locked),
        frame_reference_px4_us=frame.frame_reference_us+frame.clock_offset_us if frame.sync_locked else '')
    row.update({f'distance_mm_{i:02}':v for i,v in enumerate(frame.distances)})
    row.update({f'status_{i:02}':v for i,v in enumerate(frame.statuses)})
    return row

def draw_plan(path: Path, waypoints, args) -> None:
    """Top view of the planned path, north up, east right, metres from takeoff."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    path.parent.mkdir(parents=True, exist_ok=True)
    north=[n for n,_ in waypoints]; east=[e for _,e in waypoints]
    fig,ax=plt.subplots(figsize=(6,7))
    ax.plot(east,north,'-',color='#3b7dd8',lw=2,label='planned path')
    for k,((n0,e0),(n1,e1)) in enumerate(zip(waypoints,waypoints[1:])):
        ax.annotate('',xy=(e0+.55*(e1-e0),n0+.55*(n1-n0)),xytext=(e0+.45*(e1-e0),n0+.45*(n1-n0)),
                    arrowprops=dict(arrowstyle='->',color='#3b7dd8',lw=2))
    for k,(n,e) in enumerate(waypoints[1:-1],1):
        ax.plot(e,n,'o',color='#3b7dd8'); ax.annotate(f'{k}',(e,n),textcoords='offset points',xytext=(6,6))
    if args.mode=='goto':
        ax.plot(0,0,'s',color='#2e9e5b',ms=10,label='takeoff (start box)')
        ax.plot(east[-1],north[-1],'X',color='#c0392b',ms=11,label='target / landing')
    else:
        ax.plot(0,0,'s',color='#2e9e5b',ms=10,label='takeoff / landing (0, 0)')
    ax.annotate('nose / PX4 north',xy=(0,1.0),xytext=(0,.3),ha='center',
                arrowprops=dict(arrowstyle='->',color='#888'),color='#666',fontsize=8)
    e_min,e_max,n_min,n_max=min(east),max(east),min(north),max(north)
    ax.annotate(f'{e_max-e_min:.2f} m',((e_min+e_max)/2,n_max),textcoords='offset points',xytext=(0,8),ha='center')
    ax.annotate(f'{n_max-n_min:.2f} m',(e_max,(n_min+n_max)/2),textcoords='offset points',xytext=(8,0),va='center',rotation=90)
    ax.set_xlabel('East (m)'); ax.set_ylabel('North (m)')
    ax.set_title(f'{args.mode}: {args.width} m x {args.length} m at {args.altitude} m, {args.speed} m/s')
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.margins(.15); ax.legend(loc='lower right',fontsize=8)
    fig.tight_layout(); fig.savefig(path,dpi=130); plt.close(fig)


LOC_RECEIVE=Path(__file__).resolve().parent/'localisation'/'loc_receive.py'

def start_loc_receiver(args):
    """square-laps is the localisation test: collect its onboard log after landing."""
    if args.mode not in ('square-laps','goto') or not args.execute or args.no_loc_receive: return None
    # --no-fetch: an old log still on the drone must not be taken for this flight's
    proc=subprocess.Popen([sys.executable,str(LOC_RECEIVE),'--once','--no-fetch'])
    time.sleep(.5)
    if proc.poll() is not None:
        print('loc_receive.py did not start (UDP 5009 busy? another receiver running?); '
              'collect the log with it yourself')
        return None
    print('Started loc_receive.py for the localisation log (UDP 5009)')
    return proc

def finish_loc_receiver(proc,args,source):
    """Wait for the log after landing; ask the drone to re-send once if it did not arrive."""
    if proc is None: return
    drone=source or f'172.20.10.{args.drone_id}'
    try:
        for attempt in range(2):
            try:
                proc.wait(timeout=args.loc_wait if attempt==0 else 30.)
                return
            except subprocess.TimeoutExpired:
                if attempt==0:
                    print(f'No localisation log yet; asking {drone} to re-send it')
                    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as tx:
                        tx.sendto(bytes([0x02,0x08]),(drone,args.cmd_port))   # CMD_LOC_UPLOAD
        print('No localisation log received. While the drone is on the ground and not re-armed, '
              'run laptop/localisation/loc_receive.py to fetch it.')
    except KeyboardInterrupt:
        pass
    finally:
        if proc.poll() is None:
            proc.terminate()
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired: proc.kill()

def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mode',choices=['manual','takeoff-land','rectangle','square-laps','goto'],default='manual',
                    help='square-laps: localisation test, the centred square (--width x --length) flown 4 times. '
                         'goto: fly to one point (--target or --target-map), hover 5 s, land there')
    ap.add_argument('--target',nargs=2,type=float,metavar=('FWD','RIGHT'),
                    help='goto: target in metres forward / right of the start box (negative = back / left)')
    ap.add_argument('--target-map',nargs=2,type=float,metavar=('NORTH','EAST'),
                    help='goto: target in the localisation map frame (metres); converted with the start box '
                         'pose from --start-map or --sdkconfig')
    ap.add_argument('--start-map',nargs=3,type=float,metavar=('NORTH','EAST','YAW_DEG'),
                    help='goto: start box pose in the map (yaw clockwise from map north), for --target-map')
    ap.add_argument('--sdkconfig',type=Path,
                    help='goto: the flashed --loc build\'s sdkconfig; its CONFIG_LOC_START_* is the start box pose '
                         'for --target-map')
    ap.add_argument('--execute',action='store_true',help='Send the selected autonomous mission command')
    ap.add_argument('--profile',choices=['off','8x8_15','4x4_30','4x4_60'],default='8x8_15',help='Expected sensor profile (off for baseline flight); rejects mismatched firmware')
    ap.add_argument('--record-tof',action='store_true',help='Save every received native ToF frame')
    ap.add_argument('--start',choices=['corner','bottom-centre'],default=None,
                    help='Takeoff point. rectangle: SW corner (default) or middle of the bottom edge '
                         '(mission mode 3). square-laps: middle of the back edge (default) or the back-left '
                         'corner (mission mode 5; start box near a wall)')
    ap.add_argument('--plot',type=Path,help='Preview: write the planned path to this PNG '
                    '(default results/previews/<time>-<mode>.png)')
    ap.add_argument('--width',type=float,default=1.,help='East-west size (m)')
    ap.add_argument('--length',type=float,default=1.,help='North (forward) size (m)')
    ap.add_argument('--altitude',type=float,default=.5)
    ap.add_argument('--speed',type=float,default=.3)
    ap.add_argument('--drone-id',type=int,default=0)
    ap.add_argument('--source',help='Optional ESP32 IPv4 filter; otherwise learn from telemetry')
    ap.add_argument('--duration',type=float,help='Manual recording seconds; otherwise until Ctrl+C')
    ap.add_argument('--timeout',type=float,help='Autonomous mission timeout in seconds (default 180; 300 for square-laps)')
    ap.add_argument('--preflight-timeout',type=float,default=30.)
    ap.add_argument('--telem-port',type=int,default=5005)
    ap.add_argument('--tof-port',type=int,default=5007)
    ap.add_argument('--cmd-port',type=int,default=5006)
    ap.add_argument('--output',type=Path,help='New run directory; must not already exist')
    ap.add_argument('--laps',type=int,help='square-laps: laps of the square (1-10; default 4)')
    ap.add_argument('--no-loc-receive',action='store_true',
                    help='square-laps / goto: do not start laptop/localisation/loc_receive.py (start it yourself)')
    ap.add_argument('--ev',choices=['auto','loc','head','off'],default='auto',
                    help='What PX4 must fuse for this test, checked before the mission is sent: loc = map '
                         'localisation (EKF2_EV_CTRL 9, EVA_NOISE 0.32), head = wall heading (8, 0.05), off = '
                         'optical flow only (0). auto (default): what the flashed build sends (a loc build '
                         'flown flow-only, e.g. block 1, needs --ev off)')
    ap.add_argument('--flow-scale',type=float,
                    help='Expected SENS_FLOW_SCALE (default: config/px4_expected.json for --drone-id; '
                         'unchecked if the drone is not listed)')
    ap.add_argument('--skip-start-check',action='store_true',
                    help='Localisation flights: send even if PX4\'s heading/position in the start box is off '
                         '(> 10 deg / 1 m from boot; normally means: reboot the flight controller)')
    ap.add_argument('--skip-param-check',action='store_true',
                    help='Send the mission without checking PX4 parameters (firmware older than 18 Dec 2026)')
    ap.add_argument('--loc-wait',type=float,default=60.,
                    help='square-laps: seconds to wait after the mission for the localisation log')
    args=ap.parse_args(argv)
    if args.duration is not None and (args.duration<=0 or args.mode!='manual'):
        ap.error('--duration must be positive and is only for manual recording')
    if args.laps is not None and (args.mode!='square-laps' or not 1<=args.laps<=10):
        ap.error('--laps is 1-10 and only for --mode square-laps')
    laps=args.laps if args.laps is not None else 4
    goto_args=(args.target,args.target_map,args.start_map,args.sdkconfig)
    if args.mode!='goto' and any(a is not None for a in goto_args):
        ap.error('--target, --target-map, --start-map and --sdkconfig are only for --mode goto')
    if args.mode=='goto':
        if (args.target is None)==(args.target_map is None):
            ap.error('--mode goto needs exactly one of --target FWD RIGHT or --target-map NORTH EAST')
        if args.target_map is not None:
            if (args.start_map is None)==(args.sdkconfig is None):
                ap.error('--target-map needs exactly one of --start-map or --sdkconfig')
            try: start=tuple(args.start_map) if args.start_map else read_loc_start(args.sdkconfig)
            except (OSError,ValueError) as exc: ap.error(str(exc))
            fwd,right=map_to_start(*args.target_map,*start)
            print(f'Target map (N {args.target_map[0]:+.3f}, E {args.target_map[1]:+.3f}) from start box '
                  f'(N {start[0]:+.3f}, E {start[1]:+.3f}, {start[2]:+.2f} deg) = {fwd:+.3f} m forward, {right:+.3f} m right')
        else:
            if args.start_map is not None or args.sdkconfig is not None:
                ap.error('--start-map / --sdkconfig only with --target-map')
            fwd,right=args.target
        # The firmware carries the go-to target in the length (forward) and width (right) fields
        args.length,args.width=fwd,right
    if args.timeout is None:
        # square-laps: per lap the perimeter at the setpoint speed, 4 corner hovers and settling
        # mcl run 5 (3 x 5 m, 2 laps) took ~230 s, past the old 60 + laps*(perimeter/speed + 32) s
        args.timeout=(max(150., 90.+laps*(2*(args.width+args.length)/args.speed+4*15.))
                      if args.mode=='square-laps' else 180.)
    if args.timeout<=0 or args.preflight_timeout<=0: ap.error('timeouts must be positive')
    if args.profile=='off' and args.record_tof:
        ap.error('--record-tof requires an active ToF profile')
    expected_side,expected_hz=(0,0) if args.profile=='off' else (int(args.profile[0]),int(args.profile.split("_")[1]))
    if args.start is not None and args.mode not in ('rectangle','square-laps'):
        ap.error('--start only applies to --mode rectangle or square-laps')
    if args.start is None: args.start='bottom-centre' if args.mode=='square-laps' else 'corner'
    if args.mode=='rectangle':
        mission_mode='rectangle-centred' if args.start=='bottom-centre' else 'rectangle'
    elif args.mode=='square-laps':
        # corner: takeoff at the back-left corner (start box near a wall), same rectangle
        mission_mode='corner-laps' if args.start=='corner' else 'square-laps'
    else:
        mission_mode=args.mode
    mission_id=secrets.randbelow(2**32-1)+1
    try: command=build_experiment(mission_id,mission_mode if args.mode!='manual' else 'rectangle',
                args.width,args.length,args.altitude,args.speed,
                laps=args.laps if args.mode=='square-laps' else None)
    except ValueError as exc: ap.error(str(exc))
    flow_scale=args.flow_scale if args.flow_scale is not None else expected_flow_scale(args.drone_id)
    param_plan=('skipped (--skip-param-check)' if args.skip_param_check else
                f'--ev {args.ev}'+(f' ({EV_PROFILES[args.ev]["what"]})' if args.ev!='auto' else
                                   ' (from what the flashed build sends EKF2)')
                +f', SENS_FLOW_SCALE {flow_scale:.2f}' if flow_scale is not None else
                f'--ev {args.ev}, SENS_FLOW_SCALE not checked (drone {args.drone_id} not in config/px4_expected.json)')
    if args.mode!='manual' and not args.execute:
        path=(f'target {args.length:+.2f} m forward, {args.width:+.2f} m right of the start box; '
              if args.mode=='goto' else
              f'width={args.width} m east-west, length={args.length} m north; takeoff at '
              f'{"the middle of the bottom edge" if args.start=="bottom-centre" else "the SW corner"}; '
              if args.mode=='rectangle' else
              f'square {args.length} m forward x {args.width} m {"right from its back-left corner" if args.start=="corner" else "wide from the middle of its back edge"}, {laps} laps; '
              if args.mode=='square-laps' else '')
        sequence=('6 s first hover (localisation init), fly to the target, hold 5 s, then LAND there.'
                  if args.mode=='goto' else
                  '3 s stationary at each corner; return to takeoff (0,0), then LAND.'
                  if args.mode in ('rectangle','square-laps') else 'settle, hold 3 s, then LAND.')
        waypoints=mission_waypoints(mission_mode,args.width,args.length,laps)
        if len(waypoints)>1:
            print('Waypoints (north, east) m from takeoff: '+' -> '.join(f'({n:+.2f}, {e:+.2f})' for n,e in waypoints))
            plot=args.plot or Path('results/previews')/f'{datetime.now():%Y%m%d-%H%M%S}-{mission_mode}.png'
            try:
                draw_plan(plot,waypoints,args)
                print(f'Plan plot: {plot}')
            except ImportError:
                print('matplotlib not installed; no plan plot')
        sensors='; no ToF obstacle checks.' if args.profile=='off' else '.'
        print(f'Preview: {args.mode}; {path}'
              f'altitude={args.altitude} m above takeoff; setpoint speed={args.speed} m/s; '
              f'{sequence}\nToF: {args.profile}{sensors}\n'
              f'PX4 parameter check before sending: '
              f'{param_plan}\n'
              'Add --execute when ready to run this mission.')
        return 0
    if args.mode=='manual' and args.execute: ap.error('manual mode only records; omit --execute')
    # <profile>_run<N>_<date>_<time>; the SLAM upload of this flight reuses it
    directory=args.output or Path('results/experiments')/next_run_name(
        profile_label(args.profile), datetime.now(), [Path('results/experiments'), Path('results/mapping')])
    directory.mkdir(parents=True,exist_ok=False)
    metadata=vars(args).copy(); metadata['output']=str(directory)
    metadata.update(mission_id=mission_id,started_unix_ns=time.time_ns(),schema_version=1,
        coordinates='north/east relative to captured takeoff; altitude above takeoff; fixed initial yaw',
        clock='PX4 boot us = ESP monotonic us + clock_offset_us',
        tof_enabled=args.profile!='off',
        tof_ranging_mode='disabled' if args.profile=='off' else 'autonomous',
        tof_integration_ms='reported per packet in telemetry.csv (tof_integration_ms)',
        tof_timestamp='Estimated data-ready time if bracketed, otherwise read end; optical exposure time is not known')
    (directory/'run.json').write_text(json.dumps(metadata,indent=2,default=str)+'\n')   # Path values (--sdkconfig) as text
    stats={'telemetry_packets':0,'tof_packets':0,'malformed_packets':0,'unsynced_tof':0,
           'sensors':{},'outcome':'recording','mission_sent':False}
    source=args.source; other_ids=set(); boot=None; began=time.monotonic(); accepted=False; terminal=False
    send_time=None; last_send=0; last_phase=None; last_print=0
    checked_expect=None; param_wait_said=False
    print(f'Recording to {directory}. Manual mode sends no commands.' if args.mode=='manual' else f'Recording to {directory}; waiting for synchronized PX4 telemetry before starting.')
    loc_rx=start_loc_receiver(args)
    try:
        with ExitStack() as stack:
            selector=stack.enter_context(selectors.DefaultSelector())
            sockets={}
            for port,kind in ((args.telem_port,'telemetry'),(args.tof_port,'tof')):
                sock=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
                sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,2*1024*1024)
                sock.bind(('0.0.0.0',port)); sock.setblocking(False)
                selector.register(sock,selectors.EVENT_READ,kind); sockets[kind]=sock
            tx=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
            raw=stack.enter_context((directory/'packets.jsonl').open('x'))
            events=stack.enter_context((directory/'events.jsonl').open('x'))
            telem_handle=stack.enter_context((directory/'telemetry.csv').open('x',newline=''))
            tw=csv.DictWriter(telem_handle,fieldnames=TELEM_FIELDS); tw.writeheader()
            head_writer=[]   # head.csv, opened at the first wall-heading packet (CONFIG_HEAD_ENABLED builds)
            def write_head(h,received):
                if not head_writer:
                    hw=csv.DictWriter(stack.enter_context((directory/'head.csv').open('x',newline='')),
                                      fieldnames=('host_receive_ns',)+HEAD_FIELDS); hw.writeheader()
                    head_writer.append(hw)
                head_writer[0].writerow(dict(h,host_receive_ns=received))
            if args.record_tof:
                fw=csv.DictWriter(stack.enter_context((directory/'tof.csv').open('x',newline='')),
                                  fieldnames=TOF_FIELDS,extrasaction='ignore'); fw.writeheader()
            def event(name,**values):
                events.write(json.dumps(dict(event=name,host_unix_ns=time.time_ns(),**values))+'\n'); events.flush()
            def land_on_abort():
                if stats['mission_sent'] and not terminal and source:
                    for _ in range(3):
                        tx.sendto(build_command(CommandPacket(CMD_LAND)),(source,args.cmd_port))
                    event('host_requested_land')
            try:
                while True:
                    now=time.monotonic()
                    if args.mode=='manual' and args.duration and now-began>=args.duration:
                        stats['outcome']='completed'; break
                    if args.mode!='manual':
                        if send_time is None and now-began>args.preflight_timeout:
                            raise RuntimeError('Preflight timeout: require correct drone ID, sync lock, fresh PX4 data, disarmed flight image'
                                               +(', and PX4 parameters read by the drone (is PX4 answering? reboot both)'
                                                 if param_wait_said else ''))
                        if send_time is not None and now-send_time>args.timeout:
                            raise RuntimeError('Mission timeout; requesting land')
                    for key,_ in selector.select(.05):
                        # Drain bursts promptly; disk writes are buffered, not fsync per packet.
                        for _ in range(128):
                            try: data,address=key.fileobj.recvfrom(65535)
                            except BlockingIOError: break
                            received=time.time_ns(); mono=time.monotonic_ns(); now=time.monotonic()
                            ip=address[0]
                            if source and source!=ip: continue
                            if key.data=='telemetry' and data[:1]==b'\x48':
                                h=parse_head(data)
                                if h is not None and h['drone_id']==args.drone_id: write_head(h,received)
                                elif h is None: stats['malformed_packets']+=1
                                continue
                            packet=parse_telemetry(data) if key.data=='telemetry' else None
                            frame=decode_native(data) if key.data=='tof' else None
                            if packet is None and frame is None:
                                if data[:1]!=b'\x03': stats['malformed_packets']+=1
                                continue
                            obj=packet or frame
                            if obj.drone_id!=args.drone_id:
                                if obj.drone_id not in other_ids:
                                    other_ids.add(obj.drone_id)
                                    print(f'WARNING: ignoring packets from drone {obj.drone_id} ({ip}): '
                                          f'not --drone-id {args.drone_id}. Nothing from it is saved; '
                                          f'restart with --drone-id {obj.drone_id}.', flush=True)
                                continue
                            if packet is not None and args.profile=='off' and (packet.tof_side,packet.tof_hz)!=(0,0):
                                raise RuntimeError('Baseline flight requires firmware reporting ToF disabled (0/0)')
                            if packet is not None and packet.tof_side is not None and (packet.tof_side,packet.tof_hz)!=(expected_side,expected_hz):
                                raise RuntimeError('Firmware ToF profile differs from --profile')
                            if frame is not None and (frame.side,frame.hz)!=(expected_side,expected_hz):
                                raise RuntimeError('Native frame profile differs from --profile')
                            if source is None:
                                if packet is None: continue
                                source=ip
                            current_boot=obj.boot_id
                            if boot is not None and current_boot is not None and current_boot!=boot:
                                event('esp_reboot',previous_boot=boot,boot_id=current_boot)
                                if stats['mission_sent']: raise RuntimeError('ESP reboot during mission')
                            if current_boot is not None: boot=current_boot
                            if packet is not None or args.record_tof:
                                raw.write(json.dumps(dict(kind=key.data,host_receive_ns=received,
                                    host_monotonic_ns=mono,source_ip=ip,payload_base64=base64.b64encode(data).decode()))+'\n')
                            if packet is not None:
                                stats['telemetry_packets']+=1
                                row=asdict(packet); row['vfh_blocked']=json.dumps(row['vfh_blocked'])
                                tw.writerow(dict(row,host_receive_ns=received,host_monotonic_ns=mono,source_ip=ip))
                                phase=packet.experiment_phase
                                phase_key=(packet.mission_id,phase,packet.corner)
                                if phase_key!=last_phase:
                                    last_phase=phase_key
                                    label=PHASES[phase] if phase is not None and phase<len(PHASES) else str(phase)
                                    event('phase',mission_id=packet.mission_id,phase=label,corner=packet.corner)
                                    print(f'phase={label} corner={packet.corner} sync={packet.sync_locked} rtt={packet.sync_rtt_us} us')
                                if args.mode!='manual' and send_time is None and not args.skip_param_check \
                                        and healthy(packet) and packet.px4_armed==0 and packet.passive==0:
                                    verdict=check_px4_params(packet,args.ev,flow_scale)
                                    stats['param_check']=dict(state=verdict.state,ev=verdict.ev,
                                        EKF2_EV_CTRL=packet.px4_ev_ctrl,EKF2_EVA_NOISE=packet.px4_eva_noise,
                                        SENS_FLOW_SCALE=packet.px4_flow_scale,age_ms=packet.px4_params_age_ms)
                                    if verdict.state in ('old','fail'):
                                        event('param_check_failed',**stats['param_check'])
                                        raise ParamCheckError(verdict.message)
                                    if verdict.state=='wait':
                                        if not param_wait_said: print(verdict.message,flush=True); param_wait_said=True
                                        continue
                                    if verdict.ev=='loc' and not args.skip_start_check:
                                        bad=check_start_pose(packet)
                                        if bad:
                                            stats['start_check']=dict(ned_x=packet.ned_x,ned_y=packet.ned_y,
                                                                      heading_deg=math.degrees(packet.heading_rad))
                                            event('start_check_failed',**stats['start_check'])
                                            raise ParamCheckError(bad)
                                    if verdict.expect!=checked_expect:
                                        print(verdict.message,flush=True); event('param_check',**stats['param_check'])
                                        checked_expect=verdict.expect
                                        command=build_experiment(mission_id,mission_mode if args.mode!='manual' else 'rectangle',
                                            args.width,args.length,args.altitude,args.speed,
                                            laps=args.laps if args.mode=='square-laps' else None,expect=verdict.expect)
                                if args.mode!='manual':
                                    if send_time is None and healthy(packet) and packet.px4_armed==0 and packet.passive==0 \
                                            and (args.skip_param_check or checked_expect is not None):
                                        tx.sendto(command,(source,args.cmd_port)); stats['mission_sent']=True
                                        send_time=last_send=now; event('mission_requested',mission_id=mission_id)
                                    elif send_time is not None and not accepted and now-last_send>=1:
                                        tx.sendto(command,(source,args.cmd_port)); last_send=now
                                    if packet.mission_id==mission_id:
                                        accepted=True
                                        if phase in (8,9,10,11):
                                            stats['outcome']=PHASES[phase]; terminal=True
                                            if phase==10 and checked_expect is not None:
                                                print('\nThe drone REJECTED the mission. It re-reads the PX4 parameters before arming, so\n'
                                                      'if they changed after the laptop check (or PX4 did not answer), it refuses.\n'
                                                      f'Last reported: EKF2_EV_CTRL {packet.px4_ev_ctrl}, EKF2_EVA_NOISE '
                                                      f'{packet.px4_eva_noise:.3f} rad, SENS_FLOW_SCALE {packet.px4_flow_scale:.3f}. '
                                                      'The ESP log (idf.py monitor) names the reason: "Mission refused".',flush=True)
                                            break
                                if now-last_print>5:
                                    print(f'PX4 packets={stats["telemetry_packets"]} ToF packets={stats["tof_packets"]} '
                                          f'sync={packet.sync_locked} rtt={packet.sync_rtt_us} us; sample age={packet.px4_pos_age_ms} ms')
                                    last_print=now; raw.flush(); telem_handle.flush()
                            else:
                                stats['tof_packets']+=1
                                if not frame.sync_locked: stats['unsynced_tof']+=1
                                name=f'{frame.boot_id}:{frame.sensor}'
                                sensor=stats['sensors'].setdefault(name,dict(received=0,sequence_gaps=0,reordered=0,
                                    first_read_us=frame.read_end_us,last_read_us=frame.read_end_us,last_sequence=0,last_streamcount=None,
                                    streamcount_gaps=0,unbounded_timing=0,max_sync_rtt_us=0,
                                    minimum_wire_utilisation=frame.transfer_bytes*8*frame.hz*9/400000,
                                    maximum_queue_drops=0,max_read_duration_us=0,max_readiness_halfwidth_us=0,
                                    profile=f'{frame.side}x{frame.side}_{frame.hz}'))
                                if sensor['last_sequence']:
                                    delta=(frame.sequence-sensor['last_sequence'])&0xffffffff
                                    if delta==0 or delta>=0x80000000: sensor['reordered']+=1
                                    else: sensor['sequence_gaps']+=delta-1
                                if not sensor['last_sequence'] or 0<((frame.sequence-sensor['last_sequence'])&0xffffffff)<0x80000000:
                                    sensor['last_sequence']=frame.sequence
                                newest=not sensor['last_sequence'] or frame.sequence==sensor['last_sequence']
                                if newest and sensor['last_streamcount'] is not None:
                                    stream_delta=(frame.streamcount-sensor['last_streamcount'])%255
                                    sensor['streamcount_gaps']+=max(0,stream_delta-1)
                                if newest: sensor['last_streamcount']=frame.streamcount
                                sensor['unbounded_timing']+=int(frame.readiness_halfwidth_us is None)
                                if frame.sync_locked: sensor['max_sync_rtt_us']=max(sensor['max_sync_rtt_us'],frame.sync_rtt_us)
                                sensor['first_read_us']=min(sensor['first_read_us'],frame.read_end_us)
                                sensor['received']+=1; sensor['last_read_us']=max(sensor['last_read_us'],frame.read_end_us)
                                sensor['maximum_queue_drops']=max(sensor['maximum_queue_drops'],frame.queue_drops)
                                sensor['max_read_duration_us']=max(sensor['max_read_duration_us'],frame.read_end_us-frame.read_start_us)
                                sensor['max_readiness_halfwidth_us']=max(sensor['max_readiness_halfwidth_us'],frame.readiness_halfwidth_us or 0)
                                if args.record_tof: fw.writerow(frame_row(frame,received,mono,ip))
                        if terminal: break
                    if terminal: break
            except KeyboardInterrupt:
                stats['outcome']='interrupted'; land_on_abort()
            except Exception:
                land_on_abort(); raise
    except ParamCheckError as exc:
        stats['outcome']='start_check_failed' if 'START-BOX' in str(exc) else 'param_check_failed'
        stats['error']=str(exc); print(exc,flush=True)
    except (OSError,RuntimeError) as exc:
        stats['outcome']='error'; stats['error']=str(exc); print(f'Error: {exc}')
    finally:
        for sensor in stats['sensors'].values():
            span=(sensor['last_read_us']-sensor['first_read_us'])/1e6
            sensor['observed_hz']=(sensor['received']-sensor['reordered']-1)/span if span>0 else None
        stats['finished_unix_ns']=time.time_ns()
        (directory/'summary.json').write_text(json.dumps(stats,indent=2)+'\n')
        print(f'Saved {directory}; outcome={stats["outcome"]}')
        finish_loc_receiver(loc_rx,args,source)
    return 0 if stats['outcome'] in ('completed','DONE','interrupted') else 1
if __name__=='__main__': raise SystemExit(main())
