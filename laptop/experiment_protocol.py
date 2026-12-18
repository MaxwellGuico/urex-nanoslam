"""Native frame recording and onboard experiment command. Uses UDP 5005/5006/5007."""
from __future__ import annotations
from dataclasses import dataclass
import math
from pathlib import Path
import struct
HEADER = struct.Struct('<8B3I6Qq2IH2B')
COMMAND = struct.Struct('<BBBI4f')
PHASES = ('IDLE','PRESTREAM','OFFBOARD','ARM','TAKEOFF','DWELL','LEG','LAND',
          'DONE','ABORT','REJECTED','PILOT_TAKEOVER')
@dataclass(frozen=True)
class NativeFrame:
    drone_id: int
    sensor: int
    side: int
    hz: int
    flags: int
    boot_id: int
    sequence: int
    queue_drops: int
    ready_before_us: int
    ready_after_us: int
    read_start_us: int
    read_end_us: int
    previous_not_ready_us: int
    send_us: int
    clock_offset_us: int
    sync_rtt_us: int
    sync_age_us: int
    transfer_bytes: int
    streamcount: int
    sync_samples: int
    distances: tuple[int, ...]
    statuses: tuple[int, ...]
    @property
    def sync_locked(self):
        return bool(self.flags & 1) and self.sync_age_us <= 2_000_000 and self.sync_rtt_us <= 5000
    @property
    def frame_reference_us(self):
        if self.flags & 2 and not self.flags & 4:
            return (self.previous_not_ready_us+self.ready_after_us)//2
        return self.read_end_us
    @property
    def reference_method(self):
        return 'ready_bracket_midpoint' if self.flags & 2 and not self.flags & 4 else 'read_end_unbounded'
    @property
    def readiness_halfwidth_us(self):
        if self.reference_method == 'ready_bracket_midpoint':
            return (self.ready_after_us-self.previous_not_ready_us+1)//2
        return None

def decode_native(data: bytes) -> NativeFrame | None:
    if len(data)<HEADER.size: return None
    f=HEADER.unpack_from(data)
    kind,version,drone,sensor,rows,cols,hz,flags=f[:8]
    n=rows*cols
    if kind!=5 or version!=1 or sensor>=8 or rows not in (4,8) or cols!=rows: return None
    if not 1<=hz<=(15 if rows==8 else 60) or len(data)!=HEADER.size+n*3: return None
    if flags & ~7: return None
    boot,seq,drops,rb,ra,rs,re,previous,sent,offset,rtt,age,size,stream,samples=f[8:]
    if not 0<rb<=ra<=rs<=re<=sent: return None
    if flags&2 and not 0<previous<=rb: return None
    distances=struct.unpack_from(f'<{n}h',data,HEADER.size)
    statuses=struct.unpack_from(f'<{n}B',data,HEADER.size+n*2)
    return NativeFrame(drone,sensor,rows,hz,flags,boot,seq,drops,rb,ra,rs,re,previous,
                       sent,offset,rtt,age,size,stream,samples,distances,statuses)

# Firmware mission codes (main/experiment_task.h). 'rectangle-centred' takes
# off at the middle of the bottom (south) edge and needs firmware with mode 3.
# 'goto' (6): fly to one point (length forward, width right of the start box; either
# may be negative), hover 5 s there and land there.
MODE_CODES={'takeoff-land':1,'rectangle':2,'rectangle-centred':3,'square-laps':4,'corner-laps':5,'goto':6}
SQUARE_LAPS=4  # EXPERIMENT_SQUARE_LAPS in main/experiment_plan.h (default)
SQUARE_LAPS_MAX=10  # EXPERIMENT_SQUARE_LAPS_MAX

def mission_waypoints(mode: str, width=1., length=1., laps=SQUARE_LAPS):
    """(forward, right) waypoints relative to the drone's nose at takeoff, as
    experiment_waypoint() in main/experiment_plan.c defines them; the firmware
    rotates them by PX4's takeoff heading. First = takeoff, last = landing."""
    if mode=='rectangle':
        return [(0,0),(length,0),(length,width),(0,width),(0,0)]
    if mode=='rectangle-centred':
        h=width/2
        return [(0,0),(0,-h),(length,-h),(length,h),(0,h),(0,0)]
    if mode=='square-laps':
        h=width/2
        return [(0,0)]+[(0,-h),(length,-h),(length,h),(0,h)]*laps+[(0,0)]
    if mode=='goto':
        return [(0,0),(length,width)]
    if mode=='corner-laps':   # takeoff at the back-left corner
        return [(0,0)]+[(length,0),(length,width),(0,width),(0,0)]*laps
    return [(0,0)]

def build_experiment(mission_id: int, mode: str, width=1., length=1., altitude=.5, speed=.3, laps=None,
                     expect=None):
    """laps (square-laps only): appended as byte 23; None sends the 23-byte
    command, which flies the firmware default (SQUARE_LAPS).
    expect: (EKF2_EV_CTRL, EKF2_EVA_NOISE or None, SENS_FLOW_SCALE or None): the 33-byte
    command (laps byte 0 = default), and the drone re-reads these from PX4 and
    refuses the mission if they differ (main/px4_params.h)."""
    if not 0<mission_id<2**32 or mode not in MODE_CODES:
        raise ValueError('Invalid mission ID or mode')
    if laps is not None and mode not in ('square-laps','corner-laps'):
        raise ValueError('laps only for square-laps / corner-laps')
    if laps is not None and not 1<=laps<=SQUARE_LAPS_MAX:
        raise ValueError('laps outside firmware limits')
    if mode=='goto':
        limits=((width,-10,10),(length,-10,10),(altitude,.3,2),(speed,.05,.5))
        if math.isfinite(width) and math.isfinite(length) and math.hypot(width,length)<.2:
            raise ValueError('goto target must be at least 0.2 m from the start box')
    else:
        limits=((width,.2,10),(length,.2,10),(altitude,.3,2),(speed,.05,.5))
    for value,low,high in limits:
        if not math.isfinite(value) or not low<=value<=high: raise ValueError('Mission parameters outside firmware limits')
    command=COMMAND.pack(2,7,MODE_CODES[mode],mission_id,width,length,altitude,speed)
    if expect is not None:
        ev,eva,flow=expect
        if not -1<ev<128: raise ValueError('EKF2_EV_CTRL outside int8')
        nan=float('nan')
        return command+bytes([laps or 0])+EXPECT.pack(ev,nan if eva is None else eva,nan if flow is None else flow)
    return command+bytes([laps]) if laps is not None else command


# --- PX4 parameter check (main/px4_params.h) -------------------------------------
# What each kind of test needs from PX4. --ev auto picks from what the build sends EKF2
# (telemetry build_vision: 1 = loc build, 2 = wall heading, 0 = nothing).
EXPECT = struct.Struct('<bff')
EV_PROFILES = {
    'loc':  dict(ev_ctrl=9, eva_noise=0.32, what='map localisation fused (position + yaw)',
                 file='qgc-params/urex-drone-loc-ev-on-v116.params'),
    'head': dict(ev_ctrl=8, eva_noise=0.05, what='wall heading fused (yaw only)',
                 file='qgc-params/urex-drone-head-ev-yaw-v116.params'),
    'off':  dict(ev_ctrl=0, eva_noise=None, what='optical flow only (external vision ignored)',
                 file='qgc-params/urex-drone-ev-off.params'),
}
BUILD_VISION_EV = {0: 'off', 1: 'loc', 2: 'head'}
PARAM_MAX_AGE_MS = 5000   # firmware re-reads every 2 s
FLOAT_TOL = 0.005         # PX4P_FLOAT_TOL


def expected_flow_scale(drone_id: int, path=Path(__file__).resolve().parents[1]/'config'/'px4_expected.json'):
    """SENS_FLOW_SCALE tuned for this drone (config/px4_expected.json), or None."""
    import json
    try: table=json.loads(Path(path).read_text())
    except FileNotFoundError: return None
    return table.get(str(drone_id),{}).get('SENS_FLOW_SCALE')


@dataclass(frozen=True)
class ParamVerdict:
    state: str          # 'ok', 'wait' (not read yet), 'fail', 'old' (firmware without the report)
    ev: str | None      # profile checked
    message: str
    expect: tuple | None = None   # for build_experiment(expect=...)


def _deg(rad): return f'{math.degrees(rad):.2f} deg in QGC'


def check_px4_params(packet, ev='auto', flow_scale=None) -> ParamVerdict:
    """Compare the PX4 parameters in a telemetry packet with what the test needs."""
    if packet.px4_ev_ctrl is None:
        return ParamVerdict('old', None,
            'This firmware does not report PX4 parameters, so the parameter check cannot run.\n'
            '  Rebuild and reflash the build (any build from 18 Dec 2026 on reports them),\n'
            '  or add --skip-param-check to fly without the check.')
    if ev=='auto':
        ev=BUILD_VISION_EV.get(packet.build_vision,'off')
    want=EV_PROFILES[ev]
    if packet.px4_ev_ctrl<0 or packet.px4_params_age_ms is None or packet.px4_params_age_ms>PARAM_MAX_AGE_MS:
        return ParamVerdict('wait', ev, 'waiting for the drone to read EKF2_EV_CTRL, EKF2_EVA_NOISE and '
                            'SENS_FLOW_SCALE from PX4 ...')
    rows=[]; bad=[]
    def row(name, have, need, fmt, ok):
        rows.append(f'  {"OK " if ok else "BAD"}  {name:<16} = {fmt(have):<24} expected {fmt(need) if need is not None else "(not checked)"}')
        if not ok: bad.append(name)
    row('EKF2_EV_CTRL', packet.px4_ev_ctrl, want['ev_ctrl'], str, packet.px4_ev_ctrl==want['ev_ctrl'])
    eva=want['eva_noise']
    row('EKF2_EVA_NOISE', packet.px4_eva_noise, eva, lambda v: f'{v:.3f} rad ({_deg(v)})',
        eva is None or abs(packet.px4_eva_noise-eva)<=FLOAT_TOL)
    fs=packet.px4_flow_scale
    row('SENS_FLOW_SCALE', fs, flow_scale, lambda v: f'{v:.3f}',
        flow_scale is None or (math.isfinite(fs) and abs(fs-flow_scale)<=FLOAT_TOL))
    head=f'PX4 parameters for this test: {ev} = {want["what"]}'
    if not bad:
        return ParamVerdict('ok', ev, head+'\n'+'\n'.join(rows), (want['ev_ctrl'], eva, flow_scale))
    fix=[]
    if set(bad)&{'EKF2_EV_CTRL','EKF2_EVA_NOISE'}:
        fix.append(f'  In QGC: Parameters > Tools > Load from file > {want["file"]}')
    if 'SENS_FLOW_SCALE' in bad:
        fix.append(f'  Set SENS_FLOW_SCALE to {flow_scale:.2f} in QGC (or update config/px4_expected.json '
                   'after a new calibration)')
    fix.append('  Reboot the flight controller, then run this command again.')
    other=[k for k in EV_PROFILES if k!=ev and EV_PROFILES[k]['ev_ctrl']==packet.px4_ev_ctrl]
    if other and 'EKF2_EV_CTRL' in bad:
        fix.append(f'  (PX4 is set up for --ev {other[0]}: {EV_PROFILES[other[0]]["what"]}. If that is the '
                   f'test you meant, pass --ev {other[0]}.)')
    return ParamVerdict('fail', ev,
        '\n' + '='*78 + f'\nPARAMETER CHECK FAILED: mission NOT sent ({", ".join(bad)} wrong)\n'
        + head+'\n'+'\n'.join(rows)+'\nFix:\n'+'\n'.join(fix)+'\n'+'='*78)


def map_to_start(north: float, east: float, start_north: float, start_east: float, start_yaw_deg: float):
    """A point in the localisation map frame (PX4 NED of the mapping run, metres) as
    (forward, right) of the start box, whose pose in the map is start_* (yaw in degrees
    clockwise from map north, as CONFIG_LOC_START_YAW_CDEG / 100). This is how the
    firmware lays a mission out once EKF2 is in the map frame."""
    yaw=math.radians(start_yaw_deg)
    dn,de=north-start_north,east-start_east
    return dn*math.cos(yaw)+de*math.sin(yaw), -dn*math.sin(yaw)+de*math.cos(yaw)


def read_loc_start(sdkconfig) -> tuple[float, float, float]:
    """(north m, east m, yaw deg) of CONFIG_LOC_START_* in a build's sdkconfig."""
    values={}
    for line in Path(sdkconfig).read_text().splitlines():
        for key in ('CONFIG_LOC_START_X_MM','CONFIG_LOC_START_Y_MM','CONFIG_LOC_START_YAW_CDEG'):
            if line.startswith(key+'='): values[key]=int(line.split('=',1)[1])
    if len(values)!=3: raise ValueError(f'{sdkconfig}: no CONFIG_LOC_START_* (not a --loc build?)')
    return (values['CONFIG_LOC_START_X_MM']/1000, values['CONFIG_LOC_START_Y_MM']/1000,
            values['CONFIG_LOC_START_YAW_CDEG']/100)


# Wall-direction heading state (main/wifi_task.c, CONFIG_HEAD_ENABLED), 10 Hz on the
# telemetry port: type 0x48, drone_id, boot_id, esp_us, psi, corr, rate, ref0, ref1 (deg,
# deg/s), nref, sending, matched, seen.
HEAD = struct.Struct('<BBIQ5fBBII')
HEAD_TYPE = 0x48
HEAD_FIELDS = ('drone_id', 'boot_id', 'esp_us', 'psi_deg', 'corr_deg', 'rate_dps', 'ref0_deg', 'ref1_deg',
               'nref', 'sending', 'matched', 'seen')


def parse_head(data: bytes) -> dict | None:
    if len(data) != HEAD.size or data[0] != HEAD_TYPE:
        return None
    return dict(zip(HEAD_FIELDS, HEAD.unpack(data)[1:]))


# --- PX4 state in the start box (18 Dec) ------------------------------------------
# A localisation flight needs PX4 to start from about where it booted, square to the
# start box. Left over from a previous flight (no reboot), a large heading error makes
# EKF2 reject every vision fix (18 Dec run 27: heading -60 deg in the box, 0 % fused,
# flew the wrong way). A leftover position is reset by the first fix, so its limit is loose.
START_MAX_HEADING_DEG = 10.0
START_MAX_POS_M = 1.0


def check_start_pose(packet) -> str | None:
    """None if PX4's pose in the start box is fit for a localisation flight, else the error text."""
    hdg = (math.degrees(packet.heading_rad) + 180) % 360 - 180
    pos = math.hypot(packet.ned_x, packet.ned_y)
    bad = []
    if abs(hdg) > START_MAX_HEADING_DEG:
        bad.append(f'  heading  {hdg:+.1f} deg   (limit +-{START_MAX_HEADING_DEG:.0f} deg)')
    if pos > START_MAX_POS_M:
        bad.append(f'  position ({packet.ned_x:+.2f}, {packet.ned_y:+.2f}) m, {pos:.2f} m from where PX4 booted '
                   f'(limit {START_MAX_POS_M:.1f} m)')
    if not bad:
        return None
    return ('\n' + '='*78 + '\nSTART-BOX CHECK FAILED: mission NOT sent. PX4 still carries the last flight\'s '
            'position/heading:\n' + '\n'.join(bad) +
            '\nFix: with the drone square in the start box, reboot the flight controller '
            '(QGC > Tools > Reboot Vehicle),\n     wait for it to reconnect, then run this command again.\n' + '='*78)
