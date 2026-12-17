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

def build_experiment(mission_id: int, mode: str, width=1., length=1., altitude=.5, speed=.3, laps=None):
    """laps (square-laps only): appended as byte 23; None sends the 23-byte
    command, which flies the firmware default (SQUARE_LAPS)."""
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
    return command+bytes([laps]) if laps is not None else command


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
