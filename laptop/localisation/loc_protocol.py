"""Localisation log upload format: mirror of main/loc_upload.h (keep in step;
bump VERSION on both sides on any change)."""
from __future__ import annotations

import struct

VERSION = 1
PKT_SUMMARY, PKT_RECORD, PKT_END = 0x30, 0x31, 0x32
FRAMES, DIRS, COLS = 5, 8, 8

HEADER = struct.Struct('<BBBBIHH')
SUMMARY = struct.Struct('<8s32sIIBBBB8ff3f3ffB3xffIIII11I')
FRAME = struct.Struct(f'<3f{DIRS * COLS}h')
RECORD_HEAD = struct.Struct('<QI3f3f3f3f6ffHHHBBIIBBH3f')
RECORD_SIZE = RECORD_HEAD.size + FRAMES * FRAME.size
END = struct.Struct('<I')

assert HEADER.size == 12 and FRAME.size == 140 and RECORD_SIZE == 820

# loc_status_t (components/localisation/localise.h)
STATUS = ['ok', 'too_few_points', 'low_overlap', 'not_converged', 'unobservable', 'spread', 'no_map', 'waiting_init']
# LOC_REC_* flags
ACCEPT, SENT, SENDING, ARMED, INIT, INIT_STACK, RESEED = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40
# experiment_phase_t (main/experiment_task.h)
PHASES = ['idle', 'prestream', 'offboard', 'arm', 'takeoff', 'dwell', 'leg', 'land', 'done', 'abort',
          'rejected', 'pilot_takeover']
PHASE_DWELL = 5

SUMMARY_FIELDS = (
    'method', 'map_file', 'record_count', 'dropped', 'sensor_count', 'columns', 'tof_hz', '_r',
    *[f'sensor_yaw_{k}' for k in range(8)], 'sensor_offset_m',
    'start_x', 'start_y', 'start_yaw', 'init_x', 'init_y', 'init_yaw', 'init_score', 'init_ok',
    'gate_max_jump_m', 'gate_max_jump_rad', 'gate_lost_after_ms', 'accepted', 'rejected', 'sent',
    'internal_total', 'internal_free_start', 'internal_free_min',
    'psram_total', 'psram_free_start', 'psram_free_min',
    'map_bytes', 'log_bytes', 'static_bytes', 'task_stack_size', 'task_stack_free_min')

RECORD_FIELDS = (
    't_us', 'px4_boot_ms', 'ekf_x', 'ekf_y', 'ekf_yaw', 'odom_x', 'odom_y', 'odom_yaw',
    'guess_x', 'guess_y', 'guess_yaw', 'x', 'y', 'yaw',
    'cov_xx', 'cov_xy', 'cov_xyaw', 'cov_yy', 'cov_yyaw', 'cov_yawyaw', 'score',
    'n', 'matched', 'iterations', 'status', 'flags', 'match_us', 'latency_us', 'phase', 'corner', 'seq',
    'first_x', 'first_y', 'first_yaw')


def parse_header(data: bytes) -> dict | None:
    if len(data) < HEADER.size:
        return None
    t, ver, drone, _, run_id, index, total = HEADER.unpack_from(data)
    if ver != VERSION or t not in (PKT_SUMMARY, PKT_RECORD, PKT_END):
        return None
    return dict(type=t, drone=drone, run_id=run_id, index=index, total=total)


def parse_summary(data: bytes) -> dict:
    v = SUMMARY.unpack_from(data, HEADER.size)
    d = dict(zip(SUMMARY_FIELDS, v))
    d.pop('_r')
    for k in ('method', 'map_file'):
        d[k] = d[k].split(b'\0', 1)[0].decode()
    d['sensor_yaw_rad'] = [d.pop(f'sensor_yaw_{k}') for k in range(8)]
    return d


def parse_record(data: bytes) -> tuple[int, dict, list]:
    """(seq within run, fields, frames [(dx, dy, dyaw, dists[8][8])])"""
    (seq,) = struct.unpack_from('<I', data, HEADER.size)
    off = HEADER.size + 4
    rec = dict(zip(RECORD_FIELDS, RECORD_HEAD.unpack_from(data, off)))
    off += RECORD_HEAD.size
    frames = []
    for _ in range(FRAMES):
        v = FRAME.unpack_from(data, off)
        off += FRAME.size
        frames.append((v[0], v[1], v[2], [list(v[3 + d * COLS: 3 + (d + 1) * COLS]) for d in range(DIRS)]))
    return seq, rec, frames


def pack_header(t, run_id, index, total, drone=0) -> bytes:
    return HEADER.pack(t, VERSION, drone, 0, run_id, index, total)


def pack_record(run_id, index, total, seq, rec: dict, frames=None) -> bytes:
    frames = frames or [(0., 0., 0., [[-1] * COLS for _ in range(DIRS)])] * FRAMES
    body = RECORD_HEAD.pack(*[rec.get(k, 0) for k in RECORD_FIELDS])
    body += b''.join(FRAME.pack(dx, dy, dyaw, *[v for row in dists for v in row]) for dx, dy, dyaw, dists in frames)
    return pack_header(PKT_RECORD, run_id, index, total) + struct.pack('<I', seq) + body


def pack_summary(run_id, total, **fields) -> bytes:
    vals = []
    for k in SUMMARY_FIELDS:
        if k.startswith('sensor_yaw_'):
            vals.append(fields.get('sensor_yaw_rad', [0.] * 8)[int(k[-1])])
        elif k in ('method', 'map_file'):
            vals.append(fields.get(k, '').encode())
        else:
            vals.append(fields.get(k, 0))
    return pack_header(PKT_SUMMARY, run_id, 0, total) + SUMMARY.pack(*vals)


def pack_end(run_id, total, count) -> bytes:
    return pack_header(PKT_END, run_id, total - 1, total) + END.pack(count)
