#!/usr/bin/env python3
"""Log Vicon poses arriving over UDP on the drone laptop.

Three sources:
  - --datastream HOST: read Tracker's DataStream server directly (port 801)
    over the hotspot. Nothing to configure on the Vicon laptop except Tracker
    being live. Needs pyvicon-datastream: run with ~/.venvs/vicon/bin/python.
UDP (default), detected per packet:
  - Vicon Tracker's own "UDP Object Stream" (no software on the Vicon laptop:
    in Tracker set the stream's IP to this laptop's hotspot address and the
    port to 51001). Per frame: uint32 frame number, uint8 item count, then per
    object uint8 id, uint16 size, 24-byte name, 3 doubles translation (mm),
    3 doubles rotation (rad, Euler XYZ). No capture time or rate is sent.
  - vicon_relay.py (DataStream SDK), which adds Vicon-side capture times and
    quaternions.

Runs on the drone laptop, alongside run_experiment.py / loc_receive.py.
Every packet is stamped with this laptop's clocks (host_receive_ns =
time.time_ns(), host_monotonic_ns = time.monotonic_ns()), the same columns the
drone telemetry logs use, so both line up on one clock.

    python3 laptop/vicon/vicon_logger.py                    # results/vicon/<date-time>/
    ~/.venvs/vicon/bin/python laptop/vicon/vicon_logger.py --datastream 172.20.10.2
    python3 laptop/vicon/vicon_logger.py --out results/vicon/mcl_run13

Writes vicon.csv (one row per subject per frame) and meta.json. Prints rate,
lost packets and occlusion every 2 s. Stop with Ctrl-C.

Columns: host_receive_ns, host_monotonic_ns, source_ip, seq, frame,
capture_unix_ns (Vicon laptop clock), latency_s, rate_hz, subject, occluded,
x_m, y_m, z_m, qx, qy, qz, qw (relay only), rx_rad, ry_rad, rz_rad (Tracker
stream only), yaw_deg (about Vicon z, counter-clockwise; Tracker: rz). Empty
cells: not sent by that source.

Check the Tracker rotation convention once: turn the drone 90 deg left on the
floor; yaw_deg should rise by 90 while rx/ry stay near 0.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vicon_relay import DEFAULT_PORT, MAGIC, PACKET  # noqa: E402

TRACKER_ITEM = struct.Struct('<BH24s6d')   # id, size, name, tx ty tz (mm), rx ry rz (rad)
TRACKER_ITEM_DATA = 72                      # name + 6 doubles: the "size" field

ROOT = Path(__file__).resolve().parents[2]
UNKNOWN_DUMP: Path | None = None              # set in main(): <out>/unknown_packet.bin
FIELDS = ['host_receive_ns', 'host_monotonic_ns', 'source_ip', 'seq', 'frame', 'capture_unix_ns',
          'latency_s', 'rate_hz', 'subject', 'occluded', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw',
          'rx_rad', 'ry_rad', 'rz_rad', 'yaw_deg']


def decode_tracker(data: bytes) -> list[dict] | None:
    """Vicon Tracker UDP Object Stream packet -> one row per object, or None."""
    if len(data) < 5:
        return None
    frame, count = struct.unpack_from('<IB', data)
    off, rows = 5, []
    for _ in range(count):
        if off + TRACKER_ITEM.size > len(data):
            return None
        _id, size, name, tx, ty, tz, rx, ry, rz = TRACKER_ITEM.unpack_from(data, off)
        if size != TRACKER_ITEM_DATA:
            return None
        off += 3 + size
        # An untracked object is sent with all-zero values
        occluded = int(tx == ty == tz == rx == ry == rz == 0.0)
        rows.append(dict(frame=frame, subject=name.split(b'\0')[0].decode(errors='replace'), occluded=occluded,
                         x_m=tx / 1000, y_m=ty / 1000, z_m=tz / 1000, rx_rad=rx, ry_rad=ry, rz_rad=rz,
                         yaw_deg=round(math.degrees(rz), 3)))
    # Tracker pads each packet with zeros up to its UDP buffer size: accept that padding
    return rows if rows and not data[off:].strip(b'\0') else None


def decode_any(data: bytes) -> list[dict]:
    """Relay packet or Tracker stream packet -> rows (empty if neither)."""
    if data[:4] == MAGIC:
        row = decode(data)
        return [row] if row else []
    return decode_tracker(data) or []


def decode(data: bytes) -> dict | None:
    if len(data) != PACKET.size or data[:4] != MAGIC:
        return None
    (_, version, occluded, seq, frame, capture_ns, latency, rate,
     x, y, z, qx, qy, qz, qw, name) = PACKET.unpack(data)
    if version != 1:
        return None
    yaw = math.degrees(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return dict(seq=seq, frame=frame, capture_unix_ns=capture_ns, latency_s=round(latency, 6),
                rate_hz=round(rate, 3), subject=name.rstrip(b'\0').decode(errors='replace'),
                occluded=occluded, x_m=x, y_m=y, z_m=z, qx=qx, qy=qy, qz=qz, qw=qw, yaw_deg=round(yaw, 3))


def udp_batches(bind: str, port: int):
    """Yields (rows, source_ip, receive_ns, monotonic_ns, bad_len) per packet, or None every 0.2 s idle."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((bind, port))
    except OSError as exc:
        sys.exit(f'Cannot listen on UDP {bind}:{port}: {exc}')
    sock.settimeout(0.2)
    while True:
        try:
            data, (ip, _) = sock.recvfrom(65535)
        except socket.timeout:
            yield None
            continue
        received, mono = time.time_ns(), time.monotonic_ns()
        rows = decode_any(data)
        if not rows and UNKNOWN_DUMP is not None and not UNKNOWN_DUMP.exists():
            UNKNOWN_DUMP.write_bytes(data)              # first unreadable packet, for checking its format
        yield rows, ip, received, mono, (0 if rows else len(data))


def datastream_batches(host: str, client=None):
    """Same as udp_batches, reading Tracker's DataStream server (host[:801]) with pyvicon-datastream."""
    import pyvicon_datastream as pv
    if ':' not in host:
        host += ':801'
    c = client or pv.PyViconDatastream()
    if c.connect(host) != pv.Result.Success:
        sys.exit(f'Cannot connect to Vicon DataStream at {host}: is Tracker running and reachable?')
    c.enable_segment_data()
    c.set_stream_mode(pv.StreamMode.ServerPush)
    last = None
    while True:
        if c.get_frame() != pv.Result.Success:
            yield None                        # Tracker not live, or no new frame yet
            continue
        received, mono = time.time_ns(), time.monotonic_ns()
        frame = c.get_frame_number()
        if frame == last:
            yield None
            continue
        last = frame
        latency, rate = float(c.get_latency_total()), float(c.get_frame_rate())
        rows = []
        for i in range(c.get_subject_count()):
            name = c.get_subject_name(i)
            seg = c.get_subject_root_segment_name(name)
            t = c.get_segment_global_translation(name, seg)
            q = c.get_segment_global_quaternion(name, seg)
            occluded = t is None or q is None or not any(t)
            t = list(t) if t is not None else [0.0, 0.0, 0.0]
            q = list(q) if q is not None else [0.0, 0.0, 0.0, 1.0]
            yaw = math.degrees(math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
            # Tracker reports nonsense latencies while starting up (1801 s seen): leave capture time empty then
            capture = received - int(latency * 1e9) if 0 <= latency < 0.5 else ''
            rows.append(dict(frame=frame, capture_unix_ns=capture, latency_s=round(latency, 6),
                             rate_hz=round(rate, 3), subject=name, occluded=int(occluded),
                             x_m=t[0] / 1000, y_m=t[1] / 1000, z_m=t[2] / 1000,
                             qx=q[0], qy=q[1], qz=q[2], qw=q[3], yaw_deg=round(yaw, 3)))
        yield rows, host.split(':')[0], received, mono, 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=DEFAULT_PORT)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--out', type=Path, help='output folder (default results/vicon/<date-time>)')
    ap.add_argument('--duration', type=float, help='stop after this many seconds')
    ap.add_argument('--datastream', metavar='HOST', help="read Tracker's DataStream server, e.g. 172.20.10.2")
    args = ap.parse_args(argv)
    out = args.out or ROOT / 'results' / 'vicon' / datetime.now().strftime('%Y%m%d-%H%M%S')
    out.mkdir(parents=True, exist_ok=True)
    global UNKNOWN_DUMP
    UNKNOWN_DUMP = out / 'unknown_packet.bin'
    batches = datastream_batches(args.datastream) if args.datastream else udp_batches(args.bind, args.port)
    (out / 'meta.json').write_text(json.dumps(dict(
        started_unix_ns=time.time_ns(), source=f'datastream {args.datastream}' if args.datastream else f'udp {args.port}', frame='Vicon global (z up), metres',
        note='capture_unix_ns is the Vicon laptop clock; host_* columns are this laptop'), indent=2) + '\n')
    print(f"{'Reading DataStream ' + args.datastream if args.datastream else f'Listening on UDP {args.port}'}, "
          f'writing {out / "vicon.csv"} (Ctrl-C to stop)')
    began = time.monotonic()
    stats = dict(n=0, occ=0, lost=0, bad=0, bad_len=0, last_seq=None, subjects=set(), source=None)
    report = time.monotonic() + 2
    with (out / 'vicon.csv').open('w', newline='') as fh:
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        writer.writeheader()
        try:
            while args.duration is None or time.monotonic() - began < args.duration:
                batch = next(batches)
                rows = []
                if batch is not None:
                    rows, ip, received, mono, bad_len = batch
                    if bad_len:
                        stats['bad'] += 1
                        stats['bad_len'] = bad_len
                for row in rows:
                        if 'seq' in row and stats['last_seq'] is not None:
                            gap = (row['seq'] - stats['last_seq'] - 1) & 0xFFFFFFFF
                            if gap < 1_000_000:
                                stats['lost'] += gap
                        if 'seq' in row:
                            stats['last_seq'] = row['seq']
                        stats['n'] += 1
                        stats['occ'] += row['occluded']
                        stats['subjects'].add(row['subject'])
                        stats['source'] = ip
                        writer.writerow(dict(row, host_receive_ns=received, host_monotonic_ns=mono, source_ip=ip))
                if time.monotonic() >= report:
                    fh.flush()
                    n = stats['n']
                    print(f"  {n / 2:5.0f} poses/s  lost {stats['lost']}  occluded {stats['occ']}/{n}  "
                          f"from {stats['source'] or '-'}  subjects: {', '.join(sorted(stats['subjects'])) or '-'}"
                          if n else ('  no frames: is Tracker live (cameras running, object tracked)?' if args.datastream
                                     else '  waiting for Vicon packets (Tracker UDP stream or vicon_relay.py) ...'))
                    if stats['bad']:
                        print(f"  {stats['bad']} packets not understood (last {stats['bad_len']} bytes): "
                              f'first one saved as {UNKNOWN_DUMP}')
                    stats.update(n=0, occ=0, lost=0, bad=0, subjects=set())
                    report = time.monotonic() + 2
        except KeyboardInterrupt:
            pass
    print(f'Saved {out / "vicon.csv"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
