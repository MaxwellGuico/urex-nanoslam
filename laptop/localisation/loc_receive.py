#!/usr/bin/env python3
"""Receive the post-flight localisation log from the drone (UDP 5009).

Firmware built with scripts/prepare_experiment.py --loc <method> logs every scan
from arming to disarming and uploads the log after landing (main/loc_upload.h).
Each run is written to results/localisation/<method>/<method>_run<N>_<date>_<time>/:

  packets.bin          raw datagrams (u32 length + bytes), for --replay
  records.csv          one row per scan: EKF2 pose, odometry, guess, method pose,
                       covariance, score, accept/sent flags, time per scan, mission
                       phase/corner
  scans.npz            raw scans: frames (n, 5, 8, 8) mm, frame motion (n, 5, 3),
                       first-frame odometry pose (n, 3)
  summary.json         method, map, init result, gate settings, accept %, time per
                       scan (median/max), RAM (internal vs PSRAM)
  hovers.csv           detected corner hovers (lap, corner, start/end time)
  ground_truth.csv     template: one row per hover (t, x, y, yaw) to fill in by eye
  overview.png         EKF2 / method / odometry paths and per-scan score

Usage:
  python3 laptop/localisation/loc_receive.py                 # listen, write each run
  python3 laptop/localisation/loc_receive.py --replay RUN/packets.bin --output OUT
"""
from __future__ import annotations

import argparse
import csv
import json
import socket
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'common'))
import loc_protocol as lp  # noqa: E402
from run_naming import next_run_name  # noqa: E402


class Run:
    def __init__(self, run_id: int):
        self.run_id = run_id
        self.summary: dict | None = None
        self.records: dict[int, tuple[dict, list]] = {}
        self.end_count: int | None = None
        self.total: int | None = None
        self.packets: list[bytes] = []
        self.last_rx = time.monotonic()

    def feed(self, data: bytes, hdr: dict) -> None:
        # Parse first: a malformed packet raises before anything is stored
        if hdr['type'] == lp.PKT_SUMMARY:
            self.summary = lp.parse_summary(data)
        elif hdr['type'] == lp.PKT_RECORD:
            seq, rec, frames = lp.parse_record(data)
            self.records.setdefault(seq, (rec, frames))
        elif hdr['type'] == lp.PKT_END:
            (self.end_count,) = lp.END.unpack_from(data, lp.HEADER.size)
        self.packets.append(data)
        self.last_rx = time.monotonic()
        self.total = hdr['total']

    @property
    def expected(self) -> int | None:
        if self.end_count is not None:
            return self.end_count
        return self.summary['record_count'] if self.summary else None

    def missing(self) -> list[int]:
        n = self.expected
        return [] if n is None else [k for k in range(n) if k not in self.records]

    def complete(self) -> bool:
        return self.summary is not None and self.expected is not None and not self.missing()


def detect_hovers(rows: list[dict]) -> list[dict]:
    """Consecutive armed records in the DWELL phase at the same corner. Corner 0 is
    the takeoff hover; corners 1.. are laps of 4 (mission mode 4)."""
    hovers, cur = [], None
    for r in rows:
        dwell = r['phase'] == lp.PHASE_DWELL and r['flags'] & lp.ARMED
        if dwell and cur and cur['corner_index'] == r['corner']:
            cur['t1'] = r['t']
            cur['rows'].append(r)
            continue
        if cur:
            hovers.append(cur)
            cur = None
        if dwell:
            cur = dict(corner_index=r['corner'], t0=r['t'], t1=r['t'], rows=[r])
    if cur:
        hovers.append(cur)
    for h in hovers:
        c = h['corner_index']
        h['lap'] = 0 if c == 0 else (c - 1) // 4 + 1
        h['corner'] = 0 if c == 0 else (c - 1) % 4 + 1
    return hovers


def rows_from(run: Run) -> list[dict]:
    rows = []
    t0 = None
    for seq in sorted(run.records):
        rec = dict(run.records[seq][0])
        if t0 is None:
            t0 = rec['t_us']
        rec['t'] = (rec['t_us'] - t0) / 1e6
        rec['accept'] = int(bool(rec['flags'] & lp.ACCEPT))
        rec['sent'] = int(bool(rec['flags'] & lp.SENT))
        rec['status_name'] = lp.STATUS[rec['status']] if rec['status'] < len(lp.STATUS) else '?'
        rec['seq_in_run'] = seq
        rows.append(rec)
    return rows


def write_run(run: Run, out_root: Path, *, name: str | None = None, plot: bool = True) -> Path:
    method = run.summary['method'] if run.summary else 'unknown'
    root = out_root / method
    name = name or next_run_name(method, datetime.now(), [root])
    out = root / name
    out.mkdir(parents=True, exist_ok=False)
    with open(out / 'packets.bin', 'wb') as f:
        for p in run.packets:
            f.write(struct.pack('<I', len(p)) + p)
    rows = rows_from(run)
    cols = ['seq_in_run', 't'] + list(lp.RECORD_FIELDS) + ['accept', 'sent', 'status_name']
    with open(out / 'records.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    if rows:
        seqs = sorted(run.records)
        dists = np.array([[fr[3] for fr in run.records[s][1]] for s in seqs], np.int16)
        motion = np.array([[fr[:3] for fr in run.records[s][1]] for s in seqs], np.float32)
        first = np.array([[run.records[s][0][k] for k in ('first_x', 'first_y', 'first_yaw')] for s in seqs],
                         np.float32)
        np.savez_compressed(out / 'scans.npz', dists_mm=dists, frame_motion=motion, first_pose=first,
                            t_us=np.array([run.records[s][0]['t_us'] for s in seqs], np.uint64),
                            sensor_yaw_rad=np.array(run.summary['sensor_yaw_rad'] if run.summary else [], np.float32),
                            sensor_offset_m=np.float32(run.summary['sensor_offset_m'] if run.summary else 0))
    hovers = detect_hovers(rows)
    with open(out / 'hovers.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['lap', 'corner', 't_start', 't_end', 'scans'])
        for h in hovers:
            w.writerow([h['lap'], h['corner'], f"{h['t0']:.2f}", f"{h['t1']:.2f}", len(h['rows'])])
    gt = out / 'ground_truth.csv'
    with open(gt, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw', 'lap', 'corner'])
        for h in hovers:
            w.writerow([f"{(h['t0'] + h['t1']) / 2:.2f}", '', '', '', h['lap'], h['corner']])
    armed = [r for r in rows if r['flags'] & lp.ARMED]
    times = np.array([r['match_us'] for r in armed], float) if armed else np.zeros(0)
    s = dict(run.summary or {})
    s.update(run_id=run.run_id, name=name, scans=len(rows), missing=len(run.missing()),
             complete=run.complete(),
             accepted_pct=100. * sum(r['accept'] for r in armed) / len(armed) if armed else None,
             sent_pct=100. * sum(r['sent'] for r in armed) / len(armed) if armed else None,
             scan_us_median=float(np.median(times)) if len(times) else None,
             scan_us_max=float(times.max()) if len(times) else None,
             latency_ms_median=float(np.median([r['latency_us'] for r in armed if r['sent']]) / 1e3)
             if any(r['sent'] for r in armed) else None,
             hovers=len(hovers))
    if run.summary:
        s['ram'] = dict(
            internal_used_peak=run.summary['internal_total'] - run.summary['internal_free_min'],
            internal_total=run.summary['internal_total'],
            psram_used_peak=run.summary['psram_total'] - run.summary['psram_free_min'],
            psram_total=run.summary['psram_total'],
            map_bytes_psram=run.summary['map_bytes'], log_bytes_psram=run.summary['log_bytes'],
            matcher_static_bytes_internal=run.summary['static_bytes'])
    (out / 'summary.json').write_text(json.dumps(s, indent=2) + '\n')
    if plot and rows:
        try:
            draw_overview(out / 'overview.png', rows, s)
        except ImportError:
            pass
    return out


def draw_overview(path: Path, rows: list[dict], summary: dict) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 5))
    for keys, label, colour in ((('ekf_x', 'ekf_y'), 'EKF2', '#7aa6d6'),
                                (('x', 'y'), f"{summary.get('method', '')} pose", '#e39b6b')):
        pts = np.array([[r[keys[0]], r[keys[1]]] for r in rows if r['flags'] & lp.ARMED])
        if len(pts):
            a.plot(pts[:, 1], pts[:, 0], '-', lw=1, color=colour, label=label)   # east right, north up
    acc = np.array([[r['y'], r['x']] for r in rows if r['accept']])
    if len(acc):
        a.plot(acc[:, 0], acc[:, 1], '.', ms=3, color='#c0703a', label='accepted')
    a.set_aspect('equal'); a.set_xlabel('east (m)'); a.set_ylabel('north (m)'); a.legend(fontsize=8)
    a.set_title('path (map frame)')
    t = [r['t'] for r in rows]
    b.plot(t, [r['score'] for r in rows], color='#8fbf8f', lw=1, label='score')
    b.plot(t, [r['accept'] for r in rows], color='#bbbbbb', lw=.8, label='accepted')
    b.set_xlabel('time (s)'); b.set_ylim(-.05, 1.05); b.legend(fontsize=8)
    b.set_title(f"accepted {summary.get('accepted_pct') or 0:.0f} %, scan {(summary.get('scan_us_median') or 0) / 1e3:.1f} ms median")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


class Collector:
    def __init__(self, out_root: Path, idle_s: float = 3.0):
        self.out_root, self.idle_s = out_root, idle_s
        self.runs: dict[int, Run] = {}
        self.written: set[int] = set()

    def feed(self, data: bytes) -> None:
        hdr = lp.parse_header(data)
        if hdr is None or hdr['run_id'] in self.written:
            return
        try:
            self.runs.setdefault(hdr['run_id'], Run(hdr['run_id'])).feed(data, hdr)
        except (struct.error, UnicodeDecodeError, ValueError, IndexError) as exc:
            print(f'ignored a malformed {len(data)}-byte packet: {exc}')

    def poll_idle(self, force=False) -> list[Path]:
        out = []
        for rid, run in list(self.runs.items()):
            if force or time.monotonic() - run.last_rx > self.idle_s:
                if run.summary is None and not run.records:
                    continue
                if run.missing():
                    print(f'run {rid}: {len(run.missing())} of {run.expected} scans missing after all repeats')
                path = write_run(run, self.out_root)
                print(f'run {rid}: {len(run.records)} scans -> {path}')
                out.append(path)
                self.written.add(rid)
                del self.runs[rid]
        return out


def replay(path: Path, collector: Collector) -> list[Path]:
    data = path.read_bytes()
    off = 0
    while off + 4 <= len(data):
        (n,) = struct.unpack_from('<I', data, off)
        collector.feed(data[off + 4: off + 4 + n])
        off += 4 + n
    return collector.poll_idle(force=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=5009)
    ap.add_argument('--output', type=Path, default=Path('results/localisation'))
    ap.add_argument('--replay', type=Path, help='packets.bin from an earlier run')
    ap.add_argument('--once', action='store_true', help='stop after one run')
    ap.add_argument('--drone-ip', default='172.20.10.8',
                    help='asked at start to re-send its last log (in case this was not running at landing)')
    ap.add_argument('--cmd-port', type=int, default=5006)
    ap.add_argument('--no-fetch', action='store_true', help='do not ask the drone to re-send its last log')
    args = ap.parse_args(argv)
    col = Collector(args.output)
    if args.replay:
        replay(args.replay, col)
        return 0
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(.5)
    print(f'listening on UDP {args.port}; land and disarm to upload')
    if not args.no_fetch:
        # CMD_LOC_UPLOAD (main/wifi_task.h): the drone re-sends the last flight's log if it is
        # on the ground and still holds one; ignored while flying. Runs already saved are skipped.
        try:
            sock.sendto(bytes([0x02, 0x08]), (args.drone_ip, args.cmd_port))
            print(f'asked {args.drone_ip} to re-send its last log (if any)')
        except OSError as exc:
            print(f'could not ask the drone for its last log: {exc}')
    try:
        while True:
            try:
                data, _ = sock.recvfrom(2048)
                col.feed(data)
            except socket.timeout:
                pass
            if col.poll_idle() and args.once:
                return 0
    except KeyboardInterrupt:
        col.poll_idle(force=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
