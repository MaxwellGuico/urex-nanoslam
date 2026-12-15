#!/usr/bin/env python3
"""Wall-direction heading: Python reference of components/localisation/wall_heading.c,
replayed on a recorded flight and (with Vicon) scored.

Heading = odometry heading (EKF2) + a correction c. Per ToF sensor frame, a straight
wall segment's direction is compared with reference directions taken in the first
hover; parallel walls share a direction, so no wall identity is needed. Design:
docs/superpowers/specs/2026-12-15-wall-heading-design.md.

    python3 laptop/localisation/wall_heading.py <experiment dir> [--ulg F]
        [--vicon vicon.csv --static-object X Y] [--out DIR]

Odometry: PX4 log (vehicle_local_position, resets removed) or, without a log, the
ESP telemetry (resets = position steps EKF2's own velocity does not explain).
Truth (with Vicon): per leg, the Vicon track direction vs odometry's, interpolated
between leg midpoints; Vicon is rotated so hover -> corner 1 matches odometry.
Writes <out>/wall_heading.csv (t, corr_deg, rate_dps, matched) and, with Vicon,
summary.json (track-direction scores) and wall_heading.png (measured yaw).
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
from pathlib import Path

import numpy as np

# Measured 2026-12-15 (Vicon flights of Dec 10 and Dec 15); = firmware TOF_RING_CAL.
SENSOR_CAL_DEG = [3.66, 3.80, 3.13, 2.51, 3.53, 3.25, 1.12, 2.91]
FRONT_IDX = 1
LENS_M = 0.037
COL = np.array([np.pi / 8 - np.pi / 64 - c * np.pi / 32 for c in range(8)])   # col 0 most clockwise
CFG = dict(cluster_deg=8.0, min_ref_count=10, min_ref_share=0.2, ref_sep_deg=20.0, assoc_deg=6.0, clip_deg=3.0,
           k=0.01, ki=0.0002, rate_max_dps=0.3, stale_s=2.0, decay_tau_s=5.0)
VICON_HZ = 120.0


def wrap180(a):
    return (a + 90.0) % 180.0 - 90.0


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def nominal_yaw_deg(sensor: int) -> float:
    return float(((FRONT_IDX - sensor) * 45 % 360 + 360) % 360)


# --- segments ---------------------------------------------------------------------

def _columns(row):
    out = []
    for col in range(8):
        hits = []
        for r in range(2, 6):
            z = r * 8 + col
            st, mm = int(row[f'status_{z:02}']), int(row[f'distance_mm_{z:02}'])
            if st in (5, 9) and 300 <= mm <= 2500:
                hits.append(mm)
        if len(hits) < 2:
            continue
        hits.sort()
        if hits[-1] - hits[0] > 100:
            continue
        n = len(hits)
        out.append((col, (hits[n // 2] if n % 2 else (hits[n // 2] + hits[n // 2 - 1]) / 2) / 1000))
    return out


def segment(row, sensor_yaw_deg):
    """(dir_deg mod 180, span_m, dist_m, cols) or None, as wh_segment()."""
    cols = _columns(row)
    if len(cols) < 5:
        return None
    sp = np.array([(r + LENS_M, r * np.tan(COL[c])) for c, r in cols])
    best = None
    for i in range(len(sp)):
        for j in range(i + 1, len(sp)):
            d = sp[j] - sp[i]
            l = np.hypot(*d)
            if l < 0.05:
                continue
            n = np.array([-d[1], d[0]]) / l
            inl = np.abs((sp - sp[i]) @ n) < 0.03
            if best is None or inl.sum() > best.sum():
                best = inl
    if best is None or best.sum() < 5:
        return None
    sp = sp[best]
    m = sp.mean(0)
    q = sp - m
    ev, V = np.linalg.eigh(q.T @ q)
    u = V[:, 1]
    span = float(np.ptp(q @ u))
    if np.sqrt(max(ev[0], 0.0) / len(sp)) > 0.02 or span < 0.3:
        return None
    a_s = np.degrees(np.arctan2(u[1], u[0]))
    return (float((sensor_yaw_deg + a_s) % 180.0), span, float(m[0]), int(best.sum()))


def segments(tof_csv: Path, sensor_cal_deg):
    """[(px4_t_s, body_dir_deg, sensor, span_m, dist_m)], sorted by time."""
    out = []
    for row in csv.DictReader(open(tof_csv)):
        if not row.get('frame_reference_px4_us'):
            continue
        sid = int(row['sensor'])
        s = segment(row, nominal_yaw_deg(sid) + sensor_cal_deg[sid])
        if s is not None:
            out.append((int(row['frame_reference_px4_us']) / 1e6, s[0], sid, s[1], s[2]))
    out.sort()
    return out


# --- filter -----------------------------------------------------------------------

def seed_refs(dirs_deg, cfg=CFG):
    """Reference directions from the first hover's segment directions (psi frame)."""
    cl = []    # [sin2, cos2, n]
    for d in dirs_deg:
        dm = d % 180.0
        for c in cl:
            mu = (np.degrees(np.arctan2(c[0], c[1])) / 2.0) % 180.0
            if abs(wrap180(dm - mu)) < cfg['cluster_deg']:
                c[0] += np.sin(np.radians(2 * dm)); c[1] += np.cos(np.radians(2 * dm)); c[2] += 1
                break
        else:
            cl.append([np.sin(np.radians(2 * dm)), np.cos(np.radians(2 * dm)), 1])
    cl = [((np.degrees(np.arctan2(a, b)) / 2.0) % 180.0, n) for a, b, n in cl]
    cl.sort(key=lambda r: -r[1])
    top = cl[0][1] if cl else 0
    kept = []
    for mu, n in cl:
        if len(kept) < 4 and n >= max(cfg['min_ref_count'], cfg['min_ref_share'] * top) and \
                all(abs(wrap180(mu - k)) >= cfg['ref_sep_deg'] for k, _ in kept):
            kept.append((float(mu), n))
    return kept


def run_filter(segs, odom_t, odom_heading_deg, hover, land_t, cfg=CFG):
    """segs from segments(); odom heading in degrees (unwrapped, NED cw) at odom_t.
    Returns dict(T, C, R, M, refs): per post-hover segment time, correction (deg),
    rate (deg/s) and matched flag."""
    t_h0, t_h1 = hover
    oh = lambda t: np.interp(t, odom_t, odom_heading_deg)
    refs = seed_refs([d + oh(t) for t, d, *_ in segs if t_h0 + 0.5 <= t <= t_h1], cfg)
    ref = [m for m, _ in refs]
    corr, rate, tl, t_meas = 0.0, 0.0, t_h1, t_h1
    T, C, Rt, M = [], [], [], []
    for t, d, *_ in segs:
        if t <= t_h1 or t > land_t:
            continue
        matched = False
        if ref:
            if t - t_meas > cfg['stale_s']:
                rate *= np.exp(-(t - tl) / cfg['decay_tau_s'])
            corr += rate * (t - tl); tl = t
            dm = (d + oh(t) + corr) % 180.0
            innov = min((wrap180(r - dm) for r in ref), key=abs)
            if abs(innov) <= cfg['assoc_deg']:
                innov = float(np.clip(innov, -cfg['clip_deg'], cfg['clip_deg']))
                corr += cfg['k'] * innov
                rate = float(np.clip(rate + cfg['ki'] * innov, -cfg['rate_max_dps'], cfg['rate_max_dps']))
                t_meas = t
                matched = True
        T.append(t); C.append(corr); Rt.append(rate); M.append(matched)
    return dict(T=np.array(T), C=np.array(C), R=np.array(Rt), M=np.array(M), refs=refs)


# --- flight inputs (ported from the approach B replay, live_replay.py) -------------

def host_to_px4_clock(telemetry_csv: Path):
    """Host unix seconds -> PX4 boot seconds (lower envelope of the offset, 10 s bins)."""
    rows = list(csv.DictReader(open(telemetry_csv)))
    host = np.array([int(r['host_receive_ns']) for r in rows if r['px4_pos_boot_ms']]) / 1e9
    px4 = np.array([int(r['px4_pos_boot_ms']) for r in rows if r['px4_pos_boot_ms']]) / 1e3
    off = host - px4
    bins = np.floor((px4 - px4[0]) / 10)
    bx, by = [], []
    for b in np.unique(bins):
        m = bins == b
        k = np.argmin(off[m])
        bx.append(px4[m][k]); by.append(off[m][k])
    k, c = np.polyfit(bx, by, 1)
    return lambda h: (h - c) / (1 + k)


def load_phases(events_jsonl: Path, to_px4):
    ev = [json.loads(line) for line in open(events_jsonl)]
    ph = [e for e in ev if e.get('event') == 'phase']
    mission = collections.Counter(e['mission_id'] for e in ph).most_common(1)[0][0]
    return [(float(to_px4(e['host_unix_ns'] / 1e9)), e['phase'], int(e['corner'])) for e in ph
            if e['mission_id'] == mission]


def phase_window(phases, name, corner):
    for k, (t, n, c) in enumerate(phases):
        if n == name and c == corner:
            return t, (phases[k + 1][0] if k + 1 < len(phases) else t + 1e9)
    raise ValueError(f'no {name} {corner} phase')


def load_odometry_ulg(ulg: Path):
    """PX4 log: EKF2 local position with xy and heading resets removed (NED, heading cw)."""
    from pyulog import ULog
    lp = ULog(str(ulg), ['vehicle_local_position']).get_dataset('vehicle_local_position').data
    t = lp['timestamp'] / 1e6
    x, y = lp['x'].astype(float), lp['y'].astype(float)
    hd = np.unwrap(lp['heading'].astype(float))
    dx, dy, dh = np.zeros_like(x), np.zeros_like(y), np.zeros_like(hd)
    for i in np.flatnonzero(np.diff(lp['xy_reset_counter']) != 0) + 1:
        dx[i:] += lp['delta_xy[0]'][i]; dy[i:] += lp['delta_xy[1]'][i]
    for i in np.flatnonzero(np.diff(lp['heading_reset_counter']) != 0) + 1:
        dh[i:] += lp['delta_heading'][i]
    return t, np.c_[x - dx, y - dy, hd - dh]


def load_odometry_telemetry(telemetry_csv: Path, min_step_m=0.06, min_step_rad=0.035):
    """ESP telemetry (~75 Hz, PX4 clock). A reset is a position step EKF2's own velocity
    does not explain (|dp - v dt| > min_step_m), or a heading step > min_step_rad within 0.1 s."""
    rows = [r for r in csv.DictReader(open(telemetry_csv)) if r['px4_pos_boot_ms'] and r['q_w']]
    t = np.array([int(r['px4_pos_boot_ms']) for r in rows]) / 1e3
    o = np.argsort(t, kind='stable')
    rows = [rows[i] for i in o]
    t, iu = np.unique(t[o], return_index=True)
    rows = [rows[i] for i in iu]
    f = lambda k: np.array([float(r[k]) for r in rows])
    x, y, vx, vy = f('ned_x'), f('ned_y'), f('ned_vx'), f('ned_vy')
    w, qx, qy, qz = (f(k) for k in ('q_w', 'q_x', 'q_y', 'q_z'))
    hd = np.unwrap(np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    dt = np.diff(t)
    jump = np.c_[np.diff(x), np.diff(y)] - np.c_[(vx[:-1] + vx[1:]) / 2 * dt, (vy[:-1] + vy[1:]) / 2 * dt]
    reset_xy = np.hypot(*jump.T) > min_step_m
    reset_h = (dt < 0.1) & (np.abs(np.diff(hd)) > min_step_rad)
    dx, dy, dh = np.zeros_like(x), np.zeros_like(y), np.zeros_like(hd)
    for i in np.flatnonzero(reset_xy) + 1:
        dx[i:] += jump[i - 1, 0]; dy[i:] += jump[i - 1, 1]
    for i in np.flatnonzero(reset_h) + 1:
        dh[i:] += hd[i] - hd[i - 1]
    return t, np.c_[x - dx, y - dy, hd - dh]


def load_vicon(vicon_csv: Path, to_px4, static_xy, subject='safmc_drone1', static_r=0.4):
    """Vicon xy on the PX4 clock, timed by frame number; samples on the static object
    the label swaps onto are dropped."""
    vt, vxy, _ = load_vicon_pose(vicon_csv, to_px4, static_xy, subject, static_r)
    return vt, vxy


def load_vicon_pose(vicon_csv, to_px4, static_xy, subject='safmc_drone1', static_r=0.4):
    rows = [r for r in csv.DictReader(open(vicon_csv))
            if r['subject'] == subject and r['occluded'] == '0' and r['frame']]
    vf = np.array([int(r['frame']) for r in rows], float)
    vh = np.array([int(r['host_receive_ns']) for r in rows]) / 1e9
    ft = (vf - vf[0]) / VICON_HZ
    vt = to_px4(ft + np.percentile(vh - ft, 5))
    vxy = np.c_[[float(r['x_m']) for r in rows], [float(r['y_m']) for r in rows]]
    vt, iu = np.unique(vt, return_index=True)
    vxy = vxy[iu]
    ok = np.linalg.norm(vxy - np.asarray(static_xy), axis=1) > static_r
    yaw = np.array([float(r.get('yaw_deg') or 'nan') for r in rows])
    return vt[ok], vxy[ok], yaw[iu][ok]


def plot_measured_yaw(path, telemetry, vt, vicon_deg, hover, end, return_start):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    # The attitude timestamp and quaternion come from the same PX4 message.
    with telemetry.open() as f:
        rows = [r for r in csv.DictReader(f) if r['px4_att_boot_ms'] and r['q_w']]
    t, idx = np.unique([int(r['px4_att_boot_ms']) / 1000 for r in rows], return_index=True)
    w, x, y, z = np.array([[float(rows[i][k]) for k in ('q_w', 'q_x', 'q_y', 'q_z')]
                           for i in idx]).T
    # Vicon z is up, so clockwise PX4 yaw has the opposite sign.
    yaw = -np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    valid = (vt >= max(t[0], hover[0])) & (vt <= min(t[-1], end)) & np.isfinite(vicon_deg)
    vt, vy = vt[valid], np.radians(vicon_deg[valid])
    py = np.interp(vt, t, yaw)
    right = np.clip(np.searchsorted(t, vt), 1, len(t) - 1)
    paired = (t[right] - t[right - 1] <= 0.25) | (vt == t[right]) | (vt == t[right - 1])
    initial = (vt <= hover[1]) & paired
    if not np.any(initial):
        raise ValueError('No Vicon yaw samples in the first hover for frame alignment')
    offset = np.angle(np.mean(np.exp(1j * (vy[initial] - py[initial]))))
    error = np.abs(np.degrees(wrap(py + offset - vy)))
    flight = (t >= hover[0]) & (t <= end)
    fig, (ax, err) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout='constrained')
    ax.scatter(vt - hover[0], np.degrees(vy), s=4, color='#41889b', label='Vicon rigid body')
    ax.scatter(t[flight] - hover[0], np.degrees(wrap(yaw[flight] + offset)), s=3,
               color='#bd5427', label='PX4 attitude (aligned at first hover)')
    ax.set_ylabel('Yaw in Vicon frame (°)')
    # Keep isolated orientation flips visible while resolving ordinary yaw changes.
    from matplotlib.ticker import ScalarFormatter
    for axis in (ax, err):
        axis.set_yscale('symlog', linthresh=10)
        axis.yaxis.set_major_formatter(ScalarFormatter())
    ax.set_yticks([-180, -90, -30, -10, -5, 0, 5, 10, 30, 90, 180])
    err.set_yticks([0, 2, 5, 10, 30, 90, 180])
    ax.legend(loc='lower right')
    err.scatter(vt[paired] - hover[0], error[paired], s=4, color='#384f70')
    err.set_ylabel('Absolute yaw difference (°)')
    err.set_xlabel('Seconds since first hover')
    for axis in (ax, err):
        axis.axvspan(return_start - hover[0], end - hover[0], color='gray', alpha=0.10)
        axis.grid(alpha=.2)
    ax.set_title('Measured yaw through landing · shading begins on the return leg')
    fig.savefig(path, dpi=140)
    plt.close(fig)


def heading_truth(phases, odom_t, odom, vt, vxy):
    """Truth heading (rad, NED) as a function of time: odometry heading + per-leg track
    rotation (Vicon vs odometry), interpolated between leg midpoints."""
    def pose_at(tq):
        return np.c_[np.interp(tq, odom_t, odom[:, 0]), np.interp(tq, odom_t, odom[:, 1]),
                     np.interp(tq, odom_t, odom[:, 2])]
    to_enu = lambda p: np.c_[p[:, 1], p[:, 0]]
    dw = [phase_window(phases, 'DWELL', c) for c in range(5)]
    oxy = lambda tq: to_enu(pose_at(tq)[:, :2])
    vic = lambda tq: np.c_[np.interp(tq, vt, vxy[:, 0]), np.interp(tq, vt, vxy[:, 1])]
    mean_in = lambda fn, a, b: fn(np.linspace(a + 0.5, b, 50)).mean(0)
    h0o, h0v = mean_in(oxy, *dw[0]), mean_in(vic, *dw[0])
    c1o, c1v = mean_in(oxy, *dw[1]), mean_in(vic, *dw[1])
    ang = math.atan2(*(c1o - h0o)[::-1]) - math.atan2(*(c1v - h0v)[::-1])
    R = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    tru = lambda tq: (vic(tq) - h0v) @ R.T + h0o
    co = [mean_in(oxy, *d) for d in dw]
    cv = [mean_in(tru, *d) for d in dw]
    delta, mid = [], []
    for k in range(4):
        do, dv = co[k + 1] - co[k], cv[k + 1] - cv[k]
        delta.append(-float(wrap(math.atan2(dv[1], dv[0]) - math.atan2(do[1], do[0]))))
        mid.append(0.5 * (dw[k][1] + dw[k + 1][0]))
    return lambda tq: pose_at(tq)[:, 2] + np.interp(tq, mid, delta)


# --- C replay parity (components/localisation/tests/wall_heading_replay.c) ----------

def export_whin(path: Path, tof_csv: Path, odom_t, odom_heading_deg, hover, land_t):
    """Every ToF frame for the C replay: "WHIN", n, hover0, hover1, land, then per frame
    (sorted by time) t_s (f64), psi_deg (f32, odometry heading at t), sensor (u8), 3 pad,
    dist int16[64], status u8[64]."""
    import struct
    frames = []
    for row in csv.DictReader(open(tof_csv)):
        if not row.get('frame_reference_px4_us'):
            continue
        t = int(row['frame_reference_px4_us']) / 1e6
        dist = [int(row[f'distance_mm_{z:02}']) for z in range(64)]
        st = [int(row[f'status_{z:02}']) for z in range(64)]
        frames.append((t, int(row['sensor']), dist, st))
    frames.sort(key=lambda f: (f[0], f[1]))
    with open(path, 'wb') as f:
        f.write(b'WHIN' + struct.pack('<I3f', len(frames), hover[0], hover[1], land_t))
        for t, sid, dist, st in frames:
            psi = float(np.interp(t, odom_t, odom_heading_deg))
            f.write(struct.pack('<dfB3x', t, psi, sid))
            f.write(struct.pack('<64h', *[max(-32768, min(32767, d)) for d in dist]))
            f.write(struct.pack('<64B', *[max(0, min(255, v)) for v in st]))


def check_c(tool: Path, whin: Path, r, tol_deg=0.05):
    """Run the C replay on the export; compare its correction trace and references with r."""
    import subprocess
    if not Path(tool).is_file():
        print(f'PARITY FAIL: no tool {tool}')
        return False
    p = subprocess.run([str(tool), str(whin)], capture_output=True, text=True)
    if p.returncode:
        print(f'PARITY FAIL: tool exit {p.returncode}: {p.stderr.strip()[-200:]}')
        return False
    rows = list(csv.DictReader(p.stdout.splitlines()))
    nref = int(p.stderr.split('refs ')[1].split()[0].rstrip(':')) if 'refs ' in p.stderr else -1
    ok = nref == len(r['refs']) and len(rows) == len(r['T'])
    d = float('inf')
    if ok:
        tc = np.array([float(x['t']) for x in rows]); cc = np.array([float(x['corr_deg']) for x in rows])
        ok = bool(np.abs(tc - r['T']).max() < 1e-4)
        d = float(np.abs(cc - r['C']).max())
        ok = ok and d < tol_deg
    print(f"PARITY {'OK' if ok else 'FAIL'}: refs C {nref} / py {len(r['refs'])}, rows C {len(rows)} / py "
          f"{len(r['T'])}, max |corr C - py| {d:.4f} deg")
    return ok


# --- CLI ----------------------------------------------------------------------------

def load_flight(exp: Path, ulg: Path | None):
    to_px4 = host_to_px4_clock(exp / 'telemetry.csv')
    phases = load_phases(exp / 'events.jsonl', to_px4)
    odom_t, odom = load_odometry_ulg(ulg) if ulg else load_odometry_telemetry(exp / 'telemetry.csv')
    return to_px4, phases, odom_t, odom


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('experiment', type=Path, help='results/experiments/<run> (telemetry.csv, tof.csv, events.jsonl)')
    ap.add_argument('--ulg', type=Path, help='PX4 log of the flight (else odometry from telemetry)')
    ap.add_argument('--vicon', type=Path, help='vicon.csv of the flight (scores the heading)')
    ap.add_argument('--static-object', type=float, nargs=2, default=(-1.73, 5.03), metavar=('X', 'Y'),
                    help='Vicon position the label swaps onto (Dec 15: -1.73 5.03; Dec 10: -1.05 5.06)')
    ap.add_argument('--out', type=Path, help='default <experiment>/wall_heading')
    ap.add_argument('--export', type=Path, help='write the C replay input (WHIN) here')
    ap.add_argument('--check-c', type=Path, metavar='TOOL',
                    help='run the C replay (wall_heading_replay) on --export and compare')
    a = ap.parse_args(argv)
    if a.check_c and not a.export:
        ap.error('--check-c needs --export')
    out = a.out or a.experiment / 'wall_heading'
    out.mkdir(parents=True, exist_ok=True)
    to_px4, phases, odom_t, odom = load_flight(a.experiment, a.ulg)
    hover = phase_window(phases, 'DWELL', 0)
    land, _ = phase_window(phases, 'LAND', 4)
    segs = segments(a.experiment / 'tof.csv', SENSOR_CAL_DEG)
    r = run_filter(segs, odom_t, np.degrees(odom[:, 2]), hover, land)
    with (out / 'wall_heading.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'corr_deg', 'rate_dps', 'matched'])
        w.writerows(zip(np.round(r['T'], 6), np.round(r['C'], 6), np.round(r['R'], 7), r['M'].astype(int)))
    print(f"references {[(round(m, 1), n) for m, n in r['refs']]}; segments {len(segs)}, "
          f"after the hover {len(r['T'])}, matched {int(r['M'].sum())}")
    if a.export:
        export_whin(a.export, a.experiment / 'tof.csv', odom_t, np.degrees(odom[:, 2]), hover, land)
        if a.check_c and not check_c(a.check_c, a.export, r):
            return 1
    if not a.vicon:
        return 0
    vt, vxy, vyaw = load_vicon_pose(a.vicon, to_px4, a.static_object)
    truth = heading_truth(phases, odom_t, odom, vt, vxy)
    oh = np.interp(r['T'], odom_t, odom[:, 2])
    herr = np.degrees(wrap(oh + np.radians(r['C']) - truth(r['T'])))
    oerr = np.degrees(wrap(oh - truth(r['T'])))
    s = dict(max_heading_deg=float(np.abs(herr).max()), rms_heading_deg=float(np.sqrt((herr ** 2).mean())),
             odometry=dict(max_heading_deg=float(np.abs(oerr).max()), rms_heading_deg=float(np.sqrt((oerr ** 2).mean()))),
             references=[[m, n] for m, n in r['refs']], matched=int(r['M'].sum()))
    (out / 'summary.json').write_text(json.dumps(s, indent=2))
    print(f"leg track-direction error vs Vicon:\n"
          f"  as flown (this flight's EKF2 heading, 'odometry'): max {s['odometry']['max_heading_deg']:.2f} "
          f"rms {s['odometry']['rms_heading_deg']:.2f} deg   <- flight B is scored on this\n"
          f"  replay (wall correction added to that heading):    max {s['max_heading_deg']:.2f} "
          f"rms {s['rms_heading_deg']:.2f} deg   <- flights without onboard correction (A, old runs)")
    _, touchdown = phase_window(phases, 'LAND', 4)
    return_start, _ = phase_window(phases, 'LEG', 4)
    plot_measured_yaw(out / 'wall_heading.png', a.experiment / 'telemetry.csv',
                      vt, vyaw, hover, touchdown, return_start)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
