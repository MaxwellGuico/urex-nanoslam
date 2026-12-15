#!/usr/bin/env python3
"""Same ToF data, two pose sources: PX4 (EKF2) map vs Vicon map.

Builds the occupancy map of one experiment run three times from the same ToF
frames, changing only the pose each frame is placed with:

  1. PX4      EKF2 position + EKF2 heading (what the drone believes)
  2. hybrid   EKF2 position + Vicon heading (removes heading drift only)
  3. Vicon    Vicon position + Vicon heading (ground truth)

Scan extraction copies components/nanoslam/scan.c: centre rows 2-5, a column
is a hit when >= 2 rows read 300-2500 mm within 100 mm of each other (median),
a no-target beam when >= 2 rows see nothing within 2.5 m; axial distance model
(range, range*tan(angle)); lens 37 mm from the centre. Free space is rule D.
Frames are grouped into 0.4 s scans like the onboard SLAM.

Frame for all plots: the room map frame of maps/viconroom_measured.json
(x forward from the start box, y right), so the tape-measured walls can be
drawn on top. PX4 is rotated by its takeoff heading; Vicon by the drone's nose
direction at takeoff. The Vicon object's yaw offset to the nose is estimated
from leg 1, which is flown straight ahead along the nose.

    python3 laptop/mapping/px4_vs_vicon_map.py results/experiments/<run> results/vicon/<log>
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_occupancy_grid  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
SIDE = 8
MIN_MM, MAX_MM, SPREAD_MM, MIN_ROWS = 300, 2500, 100, 2
LENS_M = 0.037
FRONT_IDX = 1
SCAN_S = 0.4
VICON_SUBJECT = 'safmc_drone1'
PHASES = {'TAKEOFF': 4, 'LAND': 7}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def sensor_yaw_cw(i):
    return math.radians(((FRONT_IDX - i) * 45 % 360 + 360) % 360)


COL_ANGLE = [math.pi / 8 - math.pi / 64 - c * math.pi / 32 for c in range(SIDE)]  # col 0 most clockwise


def column_beams(row):
    """[(col, range_m, is_hit)] for one sensor frame, as scan.c."""
    out = []
    for col in range(SIDE):
        hits, beyond = [], 0
        for r in range(SIDE // 4, 3 * SIDE // 4):
            z = r * SIDE + col
            st, mm = int(row[f'status_{z:02}']), int(row[f'distance_mm_{z:02}'])
            if st in (5, 9) and MIN_MM <= mm <= MAX_MM:
                hits.append(mm)
            elif st == 255 or (st in (5, 9) and mm > MAX_MM):
                beyond += 1
        if not hits:
            if beyond >= MIN_ROWS:
                out.append((col, MAX_MM / 1000, False))
            continue
        hits.sort()
        if len(hits) < MIN_ROWS or hits[-1] - hits[0] > SPREAD_MM:
            continue
        n = len(hits)
        med = hits[n // 2] if n % 2 else (hits[n // 2] + hits[n // 2 - 1]) // 2
        out.append((col, med / 1000, True))
    return out


def body_beam(sensor, col, rng):
    """Beam origin and end in body (forward, right), metres."""
    d = sensor_yaw_cw(sensor)
    fx, fy = rng + LENS_M, rng * math.tan(COL_ANGLE[col])
    end = (fx * math.cos(d) - fy * math.sin(d), fx * math.sin(d) + fy * math.cos(d))
    return (LENS_M * math.cos(d), LENS_M * math.sin(d)), end


def place(body_xy, pose):
    """Body (fwd, right) -> room (x fwd, y right); pose = (x, y, heading cw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * body_xy[0] - s * body_xy[1], pose[1] + s * body_xy[0] + c * body_xy[1])


def load(run, vicon_dir):
    ev = [json.loads(l) for l in open(run / 'events.jsonl')]
    phases = [(e['host_unix_ns'] / 1e9, e['phase'], e['corner']) for e in ev if e['event'] == 'phase']
    tel = list(csv.DictReader(open(run / 'telemetry.csv')))
    tel = [r for r in tel if r['px4_pos_boot_ms'] and r['q_w']]
    t_px4 = np.array([int(r['px4_pos_boot_ms']) / 1e3 for r in tel])
    t_host = np.array([int(r['host_receive_ns']) / 1e9 for r in tel])
    order = np.argsort(t_px4)
    t_px4, t_host = t_px4[order], t_host[order]
    tel = [tel[i] for i in order]
    north, east = (np.array([float(r[k]) for r in tel]) for k in ('ned_x', 'ned_y'))
    down = np.array([float(r['ned_z']) for r in tel])
    q = np.array([[float(r[k]) for k in ('q_w', 'q_x', 'q_y', 'q_z')] for r in tel])
    w, x, y, z = q.T
    heading = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    host_minus_px4 = np.percentile(t_host - t_px4, 2)   # lowest-latency packets
    px4 = dict(t=t_px4, n=north, e=east, d=down, h=heading)

    vic = [r for r in csv.DictReader(open(vicon_dir / 'vicon.csv'))
           if r['subject'] == VICON_SUBJECT and r['occluded'] == '0']
    vt = np.array([int(r['host_receive_ns']) / 1e9 for r in vic])
    vx, vy, vz = (np.array([float(r[k]) for r in vic]) for k in ('x_m', 'y_m', 'z_m'))
    vyaw = np.unwrap(np.radians([float(r['yaw_deg']) for r in vic]))
    # drop marker-swap jumps: > 0.15 m between consecutive 120 Hz samples
    jump = np.r_[False, (np.hypot(np.diff(vx), np.diff(vy)) > 0.15) | (np.abs(np.diff(vyaw)) > np.radians(20))]
    jump |= np.r_[jump[1:], False]
    keep = ~jump
    # a marker swap can flip the yaw for a few frames; keep only yaw near its 1 s median
    from numpy.lib.stride_tricks import sliding_window_view
    med = np.median(sliding_window_view(np.pad(vyaw, 60, mode='edge'), 121), axis=1)
    keep &= np.abs(vyaw - med) < np.radians(15)
    vicon = dict(t=vt[keep], x=vx[keep], y=vy[keep], z=vz[keep], yaw=vyaw[keep])

    tof = list(csv.DictReader(open(run / 'tof.csv')))
    return phases, px4, host_minus_px4, vicon, tof


def interp(t, ts, v):
    return np.interp(t, ts, v, left=np.nan, right=np.nan)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path)
    ap.add_argument('vicon', type=Path, help='results/vicon/<log> folder with vicon.csv')
    ap.add_argument('--room', type=Path, default=ROOT / 'maps' / 'viconroom_measured.json')
    ap.add_argument('--start', default='start_box_1p5m', help='start box key in the room map')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--scale', type=float, default=0.90, help='flow scale to simulate on the PX4 positions')
    ap.add_argument('--out', type=Path, help='output folder (default RUN/px4_vs_vicon)')
    a = ap.parse_args(argv)
    out = a.out or a.run / 'px4_vs_vicon'
    out.mkdir(parents=True, exist_ok=True)

    phases, px4, offset, vicon, tof = load(a.run, a.vicon)
    t_takeoff = next(t for t, p, _ in phases if p == 'TAKEOFF')
    t_land = next(t for t, p, _ in phases if p == 'LAND')
    legs = [(t, c) for t, p, c in phases if p == 'LEG']
    leg1 = (legs[0][0], next(t for t, p, c in phases if p == 'DWELL' and c == 1))

    # --- takeoff reference poses -------------------------------------------------
    t0_px4 = t_takeoff - offset
    n0, e0, h0 = (float(interp(t0_px4, px4['t'], px4[k])) for k in ('n', 'e', 'h'))
    pre = (vicon['t'] > t_takeoff - 2) & (vicon['t'] < t_takeoff)
    vx0, vy0 = np.median(vicon['x'][pre]), np.median(vicon['y'][pre])
    # Vicon object yaw -> nose: on leg 1 the drone flies straight along its nose
    m = (vicon['t'] > leg1[0] + 1) & (vicon['t'] < leg1[1] - 1)
    ts = vicon['t'][m]
    tr = np.arctan2(np.gradient(vicon['y'][m], ts), np.gradient(vicon['x'][m], ts))
    sp = np.hypot(np.gradient(vicon['x'][m], ts), np.gradient(vicon['y'][m], ts))
    good = sp > 0.15
    yaw_off = float(np.angle(np.mean(np.exp(1j * (tr[good] - vicon['yaw'][m][good])))))
    nose0 = float(np.angle(np.mean(np.exp(1j * (vicon['yaw'][pre] + yaw_off)))))
    room = json.load(open(a.room))
    sb = room[a.start]
    sx, sy = sb['x'], sb['y']

    def px4_pose(t_host):
        tp = t_host - offset
        n, e, h = (interp(tp, px4['t'], px4[k]) for k in ('n', 'e', 'h'))
        dn, de = n - n0, e - e0
        return np.c_[sx + np.cos(h0) * dn + np.sin(h0) * de, sy - np.sin(h0) * dn + np.cos(h0) * de, wrap(h - h0)]

    def vicon_pose(t_host):
        x, y, yaw = (interp(t_host, vicon['t'], vicon[k]) for k in ('x', 'y', 'yaw'))
        idx = np.clip(np.searchsorted(vicon['t'], t_host), 1, len(vicon['t']) - 1)
        gap = np.minimum(np.abs(vicon['t'][idx] - t_host), np.abs(vicon['t'][idx - 1] - t_host))
        dx, dy = x - vx0, y - vy0
        c, s = math.cos(nose0), math.sin(nose0)
        fwd, left = c * dx + s * dy, -s * dx + c * dy
        p = np.c_[sx + fwd, sy - left, wrap(-(yaw + yaw_off - nose0))]
        p[gap > 0.03] = np.nan
        return p

    # --- ToF frames in the flight window (above 0.25 m) -------------------------
    frame_t = np.array([(int(r['frame_reference_px4_us']) / 1e6) + offset for r in tof])
    P, V = px4_pose(frame_t), vicon_pose(frame_t)
    hgt = -(interp(frame_t - offset, px4['t'], px4['d']) - float(interp(t0_px4, px4['t'], px4['d'])))
    use = (frame_t > t_takeoff) & (frame_t < t_land) & (hgt > 0.25) & np.isfinite(P).all(1) & np.isfinite(V).all(1)
    S = P.copy()
    S[:, 0], S[:, 1] = sx + a.scale * (P[:, 0] - sx), sy + a.scale * (P[:, 1] - sy)
    H = S.copy()
    H[:, 2] = V[:, 2]
    sources = {'PX4 as flown (scale 1.0)': P, f'PX4 x {a.scale:.2f} (new SENS_FLOW_SCALE)': S,
               f'PX4 x {a.scale:.2f} + Vicon heading': H, 'Vicon (truth)': V}
    print(f'{use.sum()} of {len(tof)} ToF frames in flight; clock offset host-PX4 {offset:.3f} s; '
          f'Vicon yaw->nose offset {math.degrees(yaw_off):+.1f} deg')

    scan_of = np.floor((frame_t - t_takeoff) / SCAN_S).astype(int)
    walls = [(np.array(s['p0']), np.array(s['p1'])) for s in room['segments']]

    from scipy.ndimage import distance_transform_edt
    res_f = 0.02
    allw = np.vstack([np.vstack(w) for w in walls])
    f0 = allw.min(0) - 3
    shape = np.ceil((allw.max(0) + 3 - f0) / res_f).astype(int)
    wall_img = np.ones(shape[::-1], bool)
    for p0, p1 in walls:
        for u in np.linspace(0, 1, int(np.hypot(*(p1 - p0)) / res_f * 2) + 2):
            c = ((p0 + u * (p1 - p0) - f0) / res_f).astype(int)
            wall_img[c[1], c[0]] = False
    field = distance_transform_edt(wall_img) * res_f

    def field_at(pts):
        c = np.clip(((pts - f0) / res_f).astype(int), 0, np.array(shape) - 1)
        return field[c[:, 1], c[:, 0]]

    def best_fit(pts):
        """Rotation about the room centre + shift that puts the points on the tape walls
        (truncated mean distance). The start box heading is only known to a few degrees."""
        rng = np.random.default_rng(0)
        sub = pts[rng.choice(len(pts), min(4000, len(pts)), replace=False)]
        ctr = allw.mean(0)
        best = (np.inf, 0, 0, 0)
        for span, step, tspan, tstep, center in ((12, 0.5, 0.6, 0.1, (0, 0, 0)), (1, 0.1, 0.12, 0.02, None)):
            r0, x0, y0 = center if center else best[1:]
            for r in np.arange(r0 - span, r0 + span + 1e-9, step):
                c, s_ = math.cos(math.radians(r)), math.sin(math.radians(r))
                q = (sub - ctr) @ np.array([[c, s_], [-s_, c]]) + ctr
                for tx in np.arange(x0 - tspan, x0 + tspan + 1e-9, tstep):
                    for ty in np.arange(y0 - tspan, y0 + tspan + 1e-9, tstep):
                        cost = np.minimum(field_at(q + [tx, ty]), 0.3).mean()
                        if cost < best[0]:
                            best = (cost, r, tx, ty)
        _, r, tx, ty = best
        c, s_ = math.cos(math.radians(r)), math.sin(math.radians(r))
        return lambda p: (p - ctr) @ np.array([[c, s_], [-s_, c]]) + ctr + [tx, ty], r, (tx, ty)

    def wall_dist(pts):
        best = np.full(len(pts), np.inf)
        for p0, p1 in walls:
            d = p1 - p0
            u = np.clip(((pts - p0) @ d) / (d @ d), 0, 1)
            best = np.minimum(best, np.hypot(*(pts - (p0 + u[:, None] * d)).T))
        return best

    results = {}
    for name, poses in sources.items():
        hits, hit_o, hid, clr, clr_o, cid = [], [], [], [], [], []
        for i in np.flatnonzero(use):
            row, pose = tof[i], poses[i]
            for col, rng, is_hit in column_beams(row):
                o, e = body_beam(int(row['sensor']), col, rng)
                o, e = place(o, pose), place(e, pose)
                # map plotted in (x fwd, y left) so rasterize sees a right-handed frame
                (hits if is_hit else clr).append((e[0], -e[1]))
                (hit_o if is_hit else clr_o).append((o[0], -o[1]))
                (hid if is_hit else cid).append(scan_of[i])
        ids = np.unique(np.r_[hid, cid]).astype(int)
        remap = {s: k for k, s in enumerate(ids)}
        zero = np.zeros((len(ids), 3))
        lo, obs, origin = make_occupancy_grid.rasterize(
            np.array(hits), np.array(hit_o), np.array([remap[s] for s in hid]), zero, a.resolution,
            clear_points=np.array(clr), clear_origins=np.array(clr_o),
            clear_scan_ids=np.array([remap[s] for s in cid]))
        hp = np.array(hits) * [1, -1]
        fit, rot, shift = best_fit(hp)
        wd = field_at(fit(hp))
        near = wd < 0.5          # points on the room walls (not furniture / people)
        results[name] = dict(lo=lo, obs=obs, origin=origin, poses=poses[use], hits=hp,
                             wd=wd, near=near, rot=rot, shift=shift)
        print(f'{name:40s} fit {rot:+5.1f} deg ({shift[0]:+.2f}, {shift[1]:+.2f}) m; wall points '
              f'{near.mean()*100:3.0f}%; distance to tape wall median {np.median(wd[near])*100:4.1f} cm, '
              f'90% {np.percentile(wd[near], 90)*100:4.1f} cm')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    # --- figure 1: three maps ----------------------------------------------------
    fig, axes = plt.subplots(1, 4, figsize=(24, 7.6), sharex=True, sharey=True)
    for ax, (name, r) in zip(axes, results.items()):
        p = 1 / (1 + np.exp(-r['lo']))
        img = np.full(r['lo'].shape, 205, np.uint8)
        img[r['obs'] & (p < .196)] = 254
        img[r['obs'] & (p > .65)] = 0
        h, w = img.shape
        o = r['origin']
        # stored as (x, left); draw as x right-wards, "right" downwards = same picture as y right
        ax.imshow(img, origin='lower', cmap='gray', vmin=0, vmax=255,
                  extent=[o[0], o[0] + w * a.resolution, -o[1], -(o[1] + h * a.resolution)])
        c, s_ = math.cos(math.radians(-r['rot'])), math.sin(math.radians(-r['rot']))
        ctr = allw.mean(0)
        for p0, p1 in walls:   # walls moved onto this map (inverse of the best fit)
            q = (np.vstack([p0, p1]) - r['shift'] - ctr) @ np.array([[c, s_], [-s_, c]]) + ctr
            ax.plot(q[:, 0], q[:, 1], color='#e06666', lw=1.2, alpha=.8)
        ax.plot(r['poses'][:, 0], r['poses'][:, 1], color='#4a7fc1', lw=1)
        ax.plot(r['poses'][0, 0], r['poses'][0, 1], 's', color='#5aa469', ms=6)
        counts = {k: int(np.count_nonzero(img == v)) for k, v in (('free', 254), ('wall', 0), ('unknown', 205))}
        ax.set_title(f"{name}\nwall points {r['near'].mean()*100:.0f}%, distance to wall median {np.median(r['wd'][r['near']])*100:.1f} cm, "
                     f"90% {np.percentile(r['wd'][r['near']], 90)*100:.1f} cm\n"
                     f"free {counts['free']}  wall {counts['wall']}  unknown {counts['unknown']}", fontsize=10)
        ax.set_xlabel('forward from start box (m)')
        ax.set_aspect('equal')
        ax.set_facecolor((205 / 255,) * 3)
    axes[0].set_ylabel('right (m)')
    lo_y, hi_y = sorted(axes[0].get_ylim())
    axes[0].set_ylim(hi_y, lo_y)   # right points down: a true top view with forward to the right
    fig.suptitle(f'{a.run.name}: same ToF frames, four pose sources (red = tape-measured walls, best-fit onto each map; rule D)')
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(out / 'maps.png', dpi=100)
    plt.close(fig)

    # --- figure 2: pose difference over time --------------------------------------
    tt = frame_t[use] - t_takeoff
    Pu, Vu, Su = P[use], V[use], S[use]
    pos_err = np.hypot(*(Pu[:, :2] - Vu[:, :2]).T)
    pos_err_s = np.hypot(*(Su[:, :2] - Vu[:, :2]).T)
    hdg_err = np.degrees(wrap(Pu[:, 2] - Vu[:, 2]))
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    ax[0].plot(tt, pos_err, color='#4a7fc1', lw=1, label='as flown (scale 1.0)')
    ax[0].plot(tt, pos_err_s, color='#5aa469', lw=1, label=f'positions x {a.scale:.2f}')
    ax[0].legend(fontsize=8, loc='upper left')
    ax[0].set_ylabel('position, PX4 - Vicon (m)')
    ax[0].set_title('How far PX4 believes it is from where Vicon sees it')
    ax[1].plot(tt, hdg_err, color='#d9822b', lw=1)
    ax[1].set_ylabel('heading, PX4 - Vicon (deg)')
    ax[1].set_xlabel('time since takeoff (s)')
    for t, c in legs:
        for axx in ax:
            axx.axvline(t - t_takeoff, color='#bbbbbb', lw=.8)
        ax[0].annotate(f'leg {c}', (t - t_takeoff, pos_err.max()), fontsize=8, va='top', ha='left', color='#777')
    for axx in ax:
        axx.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'pose_error.png', dpi=110)
    plt.close(fig)
    print(f'with x {a.scale:.2f}: end {pos_err_s[-1]:.2f} m, max {pos_err_s.max():.2f} m')
    print(f'end of flight: position error {pos_err[-1]:.2f} m, heading error {hdg_err[-1]:+.1f} deg; '
          f'max {pos_err.max():.2f} m / {np.abs(hdg_err).max():.1f} deg')
    print('wrote', out / 'maps.png', 'and', out / 'pose_error.png')


if __name__ == '__main__':
    main()
