"""Three-drone map merge in the SAFMC simulator (github.com/akash6001/SAFMC_personal).

Every simulated drone records a keyframe like slam_bridge.c (pose + five ToF
ring frames over ~400 ms, depth along each sensor's axis in mm), broadcasts it
over the simulator's ESP-NOW model (~730 B, so 3 packets) and runs the C merge
(components/teammerge) on its own keyframes plus whatever it receives. Each
drone runs three merges side by side, which do not affect how it flies:
start poses only, online filter, smoothed.

    python sim/teammerge_sim.py --sim /path/to/SAFMC_personal --seeds 0-9 \
        --set loc.method=odom

ToF errors default to values measured on drone 8 (--tof measured, see
TOF_PROFILES); --tof sim uses the simulator's own defaults. --set wins over both.

Reported per run, averaged over the three drones' merged maps (true positions
come from the simulator):
  kf_err_team_m  mean position error of teammates' keyframes as placed
  kf_err_own_m   same for the drone's own keyframes (its own drift)
  kf_rel_team_m  drone-to-drone error: a teammate keyframe's position
                 relative to this drone's nearest keyframe, against the
                 truth (what the merge can fix; own drift cancels)
  wall10_pct     share of map points within 10 cm of a real wall or pillar
                 (of points within 50 cm, so hits on drones/floor are ignored)
  wall_med_cm    median distance of those points to the real surface
  chip_ms_pose   predicted ESP32-S3 merge time per own keyframe (ICP only)
"""
from __future__ import annotations

import argparse
import csv
import math
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tm  # noqa: E402

BASE = ['swarm.n_drones=3', 'strategy.n_explorers=3', 'tasks.n_reporters=0', 'swarm.group2_frac=0']
VARIANTS = (('start', dict(match=False)), ('filter', dict(smooth=False)), ('merged', dict()))
KF_INTERVAL_S = 1.5        # CONFIG_NANOSLAM_RECORD_INTERVAL_MS
KF_BYTES = 730             # scan_t 704 B + pose, time, ids
FRAMES = 5
MIN_MM, MAX_MM, NO_TARGET = 300, 2500, -2

# ToF error models. 'measured' (default) comes from drone 8's own sensors:
#   range noise and bias: bench captures, flat board at 0.5 / 1.0 / 1.5 m,
#     all 8 sensors, 30 frames each (drone8_flight_dataset_20261211/common/
#     tof_bench_calibration/20261210-125921). Frame-to-frame std of the centre
#     zones 3.1 / 6.1 / 9.4 mm -> 0.0063 * d; reads 9 / 14 / 15 mm long -> +12 mm.
#   outliers: one-frame spikes > 0.3 m in flights 18, 21, 39, 40: 0.02-0.28 %.
#   Not measured, so left at the simulator's values: missed readings with
#   range and angle, and the grazing-angle footprint (bias and spread).
# 'sim' is the simulator's own default (range std 0.008 + 0.012 d, 1 % outliers).
TOF_PROFILES = {
    'measured': dict(sets=['tof.noise_a=0', 'tof.noise_b=0.0063', 'tof.outlier_p=0.001'], bias_m=0.012),
    'sim': dict(sets=[], bias_m=0.0),
}


def to_ned(p):
    """simulator (x, y, yaw ccw) -> NED (north = y, east = x, yaw cw from north)"""
    return np.array([p[1], p[0], math.atan2(math.sin(math.pi / 2 - p[2]), math.cos(math.pi / 2 - p[2]))],
                    np.float32)


class Recorder:
    """Keyframes of one drone, built from its ToF snapshots as slam_bridge.c does"""

    def __init__(self, i, col_ang, G, bias_m=0.0):
        self.i, self.G, self.bias_m = i, G, bias_m
        self.cos_col = np.cos(col_ang)
        self.next_t = KF_INTERVAL_S
        self.cur = None
        self.k = 0

    def on_tof(self, t, med, odom, alt, est, truth):
        if self.cur is None:
            if t < self.next_t or alt < 0.30:
                return None
            self.cur = dict(t=t, est=np.array(est), odom=np.array(odom), truth=np.array(truth), d=[], f=[])
        c = self.cur
        rel = self.G.between(c['odom'], np.asarray(odom))
        disp = self.G.rotate(rel[:2][None], c['est'][2])[0]
        c['f'].append((disp[1], disp[0], -rel[2]))             # NED deltas
        r = (med.reshape(8, 8) + self.bias_m) * self.cos_col[None, :] * 1000.0   # depth along the sensor axis
        mm = np.where(np.isnan(r), NO_TARGET, np.round(np.nan_to_num(r)))
        mm = np.where((mm != NO_TARGET) & (mm > MAX_MM), NO_TARGET, mm)
        mm = np.where((mm != NO_TARGET) & (mm < MIN_MM), -1, mm)
        c['d'].append(mm.astype(np.int16))
        if len(c['d']) < FRAMES:
            return None
        self.cur, self.next_t = None, c['t'] + KF_INTERVAL_S
        kf = dict(drone=self.i, k=self.k, t=c['t'], pose=to_ned(c['est']), truth=to_ned(c['truth']),
                  dists=np.stack(c['d']), frames=np.array(c['f'], np.float32))
        self.k += 1
        return kf


def surface_dist(P_ned, arena, G):
    P = np.column_stack([P_ned[:, 1], P_ned[:, 0]])
    d = np.full(len(P), np.inf)
    for s in range(0, len(P), 2000):
        q = P[s:s + 2000]
        if len(arena.tof_segs):
            d[s:s + 2000] = G.point_segment_dist(q, arena.tof_segs).min(axis=1)
        if len(arena.pillar_circles):
            c = arena.pillar_circles
            dc = np.abs(np.linalg.norm(q[:, None, :] - c[None, :, :2], axis=2) - c[None, :, 2]).min(axis=1)
            d[s:s + 2000] = np.minimum(d[s:s + 2000], dc)
    return d


def run_seed(job):
    sim_path, sets, seed, direct, profile = job
    prof = TOF_PROFILES[profile]
    sys.path.insert(0, sim_path)
    from safmc_sim import geometry as G
    from safmc_sim.config import make_config
    from safmc_sim.sim import Simulation

    cfg = make_config(sets=BASE + prof['sets'] + sets + [f'seed={seed}', f'arena_seed={seed}'])
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        sim = Simulation(cfg)
    L = tm.load()
    N = sim.N
    col = -math.radians(cfg.tof.fov_deg) / 2 + math.radians(cfg.tof.fov_deg) / 8 * (np.arange(8) + 0.5)
    L.tmx_geometry(np.array([-math.radians(45 * k) for k in range(8)], np.float32), float(cfg.tof.ring_radius), 8)
    merges = [{v: tm.Merge(L, i, **o) for v, o in VARIANTS} for i in range(N)]
    truth = [dict() for _ in range(N)]   # receiver -> {(drone, index in receiver's store): truth}
    count = [[0] * N for _ in range(N)]
    recs = [Recorder(i, col, G, prof['bias_m']) for i in range(N)]

    def deliver(i, kf):
        for m in merges[i].values():
            m.add(kf['drone'], kf['pose'], kf['dists'], kf['frames'], kf['t'])
        truth[i][(kf['drone'], count[i][kf['drone']])] = kf['truth']
        count[i][kf['drone']] += 1

    for ag in sim.agents:
        def hooked_tof(t, row, med, odom, alt, ag=ag, orig=ag.on_tof):
            orig(t, row, med, odom, alt)
            i = ag.i
            kf = recs[i].on_tof(t, med, odom, alt, ag.est, (sim.swarm.p[i, 0], sim.swarm.p[i, 1], sim.swarm.yaw[i]))
            if kf is None:
                return
            deliver(i, kf)
            if direct:
                for j in range(N):
                    if j != i:
                        deliver(j, kf)
            else:
                sim.net.send(i, 'tm_keyframe', kf, KF_BYTES, t)

        def hooked_msg(m, t, ag=ag, orig=ag.on_msg):
            if m.kind == 'tm_keyframe':
                if m.origin != ag.i:
                    deliver(ag.i, m.payload)
            else:
                orig(m, t)
        ag.on_tof, ag.on_msg = hooked_tof, hooked_msg

    res = sim.run()
    out = dict(seed=seed, loc_err_mean_m=res['loc_err_mean_m'],
               kf_sent=sum(r.k for r in recs),
               kf_received=sum(count[i][j] for i in range(N) for j in range(N) if i != j))
    for v, _ in VARIANTS:
        team, own, rel, walls, chip = [], [], [], [], []
        for i in range(N):
            m = merges[i][v]
            pts = []
            mine = [(m.placed(i, k), tr) for (d, k), tr in truth[i].items() if d == i]
            mt = np.array([tr[:2] for _, tr in mine]) if mine else np.zeros((0, 2))
            for (d, k), tr in truth[i].items():
                p = m.placed(d, k)
                (own if d == i else team).append(math.hypot(p[0] - tr[0], p[1] - tr[1]))
                pts.append(m.points(d, k))
                if d != i and len(mt):
                    dd = np.hypot(*(mt - tr[:2]).T)
                    j = int(np.argmin(dd))
                    if dd[j] < 1.5:
                        po, to = mine[j]
                        rel.append(math.hypot((p[0] - po[0]) - (tr[0] - to[0]), (p[1] - po[1]) - (tr[1] - to[1])))
            if pts:
                walls.append(surface_dist(np.vstack(pts), sim.arena, G))
            st = m.stats()
            if v == 'merged':
                out.setdefault('_acc', []).append((st['used'], st['tried']))
            if v != 'start' and count[i][i]:
                chip.append(tm.chip_ms(st['checks'], st['tried']) / count[i][i])
        w = np.concatenate(walls) if walls else np.zeros(0)
        w = w[w < 0.5]
        out[f'{v}_kf_err_team_m'] = round(float(np.mean(team)), 3) if team else float('nan')
        out[f'{v}_kf_rel_team_m'] = round(float(np.mean(rel)), 3) if rel else float('nan')
        out[f'{v}_kf_err_own_m'] = round(float(np.mean(own)), 3) if own else float('nan')
        out[f'{v}_wall10_pct'] = round(100 * float(np.mean(w < 0.10)), 1) if len(w) else float('nan')
        out[f'{v}_wall_med_cm'] = round(100 * float(np.median(w)), 1) if len(w) else float('nan')
        if chip:
            out[f'{v}_chip_ms_pose'] = round(float(np.mean(chip)), 0)
    acc = out.pop('_acc')
    out['icp_accept_pct'] = round(100 * sum(u for u, _ in acc) / max(sum(t for _, t in acc), 1), 1)
    own_pts = [len(merges[i]['start'].points(i, k)) for i in range(N) for k in range(count[i][i])]
    out['pts_per_kf'] = round(float(np.mean(own_pts)), 0) if own_pts else 0
    gaps = []
    for i in range(N):
        tr = [truth[i][(i, k)] for k in range(count[i][i])]
        gaps += [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(tr, tr[1:])]
    out['kf_spacing_m'] = round(float(np.mean(gaps)), 2) if gaps else 0
    return out


def seeds_arg(s):
    if '-' in s:
        a, b = s.split('-')
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in s.split(',')]


def main():
    import warnings
    warnings.simplefilter("ignore", RuntimeWarning)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', required=True, help='SAFMC_personal checkout')
    ap.add_argument('--seeds', default='0-9', type=seeds_arg)
    ap.add_argument('--set', action='append', default=[], help='simulator override key=value (repeatable)')
    ap.add_argument('--direct', action='store_true', help='deliver keyframes without the radio model')
    ap.add_argument('--workers', type=int, default=max(1, mp.cpu_count() - 1))
    ap.add_argument('--out', type=Path)
    ap.add_argument('--tof', choices=sorted(TOF_PROFILES), default='measured',
                    help='ToF error model: measured on drone 8 (default) or the simulator default')
    args = ap.parse_args()
    jobs = [(str(Path(args.sim).resolve()), args.set, s, args.direct, args.tof) for s in args.seeds]
    with mp.Pool(min(args.workers, len(jobs))) as pool:
        rows = pool.map(run_seed, jobs)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(f"{len(rows)} runs; ToF model {args.tof}; settings: {' '.join(args.set) or 'defaults'}; "
          f"keyframes sent {np.mean([r['kf_sent'] for r in rows]):.0f}/run, "
          f"teammate keyframes received {np.mean([r['kf_received'] for r in rows]):.0f}/run; "
          f"drone's own position error {np.mean([r['loc_err_mean_m'] for r in rows]):.3f} m; "
          f"ICP accepted {np.mean([r['icp_accept_pct'] for r in rows]):.0f}%, "
          f"{np.mean([r['pts_per_kf'] for r in rows]):.0f} ToF points per keyframe, "
          f"keyframes {np.mean([r['kf_spacing_m'] for r in rows]):.2f} m apart")
    print(f"{'':8s} {'drone-to-drone':>15s} {'teammate kf err':>16s} {'own kf err':>11s} {'walls <10cm':>12s} {'wall median':>12s} {'chip ms/pose':>13s}")
    for v, _ in VARIANTS:
        col = lambda k: np.nanmean(np.array([r.get(f'{v}_{k}', np.nan) for r in rows] + [np.nan]))
        print(f"{v:8s} {col('kf_rel_team_m'):13.3f} m {col('kf_err_team_m'):14.3f} m {col('kf_err_own_m'):9.3f} m {col('wall10_pct'):10.0f} % "
              f"{col('wall_med_cm'):9.1f} cm {col('chip_ms_pose'):11.0f}")
    if len(rows) > 1:
        d = np.array([r['merged_kf_rel_team_m'] - r['start_kf_rel_team_m'] for r in rows])
        print(f"merged minus start, drone-to-drone error: {d.mean():+.3f} m "
              f"(95% interval +-{2.26 * d.std(ddof=1) / math.sqrt(len(d)):.3f}), better in {int((d < 0).sum())}/{len(d)}")


if __name__ == '__main__':
    main()
