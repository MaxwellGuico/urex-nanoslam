#!/usr/bin/env python3
"""Offline single-drone localisation against a saved NanoSLAM map.

Replays one flight's scans against the map from another flight in the same
room, and estimates where the drone was *in the map's frame*. This is the
laptop prototype of onboard localisation: nothing here is sent to the drone.

Both inputs are `slam_result.npz` files written by nanoslam_receive.py
(rebuild one from packets.bin with `nanoslam_receive.py --rebuild RUN_DIR`).

  map   : its scans are projected at their *optimised* poses into one point
          cloud (ENU, metres).
  query : only its *raw* PX4 poses and body-frame scans are used, as the drone
          would have them in flight. Its own optimised poses are ignored.

The estimate is the SE(2) transform map_T_odom from the query's PX4 frame to
the map frame. PX4 has no compass, so its frame differs between flights by an
arbitrary yaw (a few degrees from the start box) plus the reset-detector
offset. Initialisation therefore assumes the two flights started in the same
place: the query's first pose is put on the map's first pose, then a grid of
headings and offsets is scored against the first few scans.

Each scan is then registered to the map from the predicted pose
(map_T_odom (+) raw pose) with one of two methods:

  ndt : 2D normal-distributions transform. The map becomes grids of Gaussians
        (four grids offset by half a cell); the scan is aligned by
        Gauss-Newton on the Gaussian score.
  icp : point-to-line ICP to the map points, the same idea as offline_slam.icp
        (baseline).

A match moves map_T_odom only if it passes gates on the number of matched
points, geometry observability and the size of the correction. Otherwise the
drone dead-reckons on PX4 until the next good scan.

There is no surveyed ground truth, so the reported metrics are consistency
measures: how far the scan points land from the map's walls with the
localised poses, against the same with only the initial alignment (raw PX4).

Usage:
  python3 laptop/localisation/localise_offline.py MAP_RUN/slam_result.npz QUERY_RUN/slam_result.npz \\
      --method ndt --output results/localisation/<name>
  python3 laptop/localisation/localise_offline.py MAP.npz QUERY.npz --method both --output OUT
"""
from __future__ import annotations

import argparse
import json
import resource
import time
import tracemalloc
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


# --- SE(2), ENU: x = east, y = north, yaw CCW from east ----------------------

def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def compose(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return np.r_[a[:2] + rot(a[2]) @ b[:2], wrap(a[2] + b[2])]


def inverse(a):
    a = np.asarray(a, float)
    return np.r_[-(rot(a[2]).T @ a[:2]), wrap(-a[2])]


def transform(points, pose):
    return np.asarray(points, float) @ rot(pose[2]).T + np.asarray(pose[:2], float)


# --- inputs --------------------------------------------------------------------

@dataclass
class Flight:
    scans: list            # body-frame (forward, left) points per node, metres
    raw: np.ndarray        # (n, 3) PX4 poses, ENU
    optimised: np.ndarray  # (n, 3) onboard SLAM poses, ENU
    name: str = ''


def load_flight(path: Path) -> Flight:
    d = np.load(path, allow_pickle=False)
    raw, opt = np.asarray(d['raw_poses'], float), np.asarray(d['optimized_poses'], float)
    pts, ids = np.asarray(d['points'], float).reshape(-1, 2), np.asarray(d['scan_ids'])
    scans = [pts[ids == k] for k in range(len(raw))]
    return Flight(scans, raw, opt, name=Path(path).parent.name or Path(path).stem)


def map_points(flight: Flight, voxel: float = .03) -> np.ndarray:
    world = [transform(s, p) for s, p in zip(flight.scans, flight.optimised) if len(s)]
    pts = np.vstack(world) if world else np.zeros((0, 2))
    return voxel_points(pts, voxel)


def voxel_points(points, size=.03):
    if len(points) == 0:
        return points
    _, idx = np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(idx)]


# --- NDT map -------------------------------------------------------------------

class NDTMap:
    """Four overlapping grids of 2D Gaussians (Biber & Strasser 2003)."""

    SHIFTS = ((0, 0), (.5, 0), (0, .5), (.5, .5))

    def __init__(self, points: np.ndarray, cell: float = .5, min_points: int = 4,
                 min_eig_ratio: float = .02, min_sigma: float = .02):
        self.cell = cell
        self.grids = []
        for sx, sy in self.SHIFTS:
            off = np.array([sx, sy]) * cell
            keys = np.floor((points - off) / cell).astype(np.int64)
            order = np.lexsort((keys[:, 1], keys[:, 0]))
            keys, pts = keys[order], points[order]
            grid = {}
            if len(pts):
                split = np.flatnonzero(np.any(np.diff(keys, axis=0) != 0, axis=1)) + 1
                for chunk_k, chunk_p in zip(np.split(keys, split), np.split(pts, split)):
                    if len(chunk_p) < min_points:
                        continue
                    mean = chunk_p.mean(axis=0)
                    cov = np.cov(chunk_p.T)
                    vals, vecs = np.linalg.eigh(cov)
                    # Walls are lines: inflate the thin direction so the inverse stays sane
                    floor = max(vals[-1] * min_eig_ratio, min_sigma ** 2)
                    vals = np.maximum(vals, floor)
                    info = vecs @ np.diag(1 / vals) @ vecs.T
                    grid[tuple(chunk_k[0])] = (mean, info)
            self.grids.append((off, grid))

    @property
    def cell_count(self) -> int:
        return sum(len(g) for _, g in self.grids)

    def bytes_estimate(self) -> int:
        # float32 mean (2) + symmetric info (3) + int16 key (2) per cell
        return self.cell_count * (5 * 4 + 2 * 2)

    def lookup(self, pts):
        """Per point, the list of (mean, info) of the cells it falls in."""
        out = [[] for _ in range(len(pts))]
        for off, grid in self.grids:
            keys = np.floor((pts - off) / self.cell).astype(np.int64)
            for i, k in enumerate(map(tuple, keys)):
                g = grid.get(k)
                if g is not None:
                    out[i].append(g)
        return out

    def score(self, pts) -> tuple[float, int]:
        """Sum of Gaussian scores and the number of points inside any cell."""
        total, matched = 0., 0
        for p, cells in zip(pts, self.lookup(pts)):
            matched += bool(cells)
            for mean, info in cells:
                q = p - mean
                total += math.exp(-.5 * float(q @ info @ q))
        return total, matched


NDT_INLIER_M2 = 9.21


def ndt_register(ndt: NDTMap, scan_body: np.ndarray, initial, iterations: int = 30):
    """Gauss-Newton on the NDT score with Gaussian weights (IRLS form).
    Returns (pose, info)."""
    pose = np.array(initial, float)
    info = dict(iterations=0, converged=False)
    pts_body = scan_body
    for it in range(iterations):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        world = transform(pts_body, pose)
        H = np.zeros((3, 3))
        g = np.zeros(3)
        matched = 0
        for pb, pw, cells in zip(pts_body, world, ndt.lookup(world)):
            if not cells:
                continue
            matched += 1
            # d(world)/d(x, y, yaw)
            J = np.array([[1., 0., -s * pb[0] - c * pb[1]],
                          [0., 1., c * pb[0] - s * pb[1]]])
            for mean, inf in cells:
                q = pw - mean
                m = float(q @ inf @ q)
                w = math.exp(-.5 * m)
                if w < 1e-6:
                    continue
                JtI = J.T @ inf
                H += w * JtI @ J
                g += w * JtI @ q
        info['iterations'] = it + 1
        info['matched'] = matched
        if matched < 3:
            break
        H += np.diag([1e-6, 1e-6, 1e-6])
        delta = -np.linalg.solve(H, g)
        # step limit keeps Gauss-Newton inside the basin
        n = np.linalg.norm(delta[:2])
        if n > .1:
            delta[:2] *= .1 / n
        delta[2] = float(np.clip(delta[2], -.05, .05))
        pose = np.r_[pose[:2] + delta[:2], wrap(pose[2] + delta[2])]
        if np.linalg.norm(delta[:2]) < 1e-4 and abs(delta[2]) < 1e-4:
            info['converged'] = True
            break
    info['hessian'] = H if info.get('matched', 0) >= 3 else None
    # Overlap: points within ~3 sigma (Mahalanobis^2 < 9.21, 99 % in 2D) of
    # some cell at the final pose. Just falling inside a 0.5 m cell is not a match.
    world = transform(pts_body, pose)
    inliers = 0
    for pw, cells in zip(world, ndt.lookup(world)):
        if any(float((pw - m) @ inf @ (pw - m)) < NDT_INLIER_M2 for m, inf in cells):
            inliers += 1
    info['matched'] = inliers
    return pose, info


# --- point-to-line ICP to the map (baseline) ----------------------------------

class LineMap:
    # The 8x8 ToF map is sparse and noisy: at 0.2 m / ratio 0.1 only 17 % of
    # the real run-11 map points got a normal. 0.35 m / 0.2 fits a line to
    # most wall points while still rejecting corners and clutter.
    def __init__(self, points: np.ndarray, radius: float = .35, max_ratio: float = .2):
        self.points = points
        self.tree = cKDTree(points)
        self.normals = np.zeros_like(points)
        self.valid = np.zeros(len(points), bool)
        for i, nb in enumerate(self.tree.query_ball_point(points, radius)):
            if len(nb) < 4:
                continue
            vals, vecs = np.linalg.eigh(np.cov(points[nb].T))
            if vals[-1] > 1e-8 and vals[0] / vals[-1] < max_ratio:
                self.normals[i], self.valid[i] = vecs[:, 0], True

    @property
    def valid_frac(self) -> float:
        return float(self.valid.mean()) if len(self.valid) else 0.

    def bytes_estimate(self) -> int:
        # float32 point (2) + normal (2) per valid point, plus a 2D grid index
        # (~4 B per point) in place of the k-d tree
        return int(self.valid.sum()) * (4 * 4 + 4)


def icp_register(lm: LineMap, scan_body, initial, *, max_distance=.25, iterations=30):
    pose = np.array(initial, float)
    info = dict(iterations=0, converged=False, matched=0)
    H = None
    for it in range(iterations):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        world = transform(scan_body, pose)
        dist, idx = lm.tree.query(world)
        keep = (dist <= max_distance) & lm.valid[idx]
        info['iterations'], info['matched'] = it + 1, int(keep.sum())
        if keep.sum() < 3:
            break
        pb, pw, n = scan_body[keep], world[keep], lm.normals[idx[keep]]
        err = np.einsum('ij,ij->i', n, pw - lm.points[idx[keep]])
        # trim the worst 10 %
        sel = np.abs(err) <= np.quantile(np.abs(err), .9)
        pb, n, err = pb[sel], n[sel], err[sel]
        dyaw = np.column_stack([-s * pb[:, 0] - c * pb[:, 1], c * pb[:, 0] - s * pb[:, 1]])
        J = np.column_stack([n[:, 0], n[:, 1], np.einsum('ij,ij->i', n, dyaw)])
        H = J.T @ J
        delta = -np.linalg.lstsq(J, err, rcond=None)[0]
        # same step limit as ndt_register, so neither method gets a wider basin
        n_ = np.linalg.norm(delta[:2])
        if n_ > .1:
            delta[:2] *= .1 / n_
        delta[2] = float(np.clip(delta[2], -.05, .05))
        pose = np.r_[pose[:2] + delta[:2], wrap(pose[2] + delta[2])]
        if np.linalg.norm(delta[:2]) < 1e-4 and abs(delta[2]) < 1e-4:
            info['converged'] = True
            break
    info['hessian'] = H
    # Overlap: points within 3 sigma-equivalent (0.1 m) of a map wall line at the final pose
    world = transform(scan_body, pose)
    dist, idx = lm.tree.query(world)
    ok = (dist <= max_distance) & lm.valid[idx]
    perp = np.abs(np.einsum('ij,ij->i', lm.normals[idx], world - lm.points[idx]))
    info['matched'] = int((ok & (perp <= .1)).sum())
    return pose, info


# --- localisation --------------------------------------------------------------

@dataclass
class Gates:
    min_points: int = 12          # scan points needed to try a match
    min_matched_frac: float = .5  # of the scan, inside the map model
    max_shift_m: float = .3       # correction to the predicted pose
    max_yaw_rad: float = math.radians(5)
    # Smallest/largest translational Hessian eigenvalue. A single wall gives ~0
    # for ICP, but NDT floors each cell's thin axis at 2 % (NDTMap.min_eig_ratio),
    # so its single-wall value sits near 0.02 and needs a higher bar.
    min_condition_icp: float = 1e-3
    min_condition_ndt: float = .1


@dataclass
class Result:
    method: str
    poses: np.ndarray                  # localised map-frame poses
    initial_only: np.ndarray           # raw PX4 poses with only the initial alignment
    map_T_odom: np.ndarray             # per node
    status: list = field(default_factory=list)
    init: dict = field(default_factory=dict)
    resources: dict = field(default_factory=dict)


def residual_stats(tree: cKDTree, scans, poses, inlier=.05):
    d = [tree.query(transform(s, p))[0] for s, p in zip(scans, poses) if len(s)]
    d = np.concatenate(d) if d else np.zeros(0)
    if not len(d):
        return dict(points=0)
    return dict(points=int(len(d)), median_m=float(np.median(d)), mean_m=float(d.mean()),
                inlier_frac=float((d <= inlier).mean()))


def initial_alignment(map_flight: Flight, query: Flight, tree: cKDTree, *, yaw_deg=10., yaw_step=1.,
                      xy_m=.4, xy_step=.1, scans=3):
    """map_T_odom putting the query's first pose on the map's first pose, refined
    by a grid search scored on the first scans (fraction within 5 cm of map points)."""
    base = compose(map_flight.optimised[0], inverse(query.raw[0]))
    use = [k for k in range(min(scans, len(query.scans))) if len(query.scans[k])]
    best = (-1., base)
    for dyaw in np.arange(-yaw_deg, yaw_deg + 1e-9, yaw_step):
        for dx in np.arange(-xy_m, xy_m + 1e-9, xy_step):
            for dy in np.arange(-xy_m, xy_m + 1e-9, xy_step):
                # perturb about the first map pose so yaw rotates around the drone
                anchor = map_flight.optimised[0]
                pert = np.r_[anchor[:2] + [dx, dy], wrap(anchor[2] + math.radians(dyaw))]
                T = compose(pert, inverse(query.raw[0]))
                d = np.concatenate([tree.query(transform(query.scans[k], compose(T, query.raw[k])))[0]
                                    for k in use]) if use else np.zeros(0)
                score = float((d <= .05).mean()) if len(d) else 0.
                if score > best[0]:
                    best = (score, T)
    return best[1], dict(score=best[0], scans=len(use), base=base.tolist(), chosen=best[1].tolist())


def localise(map_flight: Flight, query: Flight, method: str = 'ndt', *, cell: float = .5,
             gates: Gates = Gates(), init_T=None) -> Result:
    pts = map_points(map_flight)
    tree = cKDTree(pts)
    if init_T is None:
        T, init = initial_alignment(map_flight, query, tree)
    else:
        T, init = np.asarray(init_T, float), dict(given=True)
    initial_only = np.array([compose(T, p) for p in query.raw])

    t0 = time.perf_counter()
    if method == 'ndt':
        model = NDTMap(pts, cell=cell)
        register = lambda scan, guess: ndt_register(model, scan, guess)
        resources = dict(map_points=len(pts), ndt_cells=model.cell_count, cell_m=cell)
    elif method == 'icp':
        model = LineMap(pts)
        register = lambda scan, guess: icp_register(model, scan, guess)
        resources = dict(map_points=len(pts), line_points=int(model.valid.sum()),
                         line_point_frac=model.valid_frac)
    else:
        raise ValueError(method)
    resources['onboard_map_bytes'] = model.bytes_estimate()
    resources['build_s'] = time.perf_counter() - t0
    scan_times = []

    poses, Ts, status = [], [], []
    for scan, raw in zip(query.scans, query.raw):
        guess = compose(T, raw)
        st = dict(accepted=False)
        if len(scan) < gates.min_points:
            st['reason'] = 'too_few_points'
        else:
            t1 = time.perf_counter()
            est, info = register(scan, guess)
            scan_times.append(time.perf_counter() - t1)
            st.update(iterations=info['iterations'], matched=info.get('matched', 0))
            shift = compose(inverse(guess), est)
            st.update(shift_m=float(np.linalg.norm(shift[:2])), yaw_deg=float(math.degrees(abs(shift[2]))))
            Hm = info.get('hessian')
            cond = 0.
            if Hm is not None:
                # condition on translation only: yaw has different units
                ev = np.linalg.eigvalsh(Hm[:2, :2])
                cond = float(ev[0] / ev[-1]) if ev[-1] > 0 else 0.
            st['condition'] = cond
            if info.get('matched', 0) < gates.min_matched_frac * len(scan):
                st['reason'] = 'low_overlap'
            elif not info['converged']:
                st['reason'] = 'not_converged'
            elif cond < (gates.min_condition_ndt if method == 'ndt' else gates.min_condition_icp):
                st['reason'] = 'unobservable'
            elif st['shift_m'] > gates.max_shift_m or math.radians(st['yaw_deg']) > gates.max_yaw_rad:
                st['reason'] = 'large_correction'
            else:
                st.update(accepted=True, reason='accepted')
                T = compose(est, inverse(raw))
                guess = est
        poses.append(guess)
        Ts.append(T.copy())
        status.append(st)
    if scan_times:
        resources.update(scan_ms_median=1e3 * float(np.median(scan_times)),
                         scan_ms_max=1e3 * float(np.max(scan_times)))
    # Onboard working set per scan: one scan of POINTS_IN_SCAN (320) float32
    # points in body and world frames + a 3x3 system. The map dominates.
    resources['onboard_scan_bytes'] = 320 * 2 * 4 * 2 + 9 * 4
    return Result(method, np.array(poses), initial_only, np.array(Ts), status, init, resources)


def summarise(map_flight: Flight, query: Flight, res: Result) -> dict:
    tree = cKDTree(map_points(map_flight))
    acc = sum(s['accepted'] for s in res.status)
    reasons = {}
    for s in res.status:
        reasons[s.get('reason', '?')] = reasons.get(s.get('reason', '?'), 0) + 1
    corr = [compose(inverse(res.map_T_odom[0]), T) for T in res.map_T_odom]
    return dict(method=res.method, nodes=len(res.poses), accepted=acc, reasons=reasons,
                init=res.init, resources=res.resources,
                residual_localised=residual_stats(tree, query.scans, res.poses),
                residual_initial_only=residual_stats(tree, query.scans, res.initial_only),
                correction_drift_m=float(max((np.linalg.norm(c[:2]) for c in corr), default=0.)),
                correction_drift_yaw_deg=float(max((abs(math.degrees(c[2])) for c in corr), default=0.)))


def plot(map_flight: Flight, query: Flight, results: list, out: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    pts = map_points(map_flight)
    fig, axes = plt.subplots(1, len(results) + 1, figsize=(6 * (len(results) + 1), 6), squeeze=False)
    panels = [('PX4 + initial alignment only', results[0].initial_only)] + \
             [(f'{r.method.upper()} localised', r.poses) for r in results]
    for ax, (title, poses) in zip(axes[0], panels):
        ax.scatter(pts[:, 0], pts[:, 1], s=1, c='0.6', label='map (reference run)')
        q = np.vstack([transform(s, p) for s, p in zip(query.scans, poses) if len(s)])
        ax.scatter(q[:, 0], q[:, 1], s=1, c='tab:red', label='query scans')
        ax.plot(poses[:, 0], poses[:, 1], '-o', ms=2, c='tab:blue', label='query path')
        ax.set_title(title)
        ax.set_aspect('equal')
        ax.set_xlabel('east (m)')
        ax.set_ylabel('north (m)')
    axes[0][0].legend(loc='upper right', fontsize=7)
    fig.tight_layout()
    fig.savefig(out / 'localisation.png', dpi=130)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', type=Path, help='slam_result.npz of the reference (map) flight')
    ap.add_argument('query', type=Path, help='slam_result.npz of the flight to localise')
    ap.add_argument('--method', choices=('ndt', 'icp', 'both'), default='both')
    ap.add_argument('--cell', type=float, default=.5, help='NDT cell size (m)')
    ap.add_argument('--output', type=Path, required=True, help='New output directory')
    ap.add_argument('--no-plot', action='store_true')
    args = ap.parse_args(argv)

    map_flight, query = load_flight(args.map), load_flight(args.query)
    methods = ('ndt', 'icp') if args.method == 'both' else (args.method,)
    args.output.mkdir(parents=True, exist_ok=False)
    results, report = [], dict(map=str(args.map), query=str(args.query), cell=args.cell, runs=[])
    for m in methods:
        tracemalloc.start()
        r = localise(map_flight, query, m, cell=args.cell)
        r.resources['python_peak_bytes'] = tracemalloc.get_traced_memory()[1]
        tracemalloc.stop()
        results.append(r)
        s = summarise(map_flight, query, r)
        report['runs'].append(s)
        np.savetxt(args.output / f'trajectory_{m}.csv',
                   np.column_stack([np.arange(len(r.poses)), r.poses, r.initial_only]),
                   delimiter=',', header='node,east_m,north_m,yaw_rad,init_east_m,init_north_m,init_yaw_rad',
                   comments='')
        loc, ini = s['residual_localised'], s['residual_initial_only']
        print(f"{m.upper()}: {s['accepted']}/{s['nodes']} scans accepted; scan-to-map median "
              f"{ini.get('median_m', float('nan')) * 100:.1f} cm (PX4) -> {loc.get('median_m', float('nan')) * 100:.1f} cm, "
              f"within 5 cm {ini.get('inlier_frac', 0) * 100:.0f}% -> {loc.get('inlier_frac', 0) * 100:.0f}%; "
              f"rejections {s['reasons']}")
        rs = r.resources
        print(f"     map model {rs['onboard_map_bytes'] / 1024:.1f} KiB onboard (float32), "
              f"per scan {rs.get('scan_ms_median', float('nan')):.1f} ms median / {rs.get('scan_ms_max', float('nan')):.1f} ms max "
              f"on this computer, Python peak {rs['python_peak_bytes'] / 2**20:.1f} MiB")
    report['process_max_rss_kib'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    if not args.no_plot:
        plot(map_flight, query, results, args.output)
    print(f'Wrote {args.output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
