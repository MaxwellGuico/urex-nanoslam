#!/usr/bin/env python3
"""Evaluate localisation flights: check-flight verdict, results table, drift plots.

Ground truth: each run folder has ground_truth.csv (t, x, y, yaw), t in seconds
from the run's first record (as records.csv). loc_receive.py writes a template
with one row per corner hover; fill x, y (and yaw if known) by eye against the
1 m floor squares, in floor-grid metres. Motion capture can replace it with dense
rows in the same format (then all rows inside a hover are averaged).

Floor grid -> map: results/localisation/floor_to_map.json
  {"x": .., "y": .., "yaw_deg": ..}   map pose of the floor grid's origin and x axis,
measured once (map frame = PX4 NED of the mapping run). Identity if absent.

Commands:
  evaluate.py check RUN_DIR
      Check flight (EKF2_EV_CTRL = 0): the method's pose must be within 15 cm of the
      ground truth at every hover, and no accepted match may jump more than 0.3 m.
  evaluate.py table [--root results/localisation] [--manifest runs.csv]
      Results table (rows: ICP, NDT, MCL, AMCL, odometry only) -> results.md,
      results.csv and drift.png in the root. runs.csv lists every flight:
        method,run,ev        e.g.  ndt,ndt_run2_20261208_101500,on
      ev=on rows are fused flights (scored on the EKF2 pose PX4 flew on); ev=off rows
      are check flights, pooled as the odometry-only row (EKF2 on flow alone, aligned
      to the map once with the first accepted match on the ground).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loc_protocol as lp  # noqa: E402
from loc_receive import detect_hovers  # noqa: E402

ROWS = (('icp', 'ICP'), ('ndt', 'NDT'), ('mcl', 'MCL'), ('amcl', 'AMCL'))
ODOMETRY = 'odometry only'
CHECK_TOL_CM = 15.0
CHECK_MAX_JUMP_M = 0.3
LOST_CM = 20.0
GT_MARGIN_S = 1.0     # ground-truth rows this close to a hover count for it


# --- SE(2) ------------------------------------------------------------------------

def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def apply(T, pts):
    pts = np.asarray(pts, float).reshape(-1, 2)
    c, s = math.cos(T[2]), math.sin(T[2])
    return np.c_[T[0] + c * pts[:, 0] - s * pts[:, 1], T[1] + s * pts[:, 0] + c * pts[:, 1]]


# --- loading -------------------------------------------------------------------------

INT_FIELDS = {'phase', 'corner', 'flags', 'accept', 'sent', 'status', 'n', 'matched', 'iterations', 'seq',
              'seq_in_run', 'match_us', 'latency_us', 'px4_boot_ms', 't_us'}


def _num(k, v):
    if v == '' or v is None:
        return None
    try:
        return int(float(v)) if k in INT_FIELDS else float(v)
    except ValueError:
        return v


def load_rows(run_dir: Path) -> list[dict]:
    with open(run_dir / 'records.csv') as f:
        return [{k: _num(k, v) for k, v in r.items()} for r in csv.DictReader(f)]


def load_ground_truth(run_dir: Path) -> list[dict]:
    p = run_dir / 'ground_truth.csv'
    if not p.exists():
        return []
    out = []
    with open(p) as f:
        for r in csv.DictReader(f):
            if r.get('x') in (None, '') or r.get('y') in (None, ''):
                continue
            out.append(dict(t=float(r['t']), x=float(r['x']), y=float(r['y']),
                            yaw=float(r['yaw']) if r.get('yaw') not in (None, '') else 0.0))
    return out


def load_floor_to_map(root: Path):
    p = root / 'floor_to_map.json'
    if not p.exists():
        return (0.0, 0.0, 0.0)
    d = json.loads(p.read_text())
    return (float(d['x']), float(d['y']), math.radians(float(d['yaw_deg'])))


# --- per hover ----------------------------------------------------------------------------

def hovers(rows: list[dict]) -> list[dict]:
    return detect_hovers(rows)


def hover_errors(hov: list[dict], gt: list[dict], *, source: str, floor_to_map=(0.0, 0.0, 0.0)) -> list[dict]:
    """Error between the pose averaged over each hover and the ground truth.
    source: 'method' (x, y) or 'ekf' (ekf_x, ekf_y)."""
    kx, ky = ('x', 'y') if source == 'method' else ('ekf_x', 'ekf_y')
    out = []
    for h in hov:
        near = [g for g in gt if h['t0'] - GT_MARGIN_S <= g['t'] <= h['t1'] + GT_MARGIN_S]
        if not near:
            continue
        truth = apply(floor_to_map, [[np.mean([g['x'] for g in near]), np.mean([g['y'] for g in near])]])[0]
        est = np.array([np.mean([r[kx] for r in h['rows']]), np.mean([r[ky] for r in h['rows']])])
        out.append(dict(t_min=(h['t0'] + h['t1']) / 2 / 60, lap=h['lap'], corner=h['corner'],
                        err_cm=100 * float(np.hypot(*(est - truth)))))
    return out


def drift_slope(t_min, err_cm):
    t_min, err_cm = np.asarray(t_min, float), np.asarray(err_cm, float)
    if len(t_min) < 2 or np.ptp(t_min) == 0:
        return None
    return float(np.polyfit(t_min, err_cm, 1)[0])


def lost_events(err_cm, threshold=LOST_CM) -> int:
    """Number of separate stretches of hovers (in time order) with error above threshold."""
    events, inside = 0, False
    for e in err_cm:
        if e > threshold and not inside:
            events += 1
        inside = e > threshold
    return events


def align_odometry(rows: list[dict]):
    """map <- EKF2 frame for a flight where EKF2 did not fuse vision: from the first
    accepted match (on the ground at arming)."""
    for r in rows:
        if r['accept'] and r['flags'] & lp.ARMED:
            return compose((r['x'], r['y'], r['yaw']), inverse((r['ekf_x'], r['ekf_y'], r['ekf_yaw'])))
    return None


def with_aligned_ekf(rows: list[dict], T) -> list[dict]:
    out = []
    for r in rows:
        r = dict(r)
        p = compose(T, (r['ekf_x'], r['ekf_y'], r['ekf_yaw']))
        r['ekf_x'], r['ekf_y'], r['ekf_yaw'] = p
        out.append(r)
    return out


def check_flight(rows: list[dict], gt: list[dict], floor_to_map=(0.0, 0.0, 0.0)) -> dict:
    errs = hover_errors(hovers(rows), gt, source='method', floor_to_map=floor_to_map)
    jumps = [math.hypot(r['x'] - r['guess_x'], r['y'] - r['guess_y']) for r in rows if r['accept']]
    worst = max((e['err_cm'] for e in errs), default=None)
    max_jump = max(jumps, default=0.0)
    ok = bool(errs) and worst <= CHECK_TOL_CM and max_jump <= CHECK_MAX_JUMP_M + 1e-9
    return {'pass': ok, 'hovers': len(errs), 'worst_hover_cm': worst,
            'median_hover_cm': float(np.median([e['err_cm'] for e in errs])) if errs else None,
            'max_accepted_jump_m': max_jump, 'errors': errs}


# --- table -----------------------------------------------------------------------------------

def read_manifest(path: Path) -> list[dict]:
    with open(path) as f:
        return [dict(method=r['method'].strip().lower(), run=r['run'].strip(), ev=r['ev'].strip().lower())
                for r in csv.DictReader(f) if r.get('method')]


def _row_stats(name, flights, errors_by_flight, rows_for_reliability, rows_for_cost, summaries):
    errs = [e for fl in errors_by_flight for e in fl]
    ec = [e['err_cm'] for e in errs]
    armed = [r for r in rows_for_reliability if r['flags'] & lp.ARMED]
    times = [r['match_us'] for r in rows_for_cost if r['flags'] & lp.ARMED]
    rams = [s.get('ram') or {} for s in summaries]
    kb = lambda key: max((r[key] for r in rams if key in r), default=None)
    return dict(
        row=name, flights=flights, hovers=len(errs),
        median_cm=float(np.median(ec)) if ec else None, worst_cm=max(ec) if ec else None,
        drift_cm_per_min=drift_slope([e['t_min'] for e in errs], ec),
        accepted_pct=100.0 * sum(r['accept'] for r in armed) / len(armed) if armed else None,
        lost_events=sum(lost_events([e['err_cm'] for e in sorted(fl, key=lambda e: e['t_min'])])
                        for fl in errors_by_flight),
        scan_ms_median=float(np.median(times)) / 1e3 if times else None,
        scan_ms_max=max(times) / 1e3 if times else None,
        internal_kb=kb('internal_used_peak') / 1024 if kb('internal_used_peak') is not None else None,
        psram_kb=kb('psram_used_peak') / 1024 if kb('psram_used_peak') is not None else None)


def results_table(root: Path, manifest: Path):
    runs = read_manifest(manifest)
    f2m = load_floor_to_map(root)
    table, series = [], {}
    loaded = {}
    for r in runs:
        d = root / r['method'] / r['run']
        summary = json.loads((d / 'summary.json').read_text()) if (d / 'summary.json').exists() else {}
        loaded[(r['method'], r['run'])] = (load_rows(d), load_ground_truth(d), summary)
    for key, name in ROWS:
        fused = [r for r in runs if r['method'] == key and r['ev'] == 'on']
        every = [r for r in runs if r['method'] == key]
        errs = []
        for r in fused:
            rows, gt, _ = loaded[(key, r['run'])]
            errs.append(hover_errors(hovers(rows), gt, source='ekf', floor_to_map=f2m))
        rel = [x for r in fused for x in loaded[(key, r['run'])][0]]
        cost = [x for r in every for x in loaded[(key, r['run'])][0]]
        sums = [loaded[(key, r['run'])][2] for r in every]
        table.append(_row_stats(name, len(fused), errs, rel, cost, sums))
        series[name] = [e for fl in errs for e in fl]
    errs = []
    for r in [r for r in runs if r['ev'] == 'off']:
        rows, gt, _ = loaded[(r['method'], r['run'])]
        T = align_odometry(rows)
        if T is None:
            print(f"{r['run']}: no accepted match to align EKF2 with the map; left out of {ODOMETRY}")
            continue
        errs.append(hover_errors(hovers(with_aligned_ekf(rows, T)), gt, source='ekf', floor_to_map=f2m))
    odo = _row_stats(ODOMETRY, len(errs), errs, [], [], [])
    odo.update(accepted_pct=None, scan_ms_median=None, scan_ms_max=None, internal_kb=None, psram_kb=None)
    table.append(odo)
    series[ODOMETRY] = [e for fl in errs for e in fl]
    return table, series


def fmt(v, digits=1):
    return '-' if v is None else f'{v:.{digits}f}' if isinstance(v, float) else str(v)


def write_table(table, root: Path) -> None:
    cols = [('row', 'Method'), ('flights', 'Flights'), ('hovers', 'Hovers'), ('median_cm', 'Median (cm)'),
            ('worst_cm', 'Worst (cm)'), ('drift_cm_per_min', 'Drift (cm/min)'), ('accepted_pct', 'Accepted (%)'),
            ('lost_events', 'Lost (>20 cm)'), ('scan_ms_median', 'Scan median (ms)'),
            ('scan_ms_max', 'Scan max (ms)'), ('internal_kb', 'Internal RAM (KB)'), ('psram_kb', 'PSRAM (KB)')]
    with open(root / 'results.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow([c for c, _ in cols])
        for r in table:
            w.writerow([r[c] for c, _ in cols])
    lines = ['| ' + ' | '.join(h for _, h in cols) + ' |', '|' + '---|' * len(cols)]
    for r in table:
        lines.append('| ' + ' | '.join(fmt(r[c]) for c, _ in cols) + ' |')
    (root / 'results.md').write_text('\n'.join(lines) + '\n')


# Light, validated categorical order (dataviz reference palette), fixed per row
COLOURS = {'ICP': '#257de0', 'NDT': '#f47230', 'MCL': '#00b894', 'AMCL': '#f2a600', ODOMETRY: '#8c8c8c'}


def plot_drift(series, path: Path) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for name, errs in series.items():
        if not errs:
            continue
        c = COLOURS.get(name, '#555555')
        t = np.array([e['t_min'] for e in errs]); y = np.array([e['err_cm'] for e in errs])
        lap = np.array([e['lap'] for e in errs])
        a.plot(t, y, 'o', ms=4, color=c, alpha=.75, label=name)
        s = drift_slope(t, y)
        if s is not None:
            k, c0 = np.polyfit(t, y, 1)
            tt = np.linspace(t.min(), t.max(), 2)
            a.plot(tt, k * tt + c0, '-', lw=2, color=c)
        laps = sorted(set(lap))
        b.plot(laps, [np.median(y[lap == L]) for L in laps], '-o', lw=2, ms=5, color=c, label=name)
    from matplotlib.ticker import MaxNLocator
    b.xaxis.set_major_locator(MaxNLocator(integer=True))
    for ax in (a, b):
        ax.axhline(LOST_CM, color='#cccccc', lw=1, ls='--')
        ax.text(ax.get_xlim()[0], LOST_CM, f' lost ({LOST_CM:.0f} cm)', va='bottom', fontsize=8, color='#888888')
        ax.grid(color='#eeeeee', lw=.8)
        for s in ('top', 'right'):
            ax.spines[s].set_visible(False)
    a.set_xlabel('time since first record (min)'); a.set_ylabel('hover error (cm)')
    a.set_title('Hover error vs time (line: drift fit)', fontsize=10)
    b.set_xlabel('lap'); b.set_title('Median hover error per lap', fontsize=10)
    b.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('check', help='check-flight verdict for one run')
    c.add_argument('run_dir', type=Path)
    c.add_argument('--root', type=Path, default=Path('results/localisation'))
    t = sub.add_parser('table', help='results table + drift plots')
    t.add_argument('--root', type=Path, default=Path('results/localisation'))
    t.add_argument('--manifest', type=Path)
    args = ap.parse_args(argv)
    if args.cmd == 'check':
        v = check_flight(load_rows(args.run_dir), load_ground_truth(args.run_dir), load_floor_to_map(args.root))
        for e in v.pop('errors'):
            print(f"  lap {e['lap']} corner {e['corner']}: {e['err_cm']:.1f} cm")
        print(json.dumps(v, indent=2))
        print('PASS: fly fused (EKF2_EV_CTRL = 9)' if v['pass'] else
              f'FAIL: needs every hover <= {CHECK_TOL_CM:.0f} cm and no accepted jump > {CHECK_MAX_JUMP_M} m '
              '(and a filled-in ground_truth.csv)')
        return 0 if v['pass'] else 1
    manifest = args.manifest or args.root / 'runs.csv'
    table, series = results_table(args.root, manifest)
    write_table(table, args.root)
    try:
        plot_drift(series, args.root / 'drift.png')
    except ImportError:
        pass
    print((args.root / 'results.md').read_text())
    return 0


if __name__ == '__main__':
    sys.exit(main())
