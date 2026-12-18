#!/usr/bin/env python3
"""Map-accuracy experiment: Vicon tracks of every scored go-to flight, drawn over the
tape-measured room (maps/viconroom_measured.json), one panel per method.

    python3 laptop/localisation/plot_tracks.py            # -> results/localisation/tracks_map_accuracy.png
"""
import csv, json, math, re, subprocess, sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / 'results'
SUBJECT = 'safmc_drone2'                       # drone 6
START_VICON = (-2.618, 3.711)                  # start box, Vicon metres
START_MAP = (0.5, 0.0)                         # start_box_1p5m in the map frame
CROSSES = {'T1': (1.369, 2.668), 'T2': (-2.600, 0.723), 'T3': (-1.159, 2.177)}
COLOURS = {'T1': '#2a6fdb', 'T2': '#d9822b', 'T3': '#2e9e5b'}


def map_to_vicon(mx, my):
    """Map frame (x forward, y right of the start box's nose) -> Vicon (forward = +x, right = -y)."""
    return START_VICON[0] + (mx - START_MAP[0]), START_VICON[1] - (my - START_MAP[1])


def nearest_cross(x, y):
    return min(CROSSES, key=lambda k: math.hypot(x - CROSSES[k][0], y - CROSSES[k][1]))


def flights():
    """(panel, run dir) for every scored flight."""
    out = []
    table = RES / 'localisation' / 'map_accuracy_20261217.csv'
    for r in csv.DictReader(open(table)):
        if r['time'] >= '16:30' and r['err_cm']:
            # landing from the table (experiment_table.py), which handles runs stopped before DONE
            cx, cy = CROSSES[r['target']]
            out.append(('Flow only (17 Dec, 19 flights)', RES / 'experiments' / r['run'],
                        (cx + float(r['err_fwd_cm']) / 100, cy - float(r['err_right_cm']) / 100)))
    for d in sorted((RES / 'experiments').glob('*_20261218_*')):
        n = int(re.search(r'_run(\d+)_', d.name)[1])
        if not (d / 'summary.json').exists() or json.loads((d / 'summary.json').read_text())['outcome'] != 'DONE':
            continue
        if 1 <= n <= 9:
            out.append(('MCL, accurate wall map (18 Dec)', d, None))
        elif 10 <= n <= 18:
            out.append(('Wall heading (18 Dec)', d, None))
    return out


_vicon_cache = {}
def vicon_rows(t0, t1):
    """Drone 6 Vicon (t, x, y) between host times t0..t1 (ns), from whichever vicon.csv covers them."""
    for f in sorted((RES / 'vicon').glob('*/vicon.csv')):
        if f not in _vicon_cache:
            rows = []
            with open(f) as fh:
                for r in csv.DictReader(fh):
                    if r['subject'] == SUBJECT and r['occluded'] == '0' and r['x_m']:
                        rows.append((int(r['host_receive_ns']), float(r['x_m']), float(r['y_m'])))
            _vicon_cache[f] = rows
        rows = _vicon_cache[f]
        if rows and rows[0][0] <= t0 and rows[-1][0] >= t1:
            return [r for r in rows if t0 <= r[0] <= t1]
    return []


def landing(run):
    out = subprocess.run([sys.executable, str(ROOT / 'laptop/localisation/score_flight.py'), str(RES), run.name],
                         capture_output=True, text=True).stdout
    m = re.search(r'landed Vicon \(([-+\d.]+), ([-+\d.]+)\)', out)
    return (float(m[1]), float(m[2])) if m else None


def main():
    room = json.loads((ROOT / 'maps' / 'viconroom_measured.json').read_text())
    panels = {}
    for panel, run, land in flights():
        tel = list(csv.DictReader(open(run / 'telemetry.csv')))
        t0, t1 = int(tel[0]['host_receive_ns']), int(tel[-1]['host_receive_ns'])
        track = vicon_rows(t0, t1)
        land = land or landing(run)
        if not track or not land:
            print('skipped (no Vicon):', run.name); continue
        k = nearest_cross(*land)
        err = math.hypot(land[0] - CROSSES[k][0], land[1] - CROSSES[k][1])
        panels.setdefault(panel, []).append((k, track, land, err))

    order = ['Flow only (17 Dec, 19 flights)', 'MCL, accurate wall map (18 Dec)', 'Wall heading (18 Dec)']
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.4), sharex=True, sharey=True)
    for ax, name in zip(axes, order):
        for s in room['segments']:
            (x0, y0), (x1, y1) = map_to_vicon(*s['p0']), map_to_vicon(*s['p1'])
            ax.plot([y0, y1], [x0, x1], color='#444', lw=2)
        for k, (cx, cy) in CROSSES.items():
            ax.add_patch(plt.Circle((cy, cx), 1.0, fill=False, ls='--', lw=1, color=COLOURS[k], alpha=.6))
            ax.plot(cy, cx, marker='+', ms=16, mew=2.5, color=COLOURS[k])
            ax.annotate(k, (cy, cx), xytext=(8, 8), textcoords='offset points', color=COLOURS[k], weight='bold')
        ax.add_patch(plt.Rectangle((START_VICON[1] - .2, START_VICON[0] - .2), .4, .4, fill=False, lw=1.5, color='k'))
        ax.annotate('start', (START_VICON[1], START_VICON[0]), xytext=(10, -14), textcoords='offset points')
        rows = panels.get(name, [])
        for k, track, land, err in rows:
            ax.plot([p[2] for p in track], [p[1] for p in track], color=COLOURS[k], lw=.9, alpha=.55)
            ax.plot(land[1], land[0], 'o', ms=5, color=COLOURS[k], mec='k', mew=.6)
        errs = sorted(e for *_, e in rows)
        stats = (f'{len(errs)} flights · median {100 * errs[len(errs) // 2]:.0f} cm · worst {100 * errs[-1]:.0f} cm'
                 if errs else 'no flights')
        ax.set_title(f'{name}\n{stats}', fontsize=11)
        ax.set_aspect('equal'); ax.grid(alpha=.25)
        ax.set_xlabel('Vicon y (m)   (drawn so the drone\'s right is to the right)')
    axes[0].set_ylabel('Vicon x (m)   forward ↑')
    axes[0].invert_xaxis()            # Vicon +y is to the drone's left: draw right as right
    fig.suptitle('Drone 6 go-to flights (Vicon tracks), room walls from the tape-measured map; '
                 'dashed: 1 m landing circle', fontsize=12)
    fig.tight_layout()
    out = RES / 'localisation' / 'tracks_map_accuracy.png'
    fig.savefig(out, dpi=130)
    print('wrote', out)
    for name in order:
        rows = panels.get(name, [])
        print(name, {k: [round(100 * e) for kk, _, _, e in rows if kk == k] for k in CROSSES})


if __name__ == '__main__':
    main()
