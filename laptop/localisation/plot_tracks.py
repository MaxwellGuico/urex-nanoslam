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
P_FLOW = 'Flow only (17 Dec)'
P_HEAD = 'Wall heading (18 Dec)'
P_MCL_ACC = 'MCL, accurate wall map'
P_MCL_SLAM = 'MCL, 10 Dec SLAM map'
P_AMCL_SLAM = 'AMCL, 10 Dec SLAM map'
P_ICP_SLAM = 'ICP, 10 Dec SLAM map (sent no fixes)'
P_NDT_SLAM = 'NDT, 10 Dec SLAM map'
ORDER = [P_FLOW, P_HEAD, P_MCL_ACC, P_MCL_SLAM, P_AMCL_SLAM, P_ICP_SLAM, P_NDT_SLAM]
# 23: hit the gate; 41: switched to land in take-off; 45, 46: NDT start-up stalled (flow only)
EXCLUDE_18DEC = {23, 41, 45, 46}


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
            out.append((P_FLOW, RES / 'experiments' / r['run'],
                        (cx + float(r['err_fwd_cm']) / 100, cy - float(r['err_right_cm']) / 100)))
    for d in sorted((RES / 'experiments').glob('*_20261218_*')):
        n = int(re.search(r'_run(\d+)_', d.name)[1])
        if not (d / 'summary.json').exists():
            continue
        outcome = json.loads((d / 'summary.json').read_text())['outcome']
        sdk = str(json.loads((d / 'run.json').read_text()).get('sdkconfig') or '')
        if n in EXCLUDE_18DEC or outcome not in ('DONE', 'interrupted'):
            continue
        if 1 <= n <= 9:
            out.append((P_MCL_ACC, d, None))
        elif 10 <= n <= 18:
            out.append((P_HEAD, d, None))
        elif 'amcl-vicon10run2' in sdk:
            out.append((P_AMCL_SLAM, d, None))
        elif 'mcl-vicon10run2' in sdk:
            out.append((P_MCL_SLAM, d, None))
        elif 'icp-vicon10run2' in sdk:
            out.append((P_ICP_SLAM, d, None))
        elif 'ndt-vicon10run2' in sdk:
            out.append((P_NDT_SLAM, d, None))
    return out


_vicon_cache = {}
_span = {}
def _file_span(f):
    """(first, last) host time (ns) of a vicon.csv, from its first and last lines only."""
    if f not in _span:
        with open(f, 'rb') as fh:
            fh.readline(); first = fh.readline()
            fh.seek(0, 2); size = fh.tell(); fh.seek(max(0, size - 4096)); last = fh.read().splitlines()[-1]
        try:
            _span[f] = (int(first.split(b',')[0]), int(last.split(b',')[0]))
        except (ValueError, IndexError):
            _span[f] = (0, 0)
    return _span[f]


def vicon_rows(t0, t1):
    """Drone 6 Vicon (t, x, y) between host times t0..t1 (ns), from whichever vicon.csv covers them."""
    for f in sorted((RES / 'vicon').glob('*/vicon.csv')):
        a, b = _file_span(f)
        if not (a <= t0 and b >= t1):
            continue
        if f not in _vicon_cache:
            rows = []
            with open(f) as fh:
                for r in csv.DictReader(fh):
                    if r['subject'] == SUBJECT and r['occluded'] in ('0', 'False') and r['x_m']:
                        rows.append((int(r['host_receive_ns']), float(r['x_m']), float(r['y_m'])))
            _vicon_cache[f] = rows
        rows = _vicon_cache[f]
        out = [r for r in rows if t0 <= r[0] <= t1]
        if out:
            return out
    return []


def landing_after_done(run):
    """Where it came to rest, as score_flight.py: mean Vicon 0.5-4 s after DONE (or LAND + 5 s)."""
    ev = [json.loads(l) for l in open(run / 'events.jsonl')]
    mids = [e['mission_id'] for e in ev if e['event'] == 'mission_requested']
    ph = {}
    for e in ev:
        if e['event'] == 'phase' and mids and e.get('mission_id') == mids[-1]:
            ph.setdefault(e['phase'], e['host_unix_ns'])
    t = ph.get('DONE') or ph.get('ABORT') or (ph['LAND'] + 5e9 if 'LAND' in ph else None)
    if t is None:
        return None
    rows = vicon_rows(int(t + 0.5e9), int(t + 4e9))
    if not rows:
        return None
    return sum(r[1] for r in rows) / len(rows), sum(r[2] for r in rows) / len(rows)


def target_of(rj, land):
    """Which cross a run was flying to, from its command (not from where it landed)."""
    if rj.get('target_map'):
        fwd, right = rj['length'], rj['width']
    elif rj.get('target'):
        fwd, right = rj['target']
    else:
        return nearest_cross(*land)
    return nearest_cross(START_VICON[0] + fwd, START_VICON[1] - right)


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
        land = land or landing_after_done(run)
        if not track or not land:
            print('skipped (no Vicon):', run.name); continue
        rj = json.loads((run / 'run.json').read_text())
        aim = None
        if rj.get('target_map'):   # where the map puts the cross: the commanded point, in Vicon
            aim = (START_VICON[0] + rj['length'], START_VICON[1] - rj['width'])
        k = target_of(rj, land)
        err = math.hypot(land[0] - CROSSES[k][0], land[1] - CROSSES[k][1])
        panels.setdefault(panel, []).append((k, track, land, err, aim))

    fig, axes = plt.subplots(2, 4, figsize=(24, 12.5), sharex=True, sharey=True)
    for ax, name in zip(axes.flat, ORDER + [None]):
        if name is None:
            ax.axis('off'); continue
        for sg in room['segments']:
            (x0, y0), (x1, y1) = map_to_vicon(*sg['p0']), map_to_vicon(*sg['p1'])
            ax.plot([y0, y1], [x0, x1], color='#444', lw=2)
        for k, (cx, cy) in CROSSES.items():
            ax.add_patch(plt.Circle((cy, cx), 1.0, fill=False, ls='--', lw=1, color=COLOURS[k], alpha=.6))
            ax.plot(cy, cx, marker='+', ms=16, mew=2.5, color=COLOURS[k])
            ax.annotate(k, (cy, cx), xytext=(8, 8), textcoords='offset points', color=COLOURS[k], weight='bold')
        ax.add_patch(plt.Rectangle((START_VICON[1] - .2, START_VICON[0] - .2), .4, .4, fill=False, lw=1.5, color='k'))
        ax.annotate('start', (START_VICON[1], START_VICON[0]), xytext=(10, -14), textcoords='offset points')
        rows = panels.get(name, [])
        aims = {}
        for k, track, land, err, aim in rows:
            ax.plot([p[2] for p in track], [p[1] for p in track], color=COLOURS[k], lw=.9, alpha=.55)
            ax.plot(land[1], land[0], 'o', ms=5, color=COLOURS[k], mec='k', mew=.6)
            if aim: aims[k] = aim
        for k, aim in aims.items():
            ax.plot(aim[1], aim[0], marker='x', ms=9, mew=2, color=COLOURS[k], alpha=.8)
        errs = sorted(e for *_, e, _a in rows)
        inside = sum(e <= 1.0 for e in errs)
        med = (errs[len(errs) // 2] if len(errs) % 2 else (errs[len(errs) // 2 - 1] + errs[len(errs) // 2]) / 2) if errs else 0
        stats = (f'{len(errs)} flights · median {100 * med:.0f} cm · worst {100 * errs[-1]:.0f} cm · '
                 f'{inside}/{len(errs)} in 1 m' if errs else 'no flights')
        ax.set_title(f'{name}\n{stats}', fontsize=11)
        ax.set_aspect('equal'); ax.grid(alpha=.25)
    for ax in axes[1]:
        ax.set_xlabel('Vicon y (m)   (drawn so the drone\'s right is to the right)')
    for ax in axes[:, 0]:
        ax.set_ylabel('Vicon x (m)   forward ↑')
    axes[0, 0].invert_xaxis()            # Vicon +y is to the drone's left: draw right as right
    axes[1, 3].legend(handles=[
        plt.Line2D([], [], color='#2a6fdb', lw=1, label='Vicon track (colour = commanded cross)'),
        plt.Line2D([], [], marker='o', ls='', color='#777', mec='k', label='landing'),
        plt.Line2D([], [], marker='+', ls='', ms=12, mew=2.5, color='#777', label='taped cross (Vicon)'),
        plt.Line2D([], [], marker='x', ls='', ms=9, mew=2, color='#777', label='cross on the SLAM map (commanded)'),
        plt.Line2D([], [], ls='--', color='#777', label='1 m landing circle'),
    ], loc='center', fontsize=11)
    fig.suptitle('Drone 6 go-to flights, 17-18 Dec (Vicon tracks). Walls: tape-measured room. '
                 'Boxes and the gate (not drawn) were moved on 18 Dec.', fontsize=13)
    fig.tight_layout()
    out = RES / 'localisation' / 'tracks_map_accuracy.png'
    fig.savefig(out, dpi=130)
    print('wrote', out)
    for name in ORDER:
        rows = panels.get(name, [])
        print(name, {k: [round(100 * e) for kk, _, _, e, _a in rows if kk == k] for k in CROSSES})

if __name__ == '__main__':
    main()
