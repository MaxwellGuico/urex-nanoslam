#!/usr/bin/env python3
"""Results table for the map-accuracy experiment (17 Dec 2026).

    python3 laptop/localisation/experiment_table.py [--since 16:30] [--date 20261217]

Scans results/experiments/ for go-to flights started after --since (local time, that date),
works out each flight's block and target, scores the landing against the cross's Vicon
position, and writes:
    results/localisation/map_accuracy_<date>.csv   one row per flight
    results/localisation/map_accuracy_<date>.md    per-block summary + all flights
Invalid flights: list their run folders in results/localisation/excluded_runs_<date>.txt (# reason).
Run it again after every flight: it rebuilds both files from the raw data.

Block rules:
  --target (no map) and a head.csv / no localisation log  -> 2 wall heading
  --target otherwise                                        -> 1 flow only
  --target-map: the --sdkconfig build name gives method + map
      loc-mcl-viconroom -> 3 MCL accurate map
      loc-mcl-vicon10run2 -> 4 MCL SLAM map, loc-amcl-vicon10run2 -> 5, loc-icp-vicon10run2 -> 6
      loc-amcl-viconroom -> 3a, loc-icp-viconroom -> 3b (optional)
Scoring: landing = Vicon mean 0.5-4 s after DONE; error = landing - cross (Vicon), as
forward (+x) / right (-y). "In zone" = landing (drone centre) within 1 m of the cross
(the 1 m radius landing circle).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import statistics
from datetime import datetime
from zoneinfo import ZoneInfo

TZ = ZoneInfo('Asia/Singapore')

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SUBJECT = 'safmc_drone2'
START_BOX = (-2.621, 3.718)
CROSSES = {'T1': (1.369, 2.668), 'T2': (-2.600, 0.723), 'T3': (-1.159, 2.177)}
# commanded numbers per target, to recognise the target from run.json
CMD = {'T1': [(3.990, 1.050), (4.498, 1.077), (4.663, 0.961)],
       'T2': [(0.021, 2.995), (0.529, 3.022), (0.887, 3.076)],
       'T3': [(1.462, 1.541), (1.970, 1.568), (2.521, 1.591)]}
BLOCKS = {'1': 'flow only', '2': 'wall heading', '3': 'MCL, accurate map', '3a': 'AMCL, accurate map',
          '3b': 'ICP, accurate map', '4': 'MCL, SLAM map', '5': 'AMCL, SLAM map', '6': 'ICP, SLAM map'}
ZONE_RADIUS_M = 1.0


def block_of(run_dir: str, run: dict, loc: dict | None) -> str:
    sdk = run.get('sdkconfig') or ''
    if run.get('target_map'):
        for key, b in (('loc-mcl-viconroom', '3'), ('loc-amcl-viconroom', '3a'), ('loc-icp-viconroom', '3b'),
                       ('loc-mcl-vicon10run2', '4'), ('loc-amcl-vicon10run2', '5'), ('loc-icp-vicon10run2', '6')):
            if key in sdk:
                return b
        return '?'
    if os.path.exists(os.path.join(run_dir, 'head.csv')) or loc is None:
        return '2'
    return '1'


def target_of(run: dict) -> str:
    t = run.get('target_map') or run.get('target') or [run.get('length'), run.get('width')]
    best = min(((math.hypot(t[0] - c[0], t[1] - c[1]), name) for name, cs in CMD.items() for c in cs))
    return best[1] if best[0] < 0.05 else '?'


def phases(run_dir: str) -> dict:
    ev = [json.loads(l) for l in open(os.path.join(run_dir, 'events.jsonl'))]
    req = [e['mission_id'] for e in ev if e['event'] == 'mission_requested']
    out = {}
    for e in ev:
        if e['event'] == 'phase' and req and e.get('mission_id') == req[-1]:
            out.setdefault(e['phase'], e['host_unix_ns'] / 1e9)
    return out


_vicon_cache: dict = {}


def vicon_rows(f: str):
    if f not in _vicon_cache:
        rows = []
        for r in csv.DictReader(open(f)):
            if r['subject'] == SUBJECT and r['occluded'] in ('0', 'False', 'false'):
                rows.append((int(r['host_receive_ns']) / 1e9, float(r['x_m']), float(r['y_m'])))
        _vicon_cache[f] = rows
    return _vicon_cache[f]


def vicon_mean(t0: float, t1: float):
    for f in sorted(glob.glob(os.path.join(ROOT, 'results', 'vicon', '*', 'vicon.csv'))):
        rows = vicon_rows(f)
        if not rows or rows[0][0] > t0 or rows[-1][0] < t1:
            continue
        sel = [(x, y) for t, x, y in rows if t0 <= t <= t1]
        if sel:
            return sum(p[0] for p in sel) / len(sel), sum(p[1] for p in sel) / len(sel)
    return None


def loc_log_for(run_start: float, run_end: float):
    best = None
    for d in glob.glob(os.path.join(ROOT, 'results', 'localisation', '*', '*_run*_*')):
        try:
            name = os.path.basename(d)
            ts = datetime.strptime('_'.join(name.split('_')[-2:]), '%Y%m%d_%H%M%S').replace(tzinfo=TZ).timestamp()
        except ValueError:
            continue
        if run_start <= ts <= run_end + 120 and os.path.exists(os.path.join(d, 'summary.json')):
            if best is None or ts < best[0]:
                best = (ts, d)
    if best is None:
        return None
    s = json.load(open(os.path.join(best[1], 'summary.json')))
    s['_dir'] = os.path.basename(best[1])
    return s


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--date', default='20261217')
    ap.add_argument('--since', default='16:30', help='local time HH:MM; earlier flights are calibration')
    ap.add_argument('--exclude', nargs='*', default=[], help='run folder names to leave out')
    a = ap.parse_args()
    excl_file = os.path.join(ROOT, 'results', 'localisation', f'excluded_runs_{a.date}.txt')
    if os.path.exists(excl_file):   # one run folder per line; text after '#' is the reason
        a.exclude += [l.split('#')[0].strip() for l in open(excl_file) if l.split('#')[0].strip()]
    since = datetime.strptime(a.date + a.since.replace(':', ''), '%Y%m%d%H%M').replace(tzinfo=TZ).timestamp()
    rows = []
    for d in sorted(glob.glob(os.path.join(ROOT, 'results', 'experiments', f'*_{a.date}_*'))):
        name = os.path.basename(d)
        if name in a.exclude or not os.path.exists(os.path.join(d, 'run.json')):
            continue
        run = json.load(open(os.path.join(d, 'run.json')))
        if run.get('mode') != 'goto' or run.get('started_unix_ns', 0) / 1e9 < since:
            continue
        ph = phases(d)
        end = ph.get('DONE') or ph.get('ABORT') or ph.get('PILOT_TAKEOVER') or (ph['LAND'] + 5 if 'LAND' in ph else None)
        outcome = ('DONE' if 'DONE' in ph else 'TAKEOVER' if 'PILOT_TAKEOVER' in ph else 'ABORT' if 'ABORT' in ph
                   else 'landed (recording stopped)' if 'LAND' in ph else 'incomplete')
        loc = loc_log_for(run['started_unix_ns'] / 1e9, end or run['started_unix_ns'] / 1e9 + 200)
        block, target = block_of(d, run, loc), target_of(run)
        row = dict(run=name, time=datetime.fromtimestamp(run['started_unix_ns'] / 1e9, TZ).strftime('%H:%M'),
                   block=block, method=BLOCKS.get(block, '?'), target=target, outcome=outcome)
        start = vicon_mean(ph['TAKEOFF'] - 4, ph['TAKEOFF'] - 0.5) if 'TAKEOFF' in ph else None
        land = vicon_mean(end + 0.5, end + 4) if end else None
        if start:
            row['start_off_cm'] = round(100 * math.hypot(start[0] - START_BOX[0], start[1] - START_BOX[1]))
        if land and target in CROSSES:
            cx, cy = CROSSES[target]
            ef, er = land[0] - cx, -(land[1] - cy)
            row.update(err_fwd_cm=round(100 * ef), err_right_cm=round(100 * er),
                       err_cm=round(100 * math.hypot(ef, er)),
                       in_zone='yes' if math.hypot(ef, er) <= ZONE_RADIUS_M else 'no')
        else:
            row['note'] = 'no Vicon for the landing' if not land else 'target not recognised'
        if loc:
            row.update(loc_log=loc['_dir'], loc_method=loc.get('method'), loc_map=loc.get('map_file'),
                       loc_init_ok=loc.get('init_ok'), loc_accepted_pct=round(loc.get('accepted_pct', 0)),
                       loc_complete=loc.get('complete'))
        rows.append(row)

    rows.sort(key=lambda r: r['time'])
    out = os.path.join(ROOT, 'results', 'localisation', f'map_accuracy_{a.date}')
    cols = ['time', 'run', 'block', 'method', 'target', 'outcome', 'err_cm', 'err_fwd_cm', 'err_right_cm', 'in_zone',
            'start_off_cm', 'loc_log', 'loc_method', 'loc_map', 'loc_init_ok', 'loc_accepted_pct', 'loc_complete', 'note']
    with open(out + '.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, '') for c in cols})

    lines = [f'# Map-accuracy experiment, {a.date}', '',
             'Error = landing vs the cross, from Vicon (drone 6). In zone = landed within 1 m of the cross (1 m radius circle).', '',
             '## Per block', '', '| Block | Method | Flights | Median (cm) | Worst (cm) | In zone | T1 / T2 / T3 median (cm) |',
             '|---|---|---|---|---|---|---|']
    for b in BLOCKS:
        rb = [r for r in rows if r['block'] == b and 'err_cm' in r]
        if not rb:
            continue
        per = ' / '.join(str(round(statistics.median([r['err_cm'] for r in rb if r['target'] == t]))) if any(r['target'] == t for r in rb) else '-'
                         for t in ('T1', 'T2', 'T3'))
        lines.append(f"| {b} | {BLOCKS[b]} | {len(rb)} | {round(statistics.median([r['err_cm'] for r in rb]))} | "
                     f"{max(r['err_cm'] for r in rb)} | {sum(r['in_zone'] == 'yes' for r in rb)}/{len(rb)} | {per} |")
    lines += ['', '## All flights', '', '| Time | Block | Target | Outcome | Error (cm) | Fwd / right (cm) | In zone | Start off (cm) | Loc log |',
              '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['time']} | {r['block']} | {r['target']} | {r['outcome']} | {r.get('err_cm', '-')} | "
                     f"{r.get('err_fwd_cm', '-')} / {r.get('err_right_cm', '-')} | {r.get('in_zone', '-')} | "
                     f"{r.get('start_off_cm', '-')} | {r.get('loc_log', r.get('note', '-'))} |")
    open(out + '.md', 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'\nWrote {out}.csv and .md')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
