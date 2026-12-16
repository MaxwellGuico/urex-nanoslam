"""Merged maps of real flights replayed as two or three drones, drawn by the C merge at
config/map_config.h's resolution.

    python sim/render_flights.py ../drone8_flight_dataset_20261211

Writes sim/out/flights_<runs>.png: for each drone of the group, its merged
map from start poses only (left) and after merging (right), with every
drone's path as placed in that map.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tm  # noqa: E402
from replay_flights import agree, load, merge  # noqa: E402

GROUPS = (('39', '40'), ('18', '19'), ('18', '19', '20'), ('21', '23', '24'))
COLOURS = ('#d62728', '#1f77b4', '#2ca02c')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset', type=Path)
    ap.add_argument('--out', type=Path, default=HERE / 'out')
    args = ap.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    args.out.mkdir(parents=True, exist_ok=True)
    L = tm.load()
    for g in GROUPS:
        runs = [load(args.dataset, n) for n in g]
        # one shared shift so every path lies inside the map area (harmless: same for all drones)
        allp = np.vstack([r['raw_box'][:, :2] for r in runs])
        shift = np.array([1.0, 1.0]) - allp.min(0)
        for r in runs:
            r['raw_box'] = r['raw_box'] + np.array([shift[0], shift[1], 0.0])
        L.tmx_geometry(runs[0]['meta']['yaw'], runs[0]['meta']['off'], 8)
        fig, axes = plt.subplots(len(g), 2, figsize=(11, 5.2 * len(g)))
        lines = []
        for me in range(len(g)):
            for col, (title, opt) in enumerate((('start poses only', dict(match=False)), ('merged', dict()))):
                m = merge(L, runs, me, 'raw', **opt)
                grid, res, (on, oe) = m.grid()
                img = np.full(grid.shape, 0.75)
                state = np.vectorize(lambda v: 1 if v > 6 else (0 if v < -14 else -1))(grid)
                img[state == 0], img[state == 1] = 1.0, 0.0
                n, e = grid.shape
                ax = axes[me, col]
                ax.imshow(img, origin='lower', cmap='gray', vmin=0, vmax=1,
                          extent=[oe, oe + e * res, on, on + n * res], interpolation='nearest')
                own = np.vstack([m.points(me, k) for k in range(len(runs[me]['raw']))])
                txt = []
                for d, r in enumerate(runs):
                    P = np.array([m.placed(d, k) for k in range(len(r['raw']))], float)
                    ax.plot(P[:, 1], P[:, 0], '-', color=COLOURS[d], lw=1.2, label=f'run {g[d]}' + (' (this drone)' if d == me else ''))
                    if d != me:
                        other = np.vstack([m.points(d, k) for k in range(len(r['raw']))])
                        s, med = agree(own, other)
                        txt.append(f'run {g[d]}: {s:.0f}% within 10 cm')
                walls = int((state == 1).sum())
                ax.set_title(f'run {g[me]}\'s map, {title}\n' + ', '.join(txt), fontsize=9)
                lines.append(f'{g[me]} {title:16s} ' + ', '.join(txt) + f', wall cells {walls}')
                lo, hi = allp.min(0) + shift - 1, allp.max(0) + shift + 1
                ax.set_xlim(lo[1] - 1.5, hi[1] + 1.5)
                ax.set_ylim(lo[0] - 1.5, hi[0] + 1.5)
                ax.set_xlabel('east (m)')
                ax.set_ylabel('north (m)')
                ax.set_aspect('equal')
                if me == 0 and col == 0:
                    ax.legend(fontsize=8, loc='upper right')
        fig.suptitle(f'Runs {", ".join(g)} as {len(g)} drones, {res * 100:.0f} cm cells '
                     f'({n}x{e} = {n * e} B per drone)', fontsize=11)
        fig.tight_layout()
        path = args.out / f'flights_{"_".join(g)}.png'
        fig.savefig(path, dpi=90)
        print(path)
        print('\n'.join(lines))


if __name__ == '__main__':
    main()
