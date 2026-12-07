"""Evaluation: hover errors, drift, lost events, check-flight verdict, results table."""
import csv
import math

import numpy as np
import pytest

import evaluate as ev
import loc_protocol as lp

D = lp.PHASE_DWELL


def row(t, x, y, yaw=0., ekf=None, corner=0, phase=D, accept=True, guess=None, match_us=10000):
    ex, ey, eyaw = ekf if ekf is not None else (x, y, yaw)
    gx, gy, gyaw = guess if guess is not None else (x, y, yaw)
    return dict(t=t, x=x, y=y, yaw=yaw, ekf_x=ex, ekf_y=ey, ekf_yaw=eyaw, guess_x=gx, guess_y=gy, guess_yaw=gyaw,
                corner=corner, phase=phase, flags=lp.ARMED | (lp.ACCEPT if accept else 0), accept=int(accept),
                match_us=match_us)


def test_se2_apply():
    T = (1.0, 2.0, math.pi / 2)
    assert np.allclose(ev.apply(T, np.array([[1.0, 0.0]])), [[1.0, 3.0]])


def test_hover_error():
    # Hover at corner 1 (lap 1): poses average (1.00, 0.50); truth read on the floor
    # grid at (0.5, 1.0) with floor->map = 90 deg rotation -> map (-1.0, 0.5)... use identity + shift
    rows = [row(10 + .4 * k, 1.0 + .01 * (-1) ** k, .5, corner=1) for k in range(8)]
    hovers = ev.hovers(rows)
    gt = [dict(t=11.4, x=.9, y=.5, yaw=0.)]
    errs = ev.hover_errors(hovers, gt, source='method', floor_to_map=(0.07, 0.0, 0.0))
    assert len(errs) == 1
    e = errs[0]
    assert e['lap'] == 1 and e['corner'] == 1
    # truth in map = (0.97, 0.5); estimate mean = (1.0, 0.5) -> 3 cm
    assert e['err_cm'] == pytest.approx(3.0, abs=1e-6)
    assert e['t_min'] == pytest.approx(11.4 / 60, abs=1e-6)   # hover middle (10.0 .. 12.8 s)


def test_hover_without_ground_truth_is_skipped():
    rows = [row(10 + .4 * k, 1.0, .5, corner=1) for k in range(5)]
    assert ev.hover_errors(ev.hovers(rows), [dict(t=50., x=0, y=0, yaw=0)], source='method') == []


def test_dense_ground_truth_is_averaged_over_hover():
    rows = [row(10 + .4 * k, 1.0, .5, corner=1) for k in range(5)]   # 10.0 .. 11.6 s
    gt = [dict(t=t, x=1.0 + (.02 if t < 10.8 else -.02), y=.5, yaw=0) for t in np.arange(10, 11.61, .1)]
    errs = ev.hover_errors(ev.hovers(rows), gt, source='method')
    assert errs[0]['err_cm'] < .5


def test_drift_slope():
    t = np.array([0., 1., 2., 3.])
    assert ev.drift_slope(t, 5 + 1.0 * t) == pytest.approx(1.0)
    assert ev.drift_slope(np.array([1.]), np.array([3.])) is None


def test_lost_events():
    assert ev.lost_events([5, 25, 30, 10, 22], threshold=20) == 2
    assert ev.lost_events([], threshold=20) == 0


def test_odometry_alignment():
    """EV-off flight: EKF2 frame is the map rotated 90 deg and shifted; the first
    accepted method pose on the ground fixes the alignment."""
    T_true = (0.3, -0.2, math.pi / 2)            # map <- ekf
    def ekf_of(mx, my):
        inv = ev.inverse(T_true)
        p = ev.apply(inv, np.array([[mx, my]]))[0]
        return p
    rows = []
    for k, (mx, my) in enumerate([(0, 0), (0, 0), (1, 0), (1, 0)]):
        ex, ey = ekf_of(mx, my)
        rows.append(row(.4 * k, mx, my, 0.0, ekf=(ex, ey, -math.pi / 2), corner=k // 2 * 1))
    T = ev.align_odometry(rows)
    assert np.allclose(T, T_true, atol=1e-6)
    aligned = ev.with_aligned_ekf(rows, T)
    assert aligned[2]['ekf_x'] == pytest.approx(1.0, abs=1e-6) and aligned[2]['ekf_y'] == pytest.approx(0, abs=1e-6)


def test_check_flight_pass_fail():
    good = [row(10 + .4 * k, 1.0, .5, corner=1) for k in range(5)] + \
           [row(20 + .4 * k, 2.0, .5, corner=2) for k in range(5)]
    gt = [dict(t=10.8, x=1.05, y=.5, yaw=0), dict(t=20.8, x=2.1, y=.5, yaw=0)]
    v = ev.check_flight(good, gt)
    assert v['pass'] and v['worst_hover_cm'] == pytest.approx(10.0, abs=1e-4)
    gt_bad = [dict(t=10.8, x=1.05, y=.5, yaw=0), dict(t=20.8, x=2.2, y=.5, yaw=0)]
    assert not ev.check_flight(good, gt_bad)['pass']
    jumpy = good + [row(30, 3.0, .5, guess=(2.6, .5, 0), phase=6)]
    v = ev.check_flight(jumpy, gt)
    assert not v['pass'] and v['max_accepted_jump_m'] == pytest.approx(.4)
    assert not ev.check_flight(good, [])['pass']          # no ground truth: cannot pass


def write_fake_run(root, method, name, rows, gt, summary):
    d = root / method / name
    d.mkdir(parents=True)
    cols = sorted({k for r in rows for k in r})
    with open(d / 'records.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    with open(d / 'ground_truth.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['t', 'x', 'y', 'yaw'])
        w.writeheader()
        w.writerows(gt)
    import json
    (d / 'summary.json').write_text(json.dumps(summary))
    return d


def test_table_rows(tmp_path):
    summary = dict(ram=dict(internal_used_peak=150000, psram_used_peak=1300000))
    manifest = [['method', 'run', 'ev']]
    for m in ('ndt', 'icp', 'mcl', 'amcl'):
        for i, (ev_on, drift) in enumerate((('off', 6.), ('on', 1.), ('on', 2.))):
            rows, gt = [], []
            for lap in range(1, 5):
                c = (lap - 1) * 4 + 1
                t0 = 20. * lap
                rows += [row(t0 + .4 * k, 1.0, .5, corner=c, ekf=(1.0, .5, 0), match_us=8000 + k) for k in range(5)]
                gt.append(dict(t=t0 + .8, x=1.0 - drift * (t0 + .8) / 60 / 100, y=.5, yaw=0))
            write_fake_run(tmp_path, m, f'{m}_run{i}', rows, gt, summary)
            manifest.append([m, f'{m}_run{i}', ev_on])
    with open(tmp_path / 'runs.csv', 'w', newline='') as f:
        csv.writer(f).writerows(manifest)
    table, series = ev.results_table(tmp_path, tmp_path / 'runs.csv')
    assert [r['row'] for r in table] == ['ICP', 'NDT', 'MCL', 'AMCL', 'odometry only']
    ndt = table[1]
    assert ndt['flights'] == 2 and ndt['hovers'] == 8
    assert ndt['drift_cm_per_min'] == pytest.approx(1.5, abs=.01)    # mean of 1 and 2 (pooled fit)
    assert ndt['accepted_pct'] == pytest.approx(100.)
    assert ndt['scan_ms_median'] == pytest.approx(8.002)
    assert ndt['internal_kb'] == pytest.approx(150000 / 1024)
    odo = table[4]
    assert odo['flights'] == 4 and odo['drift_cm_per_min'] == pytest.approx(6., abs=.01)
    assert odo['accepted_pct'] is None and odo['scan_ms_median'] is None
    assert set(series) == {'ICP', 'NDT', 'MCL', 'AMCL', 'odometry only'}
