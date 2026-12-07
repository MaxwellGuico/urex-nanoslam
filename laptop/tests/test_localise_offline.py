"""Synthetic tests for localise_offline.py: a simulated large room (walls plus
furniture), a 3 x 5 m rectangle, and an 8-sensor ToF ring limited to 2.5 m."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import localise_offline as lo  # noqa: E402

# Room 6.3 x 8 m with lockers/shelves along the east side and a box near the south-west
SEGMENTS = [((0, 0), (6.3, 0)), ((6.3, 0), (6.3, 8)), ((6.3, 8), (0, 8)), ((0, 8), (0, 0)),
            ((5.6, 1.0), (5.6, 2.6)), ((5.6, 2.6), (6.3, 2.6)), ((5.6, 1.0), (6.3, 1.0)),
            ((5.4, 4.5), (5.4, 6.5)), ((5.4, 6.5), (6.3, 6.5)), ((5.4, 4.5), (6.3, 4.5)),
            ((0.0, 3.0), (0.6, 3.0)), ((0.6, 3.0), (0.6, 3.8)), ((0.6, 3.8), (0.0, 3.8))]


def raycast(origin, angle, max_range=2.5, min_range=.3):
    o, d = np.asarray(origin, float), np.array([math.cos(angle), math.sin(angle)])
    best = None
    for a, b in SEGMENTS:
        a, b = np.asarray(a, float), np.asarray(b, float)
        e = b - a
        den = d[0] * -e[1] - d[1] * -e[0]
        if abs(den) < 1e-12:
            continue
        r = a - o
        t = (r[0] * -e[1] - r[1] * -e[0]) / den
        u = (d[0] * r[1] - d[1] * r[0]) / den
        if t > 0 and 0 <= u <= 1 and (best is None or t < best):
            best = t
    if best is None or not (min_range <= best <= max_range):
        return None
    return best


def ring_scan(pose, rng, noise=.01):
    """Body-frame (forward, left) points of one 8 x 8-column ring snapshot."""
    pts = []
    for s in range(8):
        for c in range(8):
            a = -s * math.pi / 4 + (c - 3.5) * (math.pi / 4) / 8
            r = raycast(pose[:2], pose[2] + a)
            if r is not None:
                r += rng.normal(0, noise)
                pts.append((r * math.cos(a), r * math.sin(a)))
    return np.array(pts).reshape(-1, 2)


def rectangle_path(n=58, start=(3.15, 1.5)):
    """Closed 3 x 5 m rectangle, nose north, starting at the bottom centre."""
    x0, y0 = start[0] - 1.5, start[1]
    corners = [(start[0], y0), (x0 + 3, y0), (x0 + 3, y0 + 5), (x0, y0 + 5), (x0, y0), (start[0], y0)]
    seg = [np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(corners, corners[1:])]
    s = np.linspace(0, sum(seg), n)
    out = []
    for d in s:
        for (a, b), L in zip(zip(corners, corners[1:]), seg):
            if d <= L + 1e-9:
                f = d / L
                out.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), math.pi / 2))
                break
            d -= L
    return np.array(out)


def make_flight(rng, truth, raw):
    scans = [ring_scan(p, rng) for p in truth]
    return lo.Flight(scans, np.asarray(raw), np.asarray(truth), name='sim')


def drifted_odometry(truth, frame_yaw_deg, offset, drift_per_node=(.006, -.004), yaw_drift_deg=.01):
    """What PX4 would report: an arbitrary frame (yaw + offset) plus slow drift."""
    frame = np.r_[offset, math.radians(frame_yaw_deg)]
    out = []
    for k, p in enumerate(truth):
        drifted = np.r_[p[:2] + np.asarray(drift_per_node) * k, p[2] + math.radians(yaw_drift_deg) * k]
        out.append(lo.compose(frame, drifted))
    return np.array(out)


@pytest.fixture(scope='module')
def flights():
    rng = np.random.default_rng(3)
    truth_map = rectangle_path()
    map_flight = make_flight(rng, truth_map, truth_map)
    # Second flight: same start box but 5 cm / 4 deg off, shifted PX4 frame, drifting odometry
    truth_q = rectangle_path(n=50)
    truth_q = np.array([lo.compose(np.r_[.05, -.04, math.radians(-2)], p) for p in truth_q])
    truth_q[:, 2] += math.radians(4)
    raw_q = drifted_odometry(truth_q, frame_yaw_deg=7.2, offset=(77., -12.))
    query = make_flight(rng, truth_q, raw_q)
    return map_flight, query, truth_q


def pos_err(poses, truth):
    return np.linalg.norm(poses[:, :2] - truth[:, :2], axis=1)


def test_scans_look_like_the_real_ring(flights):
    map_flight, _, _ = flights
    sizes = [len(s) for s in map_flight.scans]
    assert 10 < np.median(sizes) < 64   # most beams see nothing within 2.5 m


@pytest.mark.parametrize('method', ['ndt', 'icp'])
def test_localises_drifting_flight_against_map(flights, method):
    map_flight, query, truth = flights
    res = lo.localise(map_flight, query, method)
    err, raw_err = pos_err(res.poses, truth), pos_err(res.initial_only, truth)
    accepted = sum(s['accepted'] for s in res.status)
    assert raw_err[-1] > .3                         # odometry alone drifts away
    assert accepted >= .5 * len(res.status)
    assert np.median(err) < .08
    # ICP is the baseline: in this seed it takes one wrong match beside the
    # south-west box at node 37 and ends ~0.4 m off. NDT must not.
    assert err.max() < (.25 if method == 'ndt' else .6)
    yaw_err = np.abs(np.degrees(lo.wrap(res.poses[:, 2] - truth[:, 2])))
    assert np.median(yaw_err) < 1.5


def test_initial_alignment_recovers_frame_yaw(flights):
    map_flight, query, truth = flights
    tree = lo.cKDTree(lo.map_points(map_flight))
    T, info = lo.initial_alignment(map_flight, query, tree)
    first = lo.compose(T, query.raw[0])
    assert np.linalg.norm(first[:2] - truth[0, :2]) < .15
    assert abs(math.degrees(lo.wrap(first[2] - truth[0, 2]))) < 2.
    assert info['score'] > .5


def test_ndt_map_is_small_enough_for_the_esp(flights):
    map_flight, _, _ = flights
    ndt = lo.NDTMap(lo.map_points(map_flight), cell=.5)
    assert 0 < ndt.bytes_estimate() < 16 * 1024


def test_single_wall_scan_is_not_trusted():
    rng = np.random.default_rng(0)
    wall = np.column_stack([np.linspace(-2, 2, 200), np.full(200, 1.)])
    flight = lo.Flight([wall], np.zeros((1, 3)), np.zeros((1, 3)))
    scan = np.column_stack([np.linspace(-1, 1, 30), np.full(30, 1.) + rng.normal(0, .005, 30)])
    query = lo.Flight([scan], np.array([[.2, 0, 0]]), np.zeros((1, 3)))
    for method in ('ndt', 'icp'):
        res = lo.localise(flight, query, method, init_T=np.zeros(3))
        assert not res.status[0]['accepted']
        assert res.status[0]['reason'] in ('unobservable', 'not_converged')


def test_cli_round_trip(tmp_path, flights):
    map_flight, query, _ = flights

    def save(f, path):
        pts = np.vstack([s for s in f.scans if len(s)])
        ids = np.concatenate([np.full(len(s), k) for k, s in enumerate(f.scans)])
        np.savez(path, points=pts, scan_ids=ids, raw_poses=f.raw, optimized_poses=f.optimised)

    save(map_flight, tmp_path / 'map.npz')
    save(query, tmp_path / 'query.npz')
    out = tmp_path / 'out'
    assert lo.main([str(tmp_path / 'map.npz'), str(tmp_path / 'query.npz'), '--output', str(out),
                    '--no-plot']) == 0
    assert (out / 'summary.json').exists() and (out / 'trajectory_ndt.csv').exists()
