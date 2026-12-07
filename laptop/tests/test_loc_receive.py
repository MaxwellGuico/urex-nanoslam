"""Localisation log receiver: packet round trip, gaps, hover detection."""
import csv
import json

import numpy as np

import loc_protocol as lp
import loc_receive as rx

RUN = 4242


def make_upload(n=6, phases=None, corners=None):
    total = n + 2
    pk = [lp.pack_summary(RUN, total, method='ndt', map_file='run11_ndt.bin', record_count=n,
                          sensor_yaw_rad=[-k * .785 for k in range(8)], sensor_offset_m=.037,
                          internal_total=300000, internal_free_min=100000, psram_total=8 << 20,
                          psram_free_min=6 << 20, map_bytes=8360, log_bytes=1230000, static_bytes=17000)]
    for k in range(n):
        rec = dict(t_us=1_000_000 + 400_000 * k, x=.1 * k, y=-.2, yaw=.05, ekf_x=.1 * k + .01, ekf_y=-.21,
                   score=.8, n=120, matched=100, status=0,
                   flags=lp.ARMED | (lp.ACCEPT | lp.SENT if k % 3 else 0),
                   match_us=9000 + 100 * k, latency_us=12000,
                   phase=(phases or [lp.PHASE_DWELL] * n)[k], corner=(corners or [0] * n)[k])
        frames = [(0.01 * f, 0., 0., [[500 + d * 10 + c for c in range(8)] for d in range(8)]) for f in range(5)]
        pk.append(lp.pack_record(RUN, k + 1, total, k, rec, frames))
    pk.append(lp.pack_end(RUN, total, n))
    return pk


def test_receive_roundtrip(tmp_path):
    col = rx.Collector(tmp_path)
    for p in make_upload():
        col.feed(p)
    [out] = col.poll_idle(force=True)
    assert out.parent.name == 'ndt' and out.name.startswith('ndt_run1_')
    rows = list(csv.DictReader(open(out / 'records.csv')))
    assert len(rows) == 6
    assert float(rows[2]['x']) == np.float32(.2)
    assert [int(r['accept']) for r in rows] == [0, 1, 1, 0, 1, 1]
    s = json.loads((out / 'summary.json').read_text())
    assert s['complete'] and s['method'] == 'ndt' and s['scans'] == 6
    assert abs(s['accepted_pct'] - 100 * 4 / 6) < 1e-9
    assert s['scan_us_median'] == 9250
    assert s['ram']['internal_used_peak'] == 200000 and s['ram']['map_bytes_psram'] == 8360
    scans = np.load(out / 'scans.npz')
    assert scans['dists_mm'].shape == (6, 5, 8, 8)
    assert scans['dists_mm'][0, 0, 2, 3] == 523
    assert np.isclose(scans['frame_motion'][0, 4, 0], .04)


def test_receive_with_gaps(tmp_path):
    """Record 3 lost in every repeat; the run is still written, gap reported."""
    col = rx.Collector(tmp_path)
    for p in make_upload():
        if lp.parse_header(p)['index'] == 4:   # record seq 3
            continue
        col.feed(p)
    [out] = col.poll_idle(force=True)
    s = json.loads((out / 'summary.json').read_text())
    assert s['missing'] == 1 and not s['complete'] and s['scans'] == 5


def test_receive_repeats_deduplicated(tmp_path):
    col = rx.Collector(tmp_path)
    for p in make_upload() * 3:
        col.feed(p)
    [out] = col.poll_idle(force=True)
    assert len(list(csv.DictReader(open(out / 'records.csv')))) == 6


def test_replay_matches_live(tmp_path):
    col = rx.Collector(tmp_path / 'a')
    for p in make_upload():
        col.feed(p)
    [out] = col.poll_idle(force=True)
    [again] = rx.replay(out / 'packets.bin', rx.Collector(tmp_path / 'b'))
    assert (out / 'records.csv').read_text() == (again / 'records.csv').read_text()


def test_hover_detection_and_ground_truth_template(tmp_path):
    D, L = lp.PHASE_DWELL, 6
    phases = [D, D, L, D, D, L, D, D]
    corners = [0, 0, 1, 1, 1, 2, 5, 5]
    col = rx.Collector(tmp_path)
    for p in make_upload(8, phases, corners):
        col.feed(p)
    [out] = col.poll_idle(force=True)
    hov = list(csv.DictReader(open(out / 'hovers.csv')))
    assert [(h['lap'], h['corner']) for h in hov] == [('0', '0'), ('1', '1'), ('2', '1')]
    gt = list(csv.DictReader(open(out / 'ground_truth.csv')))
    assert list(gt[0].keys())[:4] == ['t', 'x', 'y', 'yaw']
    assert len(gt) == 3 and gt[1]['x'] == ''
    assert abs(float(gt[1]['t']) - 1.4) < 1e-6     # mid of 1.2 .. 1.6 s


def test_malformed_datagrams_do_not_crash(tmp_path):
    """A stray or truncated packet on the port must not stop the receiver and lose the flight."""
    col = rx.Collector(tmp_path)
    pk = make_upload()
    col.feed(pk[2][:30])                                   # truncated record
    col.feed(lp.pack_header(lp.PKT_SUMMARY, RUN, 0, 8))    # summary header with no body
    col.feed(b'\xff' * 3)
    for p in pk:
        col.feed(p)
    [out] = col.poll_idle(force=True)
    assert json.loads((out / 'summary.json').read_text())['complete']
