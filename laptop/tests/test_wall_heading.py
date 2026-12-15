"""Wall-direction heading reference (laptop/localisation/wall_heading.py): the
segment cases of the C host tests (components/localisation/tests) must give the
same directions here."""
import csv
import math
import sys
from pathlib import Path

import pytest

LAPTOP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAPTOP / 'localisation'))
import wall_heading as wh  # noqa: E402

COL = [math.pi / 8 - math.pi / 64 - c * math.pi / 32 for c in range(8)]


def frame_row(t_us, sensor, depth_mm):
    row = {'frame_reference_px4_us': str(t_us), 'sensor': str(sensor)}
    for z in range(64):
        r, c = divmod(z, 8)
        d = depth_mm[c] if 2 <= r < 6 else 0
        row[f'distance_mm_{z:02}'] = str(int(round(d)) if d else 30)
        row[f'status_{z:02}'] = '5' if d and 2 <= r < 6 else '255'
    return row


def write_tof(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def wrap180(a):
    return (a + 90.0) % 180.0 - 90.0


def test_segment_matches_c_cases(tmp_path):
    t20 = math.tan(math.radians(20))
    slanted = [1500 / (1 - math.tan(a) * t20) for a in COL]
    rows = [
        frame_row(1_000_000, 1, [1500] * 8),                                  # face-on, front sensor (0 deg)
        frame_row(2_000_000, 1, [0] * 8),                                     # blind: no segment
        frame_row(3_000_000, 1, [1180, 1180] + [1530] * 6),                   # block in front of the wall
        frame_row(4_000_000, 1, slanted),                                     # wall at 20 deg, recedes right
        frame_row(5_000_000, 0, slanted),                                     # same, sensor 0 = 45 deg cw
    ]
    write_tof(tmp_path / 'tof.csv', rows)
    segs = wh.segments(tmp_path / 'tof.csv', [0.0] * 8)
    by_t = {round(s[0]): s for s in segs}
    assert set(by_t) == {1, 3, 4, 5}
    assert abs(wrap180(by_t[1][1] - 90.0)) < 0.5 and abs(by_t[1][4] - 1.537) < 0.005
    assert abs(wrap180(by_t[3][1] - 90.0)) < 1.0
    assert abs(wrap180(by_t[4][1] - 70.0)) < 0.5
    assert abs(wrap180(by_t[5][1] - 115.0)) < 0.5


def test_sensor_calibration_added(tmp_path):
    write_tof(tmp_path / 'tof.csv', [frame_row(1_000_000, 1, [1500] * 8)])
    segs = wh.segments(tmp_path / 'tof.csv', wh.SENSOR_CAL_DEG)
    assert abs(wrap180(segs[0][1] - (90.0 + wh.SENSOR_CAL_DEG[1]))) < 0.5
    assert wh.SENSOR_CAL_DEG == pytest.approx([3.66, 3.80, 3.13, 2.51, 3.53, 3.25, 1.12, 2.91])
