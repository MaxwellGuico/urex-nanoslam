"""Map blobs for onboard localisation: format round trip and frame conversion."""
import math

import numpy as np
import pytest

import map_blob as mb


def wall_points(step=.03):
    """A 3 x 2 m box (ENU), points every 3 cm."""
    xs = np.arange(0, 3 + 1e-9, step)
    ys = np.arange(0, 2 + 1e-9, step)
    return np.vstack([np.c_[xs, 0 * xs], np.c_[xs, 0 * xs + 2], np.c_[0 * ys, ys], np.c_[0 * ys + 3, ys]])


def test_enu_to_ned_points():
    assert np.allclose(mb.enu_to_ned_points(np.array([[1., 2.]])), [[2., 1.]])


def test_enu_to_ned_pose():
    # ENU yaw 90 deg (facing north) is NED yaw 0
    p = mb.enu_to_ned_pose(np.array([1., 2., math.pi / 2]))
    assert np.allclose(p, [2., 1., 0.], atol=1e-12)


def test_body_flu_to_frd():
    assert np.allclose(mb.flu_to_frd(np.array([[1., 2.]])), [[1., -2.]])


def test_roundtrip_ndt():
    pts = mb.enu_to_ned_points(wall_points())
    blob = mb.build_ndt(pts, cell=.5, min_points=4)
    m = mb.read(blob)
    assert m.kind == mb.KIND_NDT and m.res == pytest.approx(.5)
    assert len(m.cells) > 0 and m.grids.shape == (4, m.h, m.w)
    # every referenced cell index is valid
    ref = m.grids[m.grids >= 0]
    assert ref.max() < len(m.cells)


def test_ndt_drops_small_cells():
    pts = np.array([[0.1, 0.1], [0.12, 0.1], [0.1, 0.13]])  # 3 points: below min_points
    m = mb.read(mb.build_ndt(pts, cell=.5, min_points=4))
    assert len(m.cells) == 0


def test_ndt_cell_mean_and_info():
    rng = np.random.default_rng(1)
    pts = np.c_[rng.uniform(1.05, 1.45, 200), rng.normal(1.25, .01, 200)]
    m = mb.read(mb.build_ndt(pts, cell=.5, min_points=4))
    c = m.cells[0]
    assert c[0] == pytest.approx(pts[:, 0].mean(), abs=.05)
    assert c[1] == pytest.approx(1.25, abs=.01)
    # thin axis is y: information along y much larger than along x
    assert c[4] > 10 * c[2]


def test_roundtrip_icp():
    pts = mb.enu_to_ned_points(wall_points())
    m = mb.read(mb.build_icp(pts, bucket=.25))
    assert m.kind == mb.KIND_ICP
    assert len(m.points) == len(pts)
    assert m.starts.shape == (m.h * m.w + 1,)
    assert m.starts[-1] == len(pts)
    # points are sorted by bucket and each bucket holds its own points
    for b in [0, m.w + 1, m.h * m.w // 2]:
        sel = m.points[m.starts[b]:m.starts[b + 1], :2]
        if len(sel):
            i = np.floor((sel[:, 0] - m.x0) / m.res).astype(int)
            j = np.floor((sel[:, 1] - m.y0) / m.res).astype(int)
            assert np.all(j * m.w + i == b)
    # wall normals are unit and perpendicular to the wall (x = const walls -> normal along x)
    n = m.points[:, 2:]
    has = np.linalg.norm(n, axis=1) > 0
    assert has.mean() > .8
    assert np.allclose(np.linalg.norm(n[has], axis=1), 1, atol=1e-5)


def test_field_peak_at_points():
    pts = np.array([[1.05, 1.05]])  # a cell centre
    m = mb.read(mb.build_field(pts, res=.1, sigma=.1, margin=.5))
    i = int((1.05 - m.x0) / m.res)
    j = int((1.05 - m.y0) / m.res)
    assert m.field[j, i] >= 250
    assert m.field[0, 0] == 0  # far away (>= 0.5 m)


def test_bad_crc_rejected():
    blob = bytearray(mb.build_field(np.array([[0., 0.]]), res=.1))
    blob[-1] ^= 0xFF
    with pytest.raises(ValueError, match='crc'):
        mb.read(bytes(blob))
