"""Map blobs for onboard localisation (components/localisation/map_loader.c).

All blobs are little-endian and in PX4 NED: x = north, y = east (metres).
Header (40 bytes):
  char  magic[4] = "LOCM"
  u16   version  = 1
  u16   kind       1 = NDT, 2 = ICP, 3 = likelihood field
  f32   res        NDT cell / ICP bucket / field cell size (m)
  f32   x0, y0     grid origin: cell (i, j) covers [x0 + i*res, x0 + (i+1)*res) ...
  u16   w, h       grid size (i < w along x, j < h along y), index = j*w + i
  u32   count      NDT cells / ICP points / 0 for a field
  f32   sigma      field Gaussian sigma (m), 0 otherwise
  u32   payload_len
  u32   crc32      zlib CRC-32 of the payload
Payloads:
  NDT  : count x {f32 mean_x, mean_y, info_xx, info_xy, info_yy}, then 4 grids
         (shifts (0,0), (.5,0), (0,.5), (.5,.5) cells) of w*h i16 cell index
         (-1 = empty). Grid k cell (i, j) covers x0 + (i + sx_k)*res ...
  ICP  : count x {f32 px, py, nx, ny} sorted by bucket (normal 0,0 = no line
         fit, never matched), then w*h+1 u32 bucket start offsets.
  FIELD: w*h u8, 255*exp(-d^2 / 2 sigma^2), d = distance to the nearest map point.
"""
from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

import localise_offline as lo

MAGIC = b'LOCM'
VERSION = 1
KIND_NDT, KIND_ICP, KIND_FIELD = 1, 2, 3
HEADER = struct.Struct('<4sHHfffHHIfII')
NDT_SHIFTS = ((0., 0.), (.5, 0.), (0., .5), (.5, .5))
assert HEADER.size == 40


# --- frames -------------------------------------------------------------------

def enu_to_ned_points(p):
    p = np.asarray(p, float)
    return p[:, ::-1].copy()


def enu_to_ned_pose(p):
    p = np.asarray(p, float)
    return np.array([p[1], p[0], lo.wrap(math.pi / 2 - p[2])])


def flu_to_frd(p):
    """Body (forward, left) -> (forward, right)."""
    p = np.asarray(p, float)
    return np.c_[p[:, 0], -p[:, 1]]


# --- writing -------------------------------------------------------------------

def _pack(kind, res, x0, y0, w, h, count, payload: bytes, sigma=0.) -> bytes:
    return HEADER.pack(MAGIC, VERSION, kind, res, x0, y0, w, h, count, sigma,
                       len(payload), zlib.crc32(payload) & 0xFFFFFFFF) + payload


def _origin(points, res, margin_cells=1):
    lo_ = np.floor(points.min(axis=0) / res) * res - margin_cells * res
    hi = points.max(axis=0)
    w, h = (np.floor((hi - lo_) / res).astype(int) + 1 + margin_cells)
    return float(lo_[0]), float(lo_[1]), int(w), int(h)


def build_ndt(points, cell=.5, min_points=4) -> bytes:
    points = np.asarray(points, float).reshape(-1, 2)
    ndt = lo.NDTMap(points, cell=cell, min_points=min_points)
    if len(points):
        x0, y0, w, h = _origin(points, cell)
    else:
        x0 = y0 = 0.
        w = h = 1
    cells, grids = [], np.full((4, h, w), -1, np.int16)
    for k, (off, grid) in enumerate(ndt.grids):
        for (kx, ky), (mean, info) in grid.items():
            # Python keys are floor((p - off) / cell) with origin 0; x0 is a multiple of cell
            i, j = kx - round(x0 / cell), ky - round(y0 / cell)
            if not (0 <= i < w and 0 <= j < h):
                continue
            grids[k, j, i] = len(cells)
            cells.append((mean[0], mean[1], info[0, 0], info[0, 1], info[1, 1]))
    assert len(cells) < 32767
    payload = np.asarray(cells, '<f4').reshape(-1, 5).tobytes() + grids.astype('<i2').tobytes()
    return _pack(KIND_NDT, cell, x0, y0, w, h, len(cells), payload)


def build_icp(points, bucket=.25, radius=.35, max_ratio=.2) -> bytes:
    points = np.asarray(points, float).reshape(-1, 2)
    lm = lo.LineMap(points, radius=radius, max_ratio=max_ratio)
    normals = np.where(lm.valid[:, None], lm.normals, 0.)
    x0, y0, w, h = _origin(points, bucket)
    i = np.floor((points[:, 0] - x0) / bucket).astype(int)
    j = np.floor((points[:, 1] - y0) / bucket).astype(int)
    b = j * w + i
    order = np.argsort(b, kind='stable')
    rows = np.c_[points, normals][order]
    starts = np.searchsorted(b[order], np.arange(w * h + 1)).astype('<u4')
    payload = rows.astype('<f4').tobytes() + starts.tobytes()
    return _pack(KIND_ICP, bucket, x0, y0, w, h, len(points), payload)


def build_field(points, res=.1, sigma=.1, margin=.5) -> bytes:
    points = np.asarray(points, float).reshape(-1, 2)
    m = int(math.ceil(margin / res))
    x0, y0, w, h = _origin(points, res, margin_cells=m)
    cx = x0 + (np.arange(w) + .5) * res
    cy = y0 + (np.arange(h) + .5) * res
    gx, gy = np.meshgrid(cx, cy)
    d, _ = cKDTree(points).query(np.c_[gx.ravel(), gy.ravel()])
    v = np.where(d < margin, 255 * np.exp(-.5 * (d / sigma) ** 2), 0)
    field = np.round(v).astype(np.uint8).reshape(h, w)
    return _pack(KIND_FIELD, res, x0, y0, w, h, 0, field.tobytes(), sigma=sigma)


# --- reading -------------------------------------------------------------------

@dataclass
class Blob:
    kind: int
    res: float
    x0: float
    y0: float
    w: int
    h: int
    sigma: float
    cells: np.ndarray | None = None    # NDT (n, 5)
    grids: np.ndarray | None = None    # NDT (4, h, w)
    points: np.ndarray | None = None   # ICP (n, 4)
    starts: np.ndarray | None = None   # ICP (h*w + 1,)
    field: np.ndarray | None = None    # FIELD (h, w)


def read(blob: bytes) -> Blob:
    if len(blob) < HEADER.size:
        raise ValueError('blob shorter than its header')
    magic, ver, kind, res, x0, y0, w, h, count, sigma, plen, crc = HEADER.unpack_from(blob)
    payload = blob[HEADER.size:]
    if magic != MAGIC or ver != VERSION:
        raise ValueError('not a version-1 LOCM blob')
    if plen != len(payload):
        raise ValueError('payload length mismatch')
    if zlib.crc32(payload) & 0xFFFFFFFF != crc:
        raise ValueError('crc mismatch')
    b = Blob(kind, res, x0, y0, w, h, sigma)
    if kind == KIND_NDT:
        b.cells = np.frombuffer(payload, '<f4', count * 5).reshape(count, 5)
        b.grids = np.frombuffer(payload, '<i2', 4 * w * h, count * 20).reshape(4, h, w)
    elif kind == KIND_ICP:
        b.points = np.frombuffer(payload, '<f4', count * 4).reshape(count, 4)
        b.starts = np.frombuffer(payload, '<u4', w * h + 1, count * 16)
    elif kind == KIND_FIELD:
        b.field = np.frombuffer(payload, np.uint8, w * h).reshape(h, w)
    else:
        raise ValueError(f'unknown kind {kind}')
    return b
