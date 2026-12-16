"""ctypes wrapper of the C merge (components/teammerge) built by sim/CMakeLists.txt."""
from __future__ import annotations

import ctypes as C
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
_LIB = HERE / 'build' / ('libtmsim.dylib' if sys.platform == 'darwin' else 'libtmsim.so')
_F = np.ctypeslib.ndpointer(np.float32, flags='C')
_S = np.ctypeslib.ndpointer(np.int16, flags='C')

# ESP32-S3 ICP time from counted distance checks, fitted to logged flight
# passes (runs 18-40, leave-one-out median error 12 %, worst 36 %)
MS_PER_MILLION_CHECKS = 192.4
MS_PER_MATCH = 15.3
REJECTS = ('non-finite', 'too few points', 'single wall', 'too few matches', 'unobservable',
           'not converged', 'low overlap', 'high rmse')


def load():
    if not _LIB.exists():
        raise FileNotFoundError(f'{_LIB} missing: cmake -S {HERE} -B {HERE}/build && cmake --build {HERE}/build')
    L = C.CDLL(str(_LIB))
    L.tmx_geometry.argtypes = [_F, C.c_float, C.c_int]
    L.tmx_create.argtypes = [C.c_int] * 4
    L.tmx_create.restype = C.c_void_p
    L.tmx_destroy.argtypes = [C.c_void_p]
    L.tmx_add.argtypes = [C.c_void_p, C.c_int, _F, _S, _F, C.c_float]
    L.tmx_refine.argtypes = [C.c_void_p]
    L.tmx_matches.argtypes = [C.c_void_p, C.c_int, _F, C.c_int]
    L.tmx_reset.argtypes = [C.c_void_p, C.c_int]
    L.tmx_placed.argtypes = [C.c_void_p, C.c_int, C.c_int, _F]
    L.tmx_points.argtypes = [C.c_void_p, C.c_int, C.c_int, _F]
    L.tmx_scan_points.argtypes = [_F, _S, _F, _F]
    L.tmx_stats.argtypes = [C.c_void_p, np.ctypeslib.ndpointer(np.float64, flags='C')]
    L.tmx_map.argtypes = [C.c_void_p, np.ctypeslib.ndpointer(np.int8, flags='C'), C.c_int, _F]
    return L


class Merge:
    """One drone's merge. Poses NED (north, east, yaw clockwise)."""

    def __init__(self, lib, self_id, match=True, smooth=True, own_new=True):
        self.L = lib
        self.h = lib.tmx_create(self_id, int(match), int(smooth), int(own_new))
        if not self.h:
            raise MemoryError('tm_create failed')

    def __del__(self):
        if getattr(self, 'h', None):
            self.L.tmx_destroy(self.h)
            self.h = None

    def add(self, drone, pose, dists, frames, t):
        return self.L.tmx_add(self.h, drone, np.asarray(pose, np.float32), np.ascontiguousarray(dists, np.int16),
                              np.ascontiguousarray(frames, np.float32), float(t))

    def refine(self, calls=None):
        """Spare-time matching; default: as many calls as the drone makes per keyframe"""
        for _ in range(self.L.tmx_refine_per_keyframe() if calls is None else calls):
            self.L.tmx_refine(self.h)

    def matches(self, drone):
        """Rows of teammate keyframe, own keyframe, and the match (x, y, yaw in my keyframe's frame)"""
        out = np.zeros((1024, 5), np.float32)
        return out[:self.L.tmx_matches(self.h, drone, out, 1024)]

    def reset(self, drone):
        self.L.tmx_reset(self.h, drone)

    def placed(self, drone, k):
        out = np.zeros(3, np.float32)
        return out if self.L.tmx_placed(self.h, drone, k, out) else None

    def points(self, drone, k):
        out = np.zeros(640, np.float32)
        n = self.L.tmx_points(self.h, drone, k, out)
        return out[:2 * n].reshape(-1, 2).astype(float)

    def stats(self):
        o = np.zeros(17)
        self.L.tmx_stats(self.h, o)
        keys = ('tried', 'icp_ok', 'too_far', 'gated', 'used', 'solves', 'icp_us', 'solve_us', 'checks')
        out = dict(zip(keys, o))
        out['rejects'] = dict(zip(REJECTS, o[9:]))
        return out

    def grid(self):
        info = np.zeros(5, np.float32)
        n = self.L.tmx_map(self.h, np.zeros(1, np.int8), 0, info)
        buf = np.zeros(n, np.int8)
        self.L.tmx_map(self.h, buf, n, info)
        return buf.reshape(int(info[0]), int(info[1])), float(info[2]), (float(info[3]), float(info[4]))


def chip_ms(checks, matches):
    return MS_PER_MILLION_CHECKS * checks / 1e6 + MS_PER_MATCH * matches
