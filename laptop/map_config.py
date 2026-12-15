"""Map settings shared with the firmware: reads config/map_config.h.

That header is the one place to change the map resolution (MAP_RES_M). The
laptop tools use it for their --resolution default.
"""
from __future__ import annotations

import re
from pathlib import Path

HEADER = Path(__file__).resolve().parent.parent / 'config' / 'map_config.h'
_DEFINE = re.compile(r'^\s*#define\s+(MAP_[A-Z0-9_]+)\s+\(?\s*(-?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?)[fF]?\s*\)?\s*(?:/\*.*)?$')


def read_defines(path: Path = HEADER) -> dict[str, float]:
    """Numeric '#define MAP_... value' lines of the header."""
    out = {}
    for line in path.read_text().splitlines():
        m = _DEFINE.match(line)
        if m:
            out[m.group(1)] = float(m.group(2))
    return out


_VALUES = read_defines()
MAP_RES_M: float = _VALUES['MAP_RES_M']
