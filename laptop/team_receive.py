#!/usr/bin/env python3
"""Watch and record the drones' onboard map merge (main/team_task.c).

  python3 laptop/team_receive.py                    leave running during a test, Ctrl-C to stop
  python3 laptop/team_receive.py --replay results/team/<time>/packets.bin

Prints one line per drone every 2 s. On Ctrl-C it writes report.txt and one
map picture per drone into results/team/<time>/. If sim/build has been built,
the report also merges the same keyframes on this laptop and compares.

Wire format: main/team_wire.h.
"""
from __future__ import annotations

import argparse
import math
import socket
import struct
import sys
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VERSION = 2
STATUS, EVENT, MAP = 0x30, 0x31, 0x32
HDR = struct.Struct('<BBBBI')
STATUS_S = struct.Struct('<I3H4B17I2H4B3I2H9f3f3f4B5f2I')
EVENT_S = struct.Struct('<HHBBHI3f3ff')
FRAME_S = struct.Struct('<3f64h')
MAP_S = struct.Struct('<IIIHHfff')
STATUS_SIZE, EVENT_SIZE = 206, 748
assert HDR.size + STATUS_S.size == STATUS_SIZE and HDR.size + EVENT_S.size + 5 * FRAME_S.size == EVENT_SIZE
SLOTS = 'ABC'
TESTS = ('off', 'waiting', 'running', 'PASS', 'FAIL')
# tm_head_state_t
HEADS = ('off', 'LIFT AND HOLD STILL', 'finding walls, hold still', 'on', 'no wall', 'too low', 'STOPPED')
HEAD_ON, HEAD_STOPPED = 3, 6
# Sensor directions and lens distance of the team build (main/tof_task.c)
SENSOR_YAW = np.radians([(45 * (1 - k)) % 360 for k in range(8)]).astype(np.float32)
SENSOR_OFFSET = 0.037
FIELDS = ('merge_avg_us', 'merge_max_us', 'tried', 'used', 'own_dropped', 'rx_dropped', 'tx', 'tx_failed',
          'resent', 'rx', 'rx_gap', 'slot_conflict', 'peer_restarts')

# Pass limits of the checklist
MAX_MERGE_MS, MIN_RAM, MAX_GAP_MS = 1500, 10000, 250
MAX_HEAD_DIFF_DEG = 3.0                # wall heading against PX4's, 10 s after it starts


def parse(d: bytes):
    """(type, drone_id, slot, run, payload) or None"""
    if len(d) < HDR.size:
        return None
    typ, ver, drone_id, slot, run = HDR.unpack_from(d)
    if ver != VERSION or slot > 2:
        return None
    if typ == STATUS and len(d) == STATUS_SIZE:
        v = list(STATUS_S.unpack_from(d, HDR.size))
        s = dict(uptime=v[0] / 1000, kf=v[1:4], alive=v[4], espnow=v[5], channel=v[6], test=v[7])
        s.update(zip(FIELDS, v[8:21]))
        s.update(zip(('ram', 'ram_min', 'psram', 'stack', 'px4_gap', 'tof_gap', 'tof_mask', 'armed', 'hold'), v[21:30]))
        s.update(map_ms=v[31], test_avg_us=v[32], test_max_us=v[33], test_mm=v[34], test_deg=v[35] / 1000,
                 corr=np.array(v[36:45]).reshape(3, 3), sigma=v[45:48], start=v[48:51],
                 head=v[51], head_refs=v[52], head_sends=v[53], head_deg=math.degrees(v[55]),
                 head_px4=math.degrees(v[56]), head_corr=v[57], head_ref=v[58:60], head_matched=v[60], head_seen=v[61])
        return typ, drone_id, slot, run, s
    if typ == EVENT and len(d) == EVENT_SIZE:
        v = EVENT_S.unpack_from(d, HDR.size)
        e = dict(seq=v[0], total=v[1], kind=v[2], drone=v[3], k=v[4], us=v[5], placed=v[6:9], pose=v[9:12], t=v[12])
        fr = [FRAME_S.unpack_from(d, HDR.size + EVENT_S.size + f * FRAME_S.size) for f in range(5)]
        e['frames'] = np.array([f[:3] for f in fr], np.float32)
        e['dists'] = np.array([f[3:] for f in fr], np.int16)
        return typ, drone_id, slot, run, e
    if typ == MAP and len(d) > HDR.size + MAP_S.size:
        seq, off, total, n, e, res, on, oe = MAP_S.unpack_from(d, HDR.size)
        return typ, drone_id, slot, run, dict(seq=seq, off=off, total=total, n=n, e=e, res=res, origin=(on, oe),
                                              cells=d[HDR.size + MAP_S.size:])
    return None


def turn(deg):
    """Angle in [-180, 180)"""
    return (deg + 180) % 360 - 180


def closest_sensor(dists):
    """(sensor, metres) with the shortest median distance in one keyframe, or None"""
    best = None
    for k in range(8):
        hits = dists.reshape(5, 8, 8)[:, k]
        hits = hits[hits > 0]            # negative = no measurement or nothing in range
        if len(hits) >= 5 and (best is None or np.median(hits) / 1000 < best[1]):
            best = k, float(np.median(hits)) / 1000
    return best


class Drone:
    """What one slot has reported"""

    def __init__(self, slot):
        self.slot, self.ids = slot, set()
        self.last, self.seen, self.run = None, 0.0, None
        self.events = defaultdict(dict)   # run -> seq -> event
        self.totals = defaultdict(int)
        self.pieces, self.map = {}, None
        self.closest = None               # of its newest own keyframe
        self.worst = dict(px4=0, tof=0, missing_tof=0, ram=1 << 30, merge=0, own_dropped=0, reboots=0, conflict=0)
        self.test = None
        self.head = dict(on=0, total=0, diff=[], refs=0, ref=(0, 0), stopped=False, since=None)

    def add(self, typ, drone_id, run, p, now):
        self.ids.add(drone_id)
        self.seen = now
        if typ == STATUS:
            if self.last and p['uptime'] < self.last['uptime'] - 5:
                self.worst['reboots'] += 1
            if not self.last or p['uptime'] >= self.last['uptime'] or p['uptime'] < self.last['uptime'] - 5:
                self.last, self.run = p, run
            w = self.worst
            w['ram'] = min(w['ram'], p['ram_min'])
            w['merge'] = max(w['merge'], p['merge_max_us'] / 1000)
            w['own_dropped'] = max(w['own_dropped'], p['own_dropped'])
            w['conflict'] = max(w['conflict'], p['slot_conflict'])
            if p['uptime'] > 15:          # sensors and PX4 link are up by then
                w['px4'] = max(w['px4'], p['px4_gap'])
                w['tof'] = max(w['tof'], p['tof_gap'])
                w['missing_tof'] |= ~p['tof_mask'] & 0xff
            if TESTS[min(p['test'], 4)] in ('PASS', 'FAIL'):
                self.test = p
            h = self.head
            if p['head']:
                h['total'] += 1
                h['stopped'] |= p['head'] == HEAD_STOPPED
                if p['head'] < HEAD_ON or p['head'] == HEAD_STOPPED:
                    h['since'] = None
                elif p['head'] == HEAD_ON:
                    h['on'] += 1
                    h['refs'], h['ref'] = p['head_refs'], p['head_ref']
                    h['since'] = p['uptime'] if h['since'] is None else h['since']
                    if p['uptime'] - h['since'] >= 10:
                        h['diff'].append(abs(turn(p['head_deg'] - p['head_px4'])))
        elif typ == EVENT:
            self.events[run].setdefault(p['seq'], p)
            if p['kind'] == 1 and p['drone'] == self.slot:
                self.closest = closest_sensor(p['dists'])
            self.totals[run] = max(self.totals[run], p['total'])
        elif typ == MAP:
            if self.pieces.get('seq') != p['seq']:
                self.pieces = dict(seq=p['seq'])
            self.pieces[p['off']] = p['cells']
            got = [self.pieces[k] for k in sorted(k for k in self.pieces if k != 'seq')]
            if sum(map(len, got)) == p['total'] == p['n'] * p['e']:
                self.map = (np.frombuffer(b''.join(got), np.int8).reshape(p['n'], p['e']), p['res'], p['origin'])

    def complete(self, run):
        """Events 0..n in order; None where one is missing"""
        return [self.events[run].get(i) for i in range(self.totals[run])]


def line(d: Drone, drones, now) -> str:
    s, name = d.last, SLOTS[d.slot]
    if s is None:
        return f'{name}: no status yet'
    if now - d.seen > 5:
        return f'{name}: SILENT for {now - d.seen:.0f} s'
    warn = []
    if len(d.ids) > 1 or s['slot_conflict']:
        warn.append('TWO DRONES USE THIS SLOT')
    if s['uptime'] > 15:
        if s['px4_gap'] > MAX_GAP_MS:
            warn.append('NO PX4' if s['px4_gap'] == 65535 else f"PX4 gap {s['px4_gap']} ms")
        if s['tof_mask'] != 0xff or s['tof_gap'] > MAX_GAP_MS:
            warn.append('ToF late: sensor ' + ','.join(str(i) for i in range(8) if not s['tof_mask'] >> i & 1))
    if s['ram_min'] < MIN_RAM:
        warn.append(f"LOW RAM {s['ram_min'] // 1000} KB")
    if s['espnow'] < 2:
        warn.append('RADIO OFF')
    if s['head'] == HEAD_STOPPED:
        warn.append('WALL HEADING STOPPED: disagrees with PX4')
    for o in drones.values():
        if o is not d and o.last and now - o.seen < 5 and not s['alive'] >> o.slot & 1:
            warn.append(f'does not hear {SLOTS[o.slot]}')
    state = (f"HOLD STILL {s['hold']} s" if s['hold'] else 'armed' if s['armed'] else 'recording')
    test = TESTS[min(s['test'], 4)]
    head = ''
    if s['head']:
        head = ' | wall heading ' + HEADS[min(s['head'], 6)]
        if s['head'] == HEAD_ON:
            head += f" ({s['head_refs']} walls, {turn(s['head_deg'] - s['head_px4']):+.1f} deg from PX4)"
    return (f"{name}: {state:16s} self-test {test:7s} keyframes " +
            ' '.join(f'{SLOTS[i]}{n}' for i, n in enumerate(s['kf'])) +
            f" | merge {s['merge_avg_us'] / 1000:.0f} ms, worst {s['merge_max_us'] / 1000:.0f} | matches {s['used']}/{s['tried']}"
            f" | repeats {s['resent']} | ch {s['channel']}{head} | closest " +
            ('sensor %d at %.2f m' % d.closest if d.closest else 'none') + (' | ' + '; '.join(warn) if warn else ' | ok'))


# ---- report --------------------------------------------------------------------

def load_merge():
    sys.path.insert(0, str(ROOT / 'sim'))
    try:
        import replay_flights
        import tm
        lib = tm.load()
        lib.tmx_reset
        lib.tmx_geometry(SENSOR_YAW, SENSOR_OFFSET, 8)
        return tm, lib, replay_flights.agree
    except (ImportError, OSError, AttributeError):
        return None


def remerge(tools, slot, events, **opt):
    """The same keyframes in the same order on this laptop; also the largest
    difference (m) from where the drone put each one when it arrived"""
    tm, lib, _ = tools
    m = tm.Merge(lib, slot, **opt)
    count, worst = [0, 0, 0], 0.0
    for e in events:
        if e['kind'] == 2:
            m.reset(e['drone'])
            count[e['drone']] = 0
            continue
        k = m.add(e['drone'], e['pose'], e['dists'], e['frames'], e['t'])
        count[e['drone']] = k + 1
        p = m.placed(e['drone'], k)
        worst = max(worst, math.hypot(p[0] - e['placed'][0], p[1] - e['placed'][1]))
        m.refine()
    return m, count, worst


def picture(path, d, merged):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 8))
    if d.map is not None:
        cells, res, (on, oe) = d.map
        lo = cells / 10.0
        img = np.where(lo > math.log(.65 / .35), 0.0, np.where(lo < math.log(.196 / .804), 1.0, 0.75))
        ax.imshow(img, origin='lower', cmap='gray', vmin=0, vmax=1,
                  extent=(oe, oe + cells.shape[1] * res, on, on + cells.shape[0] * res))
    if merged:
        m, count = merged
        for i, n in enumerate(count):
            if n:
                p = np.array([m.placed(i, k) for k in range(n)])
                ax.plot(p[:, 1], p[:, 0], '.-', color=('tab:blue', 'tab:orange', 'tab:green')[i],
                        label=f'drone {SLOTS[i]}' + (' (this one)' if i == d.slot else ''))
        ax.legend()
    ax.set(xlabel='east (m)', ylabel='north (m)', title=f'Merged map on drone {SLOTS[d.slot]}', aspect='equal')
    fig.savefig(path, dpi=130, bbox_inches='tight')
    plt.close(fig)


def report_heading(d, events, check, L):
    h, s = d.head, d.last
    if h['total']:
        check(h['on'] > 0 and not h['stopped'], 'wall heading stopped: it disagreed with PX4 by over 20 deg' if h['stopped'] else
              f"wall heading was on for {h['on']} of {h['total']} s" + ('' if h['on'] else ': lift the drone and hold it still for 5 s'))
        if h['on']:
            check(h['refs'] >= 2, f"wall directions found: {h['refs']} (want 2)")
            if h['refs'] >= 2:
                L.append(f"  walls are {abs((h['ref'][0] - h['ref'][1] + 90) % 180 - 90):.1f} deg apart (a square room: 90; "
                         'far from that, clutter was taken for a wall)')
        if h['diff']:
            text = f"PX4 heading within {max(h['diff']):.1f} deg of the wall heading, {np.mean(h['diff']):.1f} on average"
            if s['head_sends']:
                ok = max(h['diff']) <= MAX_HEAD_DIFF_DEG
                check(ok, f'{text} (limit {MAX_HEAD_DIFF_DEG:.0f}): ' +
                      ('PX4 follows it' if ok else 'PX4 does not follow it, is EKF2_EV_CTRL 8?'))
            else:
                L.append(f'  {text} (logging only: this is what sending it would correct)')
    own = [e for e in events if e and e['kind'] == 1 and e['drone'] == d.slot]
    if len(own) > 10:
        a, b = own[0]['pose'], own[-1]['pose']
        L.append(f'  last keyframe is {math.hypot(b[0] - a[0], b[1] - a[1]):.2f} m and '
                 f'{turn(math.degrees(b[2] - a[2])):+.1f} deg from the first: its own drift, if it ended in its start box')


def report(drones, out: Path) -> str:
    L = []

    def check(ok, text):
        L.append(f"  [{'PASS' if ok else 'FAIL'}] {text}")
    tools = load_merge()
    finals = {}
    for slot, d in sorted(drones.items()):
        L.append(f"Drone {SLOTS[slot]} (id {', '.join(map(str, sorted(d.ids)))})")
        w, s = d.worst, d.last
        if s is None:
            L.append('  no status received')
            continue
        check(len(d.ids) == 1 and not w['conflict'], 'its slot is used by one drone only')
        if d.test:
            t = d.test
            check(TESTS[t['test']] == 'PASS', f"self-test: {t['test_avg_us'] / 1000:.0f} ms average, {t['test_max_us'] / 1000:.0f} ms "
                  f"worst per keyframe; {t['test_mm']} mm, {t['test_deg']:.2f} deg from the laptop's result")
        else:
            L.append('  [ -- ] self-test result not seen')
        check(w['merge'] < MAX_MERGE_MS, f"slowest merge {w['merge']:.0f} ms (limit {MAX_MERGE_MS})")
        check(w['ram'] >= MIN_RAM, f"lowest free internal RAM {w['ram'] / 1000:.1f} KB (limit {MIN_RAM / 1000:.0f})")
        check(w['px4'] <= MAX_GAP_MS, 'no PX4 data seen at some point' if w['px4'] == 65535 else
              f"longest gap in PX4 data {w['px4']} ms (limit {MAX_GAP_MS})")
        check(w['tof'] <= MAX_GAP_MS and not w['missing_tof'], f"longest gap in ToF data {w['tof']} ms (limit {MAX_GAP_MS})" +
              (', late sensors ' + ','.join(str(i) for i in range(8) if w['missing_tof'] >> i & 1) if w['missing_tof'] else ''))
        check(w['own_dropped'] == 0, f"{w['own_dropped']} own keyframes lost inside the drone")
        if w['reboots']:
            L.append(f"  [ ?? ] it restarted {w['reboots']} time(s): expected only if you power-cycled it")
        for o_slot, o in sorted(drones.items()):
            if o_slot != slot and o.last:
                have, want = s['kf'][o_slot], o.last['kf'][o_slot]
                check(want > 0 and abs(have - want) <= 2, f"holds {have} of drone {SLOTS[o_slot]}'s {want} keyframes")
        events = d.complete(d.run)
        missing = sum(e is None for e in events)
        L.append(f"  merged {len(events) - missing} keyframes in the last run ({missing} not received here), "
                 f"matches {s['used']}/{s['tried']}")
        report_heading(d, events, check, L)
        if tools and events and not missing:
            m, count, worst = remerge(tools, slot, events)
            base, _, _ = remerge(tools, slot, events, match=False)
            finals[slot] = (m, count)
            check(worst < 0.05, f'chip and laptop place every keyframe within {100 * worst:.1f} cm of each other (limit 5)')
            if count[slot]:
                own = np.vstack([m.points(slot, k) for k in range(count[slot])])
                for i in range(3):
                    if i == slot or not count[i]:
                        continue
                    pts = [np.vstack([x.points(i, k) for k in range(count[i])]) for x in (base, m)]
                    if len(own) and len(pts[0]):
                        a, b = (tools[2](own, p)[0] for p in pts)
                        check(b >= 80, f"drone {SLOTS[i]}'s walls on mine: {a:.0f}% before merging, {b:.0f}% after (limit 80)")
        elif not tools:
            L.append('  (build sim/build to compare with the laptop and measure the walls)')
        try:
            picture(out / f'map_{SLOTS[slot]}.png', d, finals.get(slot))
        except ImportError:
            L.append('  (no picture: matplotlib is not installed)')
    text = '\n'.join(L)
    (out / 'report.txt').write_text(text + '\n')
    return text


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=5010)  # CONFIG_TEAMMERGE_REPORT_PORT; 5009 is loc_receive.py
    ap.add_argument('--out', type=Path, help='default: results/team/<time>')
    ap.add_argument('--replay', type=Path, help='packets.bin of an earlier recording')
    args = ap.parse_args()
    drones: dict[int, Drone] = {}

    def take(data, now):
        p = parse(data)
        if p:
            typ, drone_id, slot, run, body = p
            drones.setdefault(slot, Drone(slot)).add(typ, drone_id, run, body, now)
        return p

    if args.replay:
        b, o = args.replay.read_bytes(), 0
        while o + 2 <= len(b):
            n, = struct.unpack_from('<H', b, o)
            take(b[o + 2:o + 2 + n], 0.0)
            o += 2 + n
        out = args.out or args.replay.parent
        out.mkdir(parents=True, exist_ok=True)
        print(report(drones, out))
        return
    out = args.out or ROOT / 'results' / 'team' / datetime.now().strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('', args.port))
    sock.settimeout(0.5)
    print(f'Listening on UDP {args.port}, saving to {out}. Ctrl-C to stop.')
    shown = 0.0
    with open(out / 'packets.bin', 'wb', buffering=0) as f:
        try:
            while True:
                try:
                    data = sock.recv(2048)
                    if take(data, time.monotonic()):
                        f.write(struct.pack('<H', len(data)) + data)
                except socket.timeout:
                    pass
                now = time.monotonic()
                if now - shown >= 2 and drones:
                    shown = now
                    print(datetime.now().strftime('%H:%M:%S'))
                    for _, d in sorted(drones.items()):
                        print('  ' + line(d, drones, now))
        except KeyboardInterrupt:
            pass
    if not drones:
        print('\nNothing received: is the laptop on the team Wi-Fi, with the address the drones report to?')
        return
    print('\n' + report(drones, out) + f'\n\nSaved in {out}')


if __name__ == '__main__':
    main()
