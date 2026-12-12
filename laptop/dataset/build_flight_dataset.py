#!/usr/bin/env python3
"""Build the drone 8 flight dataset: every successful flight in one folder + zip.

A flight counts as successful when it finished on its own (mission DONE, or the
pilot only took over after the LAND phase began / the host asked it to land at
the last corner) and touched down within ~0.7 m of where it took off. The run
list below is curated from results/experiments/*/summary.json, telemetry and
the tape / Vicon landing measurements.

Each run folder gets the raw recording, its PX4 log, SLAM map, onboard
localisation capture and Vicon log where they exist, plus start_pose.json and
start_pose.png (start point, heading at takeoff, landing point).

    ~/.venvs/vicon/bin/python laptop/dataset/build_flight_dataset.py --out ~/drone8_flight_dataset
(needs numpy, matplotlib, pyulog: the Vicon venv has all three)
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import zipfile
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

csv.field_size_limit(10**9)
REPO = Path(__file__).resolve().parents[2]
RES = REPO / 'results'
LOGS = Path.home() / 'Documents/QGroundControl/Logs'

PHASES = {0: 'IDLE', 1: 'PRESTREAM', 2: 'OFFBOARD', 3: 'ARM', 4: 'TAKEOFF', 5: 'LEG', 6: 'DWELL',
          7: 'LAND', 8: 'DONE', 9: 'ABORT', 10: 'REJECTED', 11: 'PILOT_TAKEOVER'}

# (experiment folder, PX4 log, MCL capture, Vicon session, note)
RUNS = [
    # 2026-11-07, 1 x 1 m, first flights (ToF off, then ToF on)
    ('tofoff_run9_20261107_172201', None, None, None, 'takeoff-hover-land, ToF off'),
    ('tofoff_run10_20261107_174709', 'log_49_UnknownDate.ulg', None, None, 'takeoff-hover-land, ToF off'),
    ('tofoff_run13_20261107_181210', None, None, None, 'takeoff-hover-land, ToF off'),
    ('tofoff_run14_20261107_181233', None, None, None, 'first rectangle, ToF off'),
    ('8x8_15hz_run6_20261107_184837', 'log_60_UnknownDate.ulg', None, None, 'first rectangle with ToF; IMU1 yaw drift present'),
    ('8x8_15hz_run7_20261107_192457', None, None, None, 'IMU1 yaw drift present'),
    ('4x4_30hz_run1_20261107_193629', None, None, None, '4x4 zones at 30 Hz; IMU1 yaw drift present'),
    ('8x8_15hz_run8_20261107_200333', None, None, None, 'IMU1 yaw drift present'),
    ('8x8_15hz_run9_20261107_213139', 'log_0_UnknownDate.ulg', None, None, 'PX4 log truncated (first 12 s only)'),
    ('8x8_15hz_run10_20261107_214321', 'log_1_UnknownDate.ulg', None, None, 'IMU1 disabled: first clean map'),
    # 2026-11-08, 1 x 1 m then 4 x 5.5 m
    ('8x8_15hz_run1_20261108_151651', None, None, None, ''),
    ('8x8_15hz_run2_20261108_152801', None, None, None, ''),
    ('8x8_15hz_run3_20261108_154646', None, None, None, ''),
    ('8x8_15hz_run4_20261108_155217', None, None, None, 'ToF ranging only while armed'),
    ('8x8_15hz_run6_20261108_161008', None, None, None, ''),
    ('4x4_30hz_run1_20261108_162103', None, None, None, '4x4 zones at 30 Hz'),
    ('4x4_30hz_run2_20261108_162517', None, None, None, '4x4 zones at 30 Hz'),
    ('8x8_15hz_run7_20261108_163218', None, None, None, 'first big room loop'),
    ('8x8_15hz_run15_20261108_172314', None, None, None, ''),
    ('8x8_15hz_run16_20261108_174051', None, None, None, ''),
    # 2026-11-13, 3 x 5 m, rectangle laid out from the nose
    ('8x8_15hz_run6_20261113_171700', None, None, None, ''),
    ('8x8_15hz_run7_20261113_173158', None, None, None, ''),
    ('8x8_15hz_run9_20261113_173605', None, None, None, ''),
    ('8x8_15hz_run11_20261113_174842', None, None, None, 'map used for localisation (maps/run11_*)'),
    # 2026-12-08, square/corner laps, then onboard MCL localisation fused into EKF2
    ('8x8_15hz_run1_20261208_110122', None, None, None, '2 x 2 m laps, no localisation'),
    ('8x8_15hz_run2_20261208_120256', None, None, None, '2 x 2 m laps, no localisation'),
    ('8x8_15hz_run3_20261208_121753', 'Dec08/log_44_2026-12-8-12-22-18.ulg', 'mcl_run1_20261208_122249', None, 'MCL, EV off check flight'),
    ('8x8_15hz_run5_20261208_135431', 'Dec08/log_45_2026-12-8-13-58-56.ulg', 'mcl_run2_20261208_135927', None, 'MCL, EV off'),
    ('8x8_15hz_run6_20261208_142330', 'Dec08/log_46_UnknownDate.ulg', 'mcl_run3_20261208_142848', None, 'MCL, EV on; EV fused 39% only, landed 62 cm off'),
    ('8x8_15hz_run8_20261208_151423', 'Dec08/log_48_2026-12-8-15-18-16.ulg', None, None, '3 x 5 m laps; host asked it to land at the last corner'),
    ('8x8_15hz_run10_20261208_155652', 'Dec08/log_50_2026-12-8-16-00-54.ulg', 'mcl_run6_20261208_160122', None, 'MCL, EV on, corrected room map'),
    ('8x8_15hz_run11_20261208_162037', 'Dec08/log_51_2026-12-8-16-22-34.ulg', 'mcl_run7_20261208_162252', None, 'MCL init failed (old start box): flown on flow only'),
    ('8x8_15hz_run12_20261208_163736', 'Dec08/log_52_2026-12-8-16-41-28.ulg', 'mcl_run8_20261208_164155', None, 'MCL, EV on, new start box'),
    ('8x8_15hz_run13_20261208_165141', 'Dec08/log_54_UnknownDate.ulg', 'mcl_run9_20261208_165615', None, 'MCL, EV on, new start box'),
    ('8x8_15hz_run14_20261208_171112', 'Dec08/log_55_UnknownDate.ulg', 'mcl_run10_20261208_171540', None, 'MCL, EV on, new start box, soft landing'),
    ('8x8_15hz_run15_20261208_172839', 'Dec08/log_56_UnknownDate.ulg', 'mcl_run11_20261208_173301', None, 'MCL, EV on, new start box'),
    ('8x8_15hz_run16_20261208_174237', 'Dec08/log_57_2026-12-8-17-46-24.ulg', 'mcl_run12_20261208_174650', None, 'MCL, EV on, new start box'),
    # 2026-12-10, Vicon room, 6 x 7.5 m
    ('8x8_15hz_run1_20261210_160357', 'Dec10/log_1_UnknownDate.ulg', None, '20261210-160418', 'MANUAL flight, drone telemetry lost (wrong --drone-id); PX4 log + Vicon only'),
    ('8x8_15hz_run2_20261210_165524', 'Dec10/log_3_2026-12-10-16-59-44.ulg', None, '20261210-165459', 'pilot took over during LAND (autonomous loop complete)'),
    ('8x8_15hz_run5_20261210_172205', 'Dec10/log_11_UnknownDate.ulg', None, '20261210-172123', ''),
]


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(v, default=math.nan):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


# ---------------------------------------------------------------- telemetry

def load_telemetry(run_dir):
    rows = read_csv(run_dir / 'telemetry.csv')
    t = np.array([fnum(r['host_receive_ns']) / 1e9 for r in rows])
    n = np.array([fnum(r['ned_x']) for r in rows])
    e = np.array([fnum(r['ned_y']) for r in rows])
    z = np.array([fnum(r.get('ned_z')) for r in rows])
    h = np.array([fnum(r['heading_rad']) for r in rows])
    armed = np.array([r.get('px4_armed') in ('1', 'True', 'true') for r in rows])
    phase = np.array([int(fnum(r.get('experiment_phase'), -1)) for r in rows])
    ok = np.isfinite(n) & np.isfinite(e)
    return dict(t=t[ok], n=n[ok], e=e[ok], z=z[ok], h=h[ok], armed=armed[ok], phase=phase[ok])


def takeoff_landing(T):
    """Index of takeoff (last ground sample before the climb) and touchdown."""
    air = np.where(T['z'] < -0.15)[0]
    i0 = max(air[0] - 1, 0)
    # touchdown: first time after takeoff the drone stays on the floor for >= 2 s
    # (the Dec 10 manual flight took off a second time afterwards; that sortie is not used)
    t, z = T['t'], T['z']
    k = air[0]
    while k < len(z):
        if z[k] > -0.08:
            j = k
            while j < len(z) and z[j] > -0.15:
                j += 1
            if j == len(z) or t[j - 1] - t[k] >= 2.0:
                return i0, min(k + 10, len(z) - 1)
            k = j
        k += 1
    return i0, len(z) - 1


def reanchor_jump(T, i0):
    """Localisation flights snap EKF2 onto the room map in the first hover (< 40 s after takeoff)."""
    n, e, t = T['n'], T['e'], T['t']
    d = np.hypot(np.diff(n), np.diff(e))
    for k in range(i0, len(d)):
        if t[k] - t[i0] > 40:
            break
        if d[k] > 0.8:
            return k + 1
    return None


# ---------------------------------------------------------------- vicon

VICON_SUBJECT = 'safmc_drone1'       # drone 8 is always safmc_drone1 (user, 2026-12-11)
VICON_FALLBACK = 'safmc_drone2'      # only for sessions with no safmc_drone1 (20261210-160418)
TABLE_XY = (-1.05, 5.06)             # static object both drone subjects swap onto (Dec 10 sessions)


def load_vicon(path, t_from, t_to):
    rows = [r for r in read_csv(path) if r['occluded'] == '0']
    names = {r['subject'] for r in rows}
    best = VICON_SUBJECT if VICON_SUBJECT in names else VICON_FALLBACK
    rr = [r for r in rows if r['subject'] == best]
    t = np.array([int(r['host_receive_ns']) / 1e9 for r in rr])
    xyz = np.array([[float(r['x_m']), float(r['y_m']), float(r['z_m'])] for r in rr])
    order = np.argsort(t, kind='stable')
    t, xyz = t[order], xyz[order]
    table = np.hypot(xyz[:, 0] - TABLE_XY[0], xyz[:, 1] - TABLE_XY[1]) < 0.3
    t, xyz = t[~table], xyz[~table]
    # Label swaps: the subject sometimes jumps onto a static object on a table. Keep only the
    # continuous track that starts at the drone on the floor just before takeoff (t_from + 10 s)
    # and never moves faster than 3 m/s; run the gate forwards and backwards from that seed.
    t_take = t_from + 10
    floor = np.where((t > t_take - 5) & (t < t_take) & (xyz[:, 2] < 0.2))[0]
    seed = floor[-1] if len(floor) else int(np.argmin(np.abs(t - t_take)))
    good = np.zeros(len(t), bool)
    for rng in (range(seed, len(t)), range(seed, -1, -1)):
        last = seed
        for k in rng:
            if np.linalg.norm(xyz[k] - xyz[last]) <= 0.15 + 3.0 * abs(t[k] - t[last]):
                good[k] = True
                last = k
    return best, t[good], xyz[good]


def fit_rotation(src, dst):
    """Proper 2D rigid transform dst ~ R src + c (Umeyama, no reflection)."""
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, md - R @ ms


def vicon_touch(t, xyz, t_after, t_before=None):
    """Takeoff/landing pose in Vicon: median of the 1 s on the floor next to the event."""
    z = xyz[:, 2]
    floor = np.median(z[:200])
    if t_before is not None:     # takeoff: last floor samples before t_before
        k = np.where((t < t_before) & (z < floor + 0.05))[0][-120:]
    else:                        # landing: first floor stretch after t_after
        cand = np.where((t > t_after) & (z < floor + 0.05))[0]
        k = cand[:120]
    return np.median(xyz[k], axis=0), float(np.median(t[k]))


# ---------------------------------------------------------------- PX4 log (manual flight)

def load_ulog_track(path):
    from pyulog import ULog
    u = ULog(str(path), ['vehicle_local_position', 'vehicle_attitude'])
    lp = u.get_dataset('vehicle_local_position').data
    at = u.get_dataset('vehicle_attitude').data
    q = np.stack([at['q[0]'], at['q[1]'], at['q[2]'], at['q[3]']], 1)
    yaw = np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
    t = lp['timestamp'] / 1e6
    return dict(t=t, n=lp['x'], e=lp['y'], z=lp['z'], h=np.interp(t, at['timestamp'] / 1e6, np.unwrap(yaw)))


# ---------------------------------------------------------------- one run

def wrap_deg(a):
    return (a + 180) % 360 - 180


def build_run(spec, out_root, idx):
    name, ulog, mcl, vicon, note = spec
    src = RES / 'experiments' / name
    run_json = json.loads((src / 'run.json').read_text())
    summary = json.loads((src / 'summary.json').read_text())
    date = name.split('_')[-2]
    folder = out_root / 'runs' / f'{idx:02d}_{date}_{name.rsplit("_", 2)[0]}'
    (folder / 'experiment').mkdir(parents=True, exist_ok=True)
    for f in src.iterdir():
        if f.is_dir():
            shutil.copytree(f, folder / 'experiment' / f.name, dirs_exist_ok=True)
        else:
            shutil.copy2(f, folder / 'experiment' / f.name)
    contents = ['experiment']
    if ulog:
        (folder / 'px4').mkdir(exist_ok=True)
        shutil.copy2(LOGS / ulog, folder / 'px4' / Path(ulog).name)
        contents.append('px4')
    mapping = RES / 'mapping' / name
    if mapping.exists():
        shutil.copytree(mapping, folder / 'slam_map', dirs_exist_ok=True)
        contents.append('slam_map')
    if mcl:
        shutil.copytree(RES / 'localisation' / 'mcl' / mcl, folder / 'localisation', dirs_exist_ok=True)
        contents.append('localisation')
    if vicon:
        shutil.copytree(RES / 'vicon' / vicon, folder / 'vicon', dirs_exist_ok=True)
        contents.append('vicon')

    pose = dict(run=name, date=f'{date[:4]}-{date[4:6]}-{date[6:]}', mode=run_json.get('mode'),
                path_size_m=[run_json.get('width'), run_json.get('length')], tof_profile=run_json.get('profile'),
                outcome=summary.get('outcome'), note=note, contents=contents, frames={})
    manual = vicon and 'MANUAL' in note

    # ---- run frame (PX4 local), from telemetry or the PX4 log
    if manual:
        T = load_ulog_track(LOGS / ulog)
        sync = json.loads((RES / 'vicon' / vicon / 'sync.json').read_text())
        m = sync['model']
        T['t'] = T['t'] + m['offset_at_ref_s'] + m['drift_ppm'] * 1e-6 * (T['t'] - m['t_ref_px4_s'])
        T['phase'] = np.full(len(T['t']), -1)
        T['h'] = np.mod(T['h'], 2 * math.pi)
        src_name = 'PX4 log vehicle_local_position (telemetry was not recorded)'
    else:
        T = load_telemetry(src)
        src_name = 'telemetry.csv ned_x/ned_y/heading_rad'
    i0, i1 = takeoff_landing(T)
    k_anchor = reanchor_jump(T, i0) if mcl else None
    s_n, s_e = float(T['n'][i0]), float(T['e'][i0])
    if k_anchor is not None:
        # start = where the drone was, expressed in the map frame EKF2 switched to
        s_n, s_e = float(T['n'][k_anchor]), float(T['e'][k_anchor])
    hdg = math.degrees(float(T['h'][i0])) % 360
    l_n, l_e = float(T['n'][i1]), float(T['e'][i1])
    pose['frames']['px4_local'] = dict(
        meaning='PX4 local NED as logged: north = ned_x, east = ned_y (m); heading clockwise from PX4 north. '
                'No compass: PX4 north is arbitrary per flight (whatever the drone faced at EKF2 init). '
                'Same frame as telemetry.csv/tof.csv/PX4 log; slam_map/ uses it as ENU (x = east, y = north).',
        source=src_name,
        start={'north_m': round(s_n, 3), 'east_m': round(s_e, 3), 'heading_deg': round(hdg, 2),
               'yaw_enu_deg': round(wrap_deg(90 - hdg), 2)},
        landing={'north_m': round(l_n, 3), 'east_m': round(l_e, 3)},
        landing_error_m=round(math.hypot(l_n - s_n, l_e - s_e), 3),
        landing_error_note='EKF2 estimate (optical flow drift not included); see ground_truth if present',
        reanchored_to_map=k_anchor is not None,
        takeoff_host_unix_s=round(float(T['t'][i0]), 3))
    pose['landing_error_m'] = pose['frames']['px4_local']['landing_error_m']
    pose['landing_error_source'] = 'EKF2 estimate'

    # ---- room map frame (onboard localisation flights)
    room = None
    if mcl:
        ms = json.loads((RES / 'localisation/mcl' / mcl / 'summary.json').read_text())
        land = RES / 'localisation/mcl' / mcl / 'landing.json'
        lj = json.loads(land.read_text()) if land.exists() else None
        sx, sy, syaw = ms['start_x'], ms['start_y'], ms['start_yaw']
        rf = dict(meaning='Room map maps/room_measured.json: x = forward, y = right (m), yaw clockwise from +x '
                          '(right-handed with z down, like NED). Start = the taped start box the flight began in.',
                  map_file='common/maps/room_measured.json (onboard copy: ' + ms.get('map_file', '') + ')',
                  start={'x_m': round(sx, 3), 'y_m': round(sy, 3), 'yaw_deg': round(math.degrees(syaw), 2)})
        if lj:
            c, s = math.cos(syaw), math.sin(syaw)
            fx, ry = lj['forward_m'], lj['right_m']
            rf['landing'] = {'x_m': round(sx + c * fx - s * ry, 3), 'y_m': round(sy + s * fx + c * ry, 3)}
            rf['landing_error_m'] = round(math.hypot(fx, ry), 3)
            rf['landing_truth'] = {'forward_m': fx, 'right_m': ry, 'measured_by': lj.get('measured_by'),
                                   'note': lj.get('note', '')}
            pose['landing_error_m'] = rf['landing_error_m']
            pose['landing_error_source'] = 'tape measure (ground truth)'
        pose['frames']['room_map'] = rf
        room = rf

    # ---- Vicon frame
    V = None
    if vicon:
        t_take = float(T['t'][i0])
        t_land = float(T['t'][i1])
        subj, vt, vx = load_vicon(RES / 'vicon' / vicon / 'vicon.csv', t_take - 10, t_land + 10)
        start_v, _ = vicon_touch(vt, vx, None, t_before=t_take)
        # landing: first floor stretch after the last airborne Vicon sample before the telemetry touchdown
        air = np.where((vt > t_take + 2) & (vt < t_land + 3) & (vx[:, 2] > np.median(vx[:200, 2]) + 0.2))[0]
        land_v, _ = vicon_touch(vt, vx, vt[air[-1]])
        # rotation PX4 (E,N) -> Vicon (x,y) from the airborne path, matched on the shared laptop clock
        k = np.where((T['t'] > t_take + 2) & (T['t'] < vt[air[-1]]) & (T['z'] < -0.3))[0][::5]
        vxy = np.stack([np.interp(T['t'][k], vt, vx[:, 0]), np.interp(T['t'][k], vt, vx[:, 1])], 1)
        R, cvec = fit_rotation(np.stack([T['e'][k], T['n'][k]], 1), vxy)
        resid = np.linalg.norm((R @ np.stack([T['e'][k], T['n'][k]], 1).T).T + cvec - vxy, axis=1)
        rot = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        yaw_v = wrap_deg(90 - hdg + rot)            # CCW from Vicon +x
        err = float(np.hypot(*(land_v[:2] - start_v[:2])))
        pose['frames']['vicon'] = dict(
            meaning='Vicon global frame, metres, z up; yaw counter-clockwise from Vicon +x. '
                    'Heading comes from PX4 heading rotated by the PX4->Vicon fit of the flight path '
                    '(Vicon orientation itself was unreliable that day: marker labels swapped).',
            subject=subj,
            subject_note=('drone 8 = safmc_drone1' if subj == VICON_SUBJECT else
                          f'{VICON_SUBJECT} not in this session; {subj} was the object tracking the drone'),
            start={'x_m': round(float(start_v[0]), 3), 'y_m': round(float(start_v[1]), 3),
                   'z_m': round(float(start_v[2]), 3), 'yaw_deg': round(yaw_v, 2)},
            landing={'x_m': round(float(land_v[0]), 3), 'y_m': round(float(land_v[1]), 3)},
            landing_error_m=round(err, 3),
            px4_to_vicon={'rotation_deg_ccw': round(rot, 2), 'translation_m': [round(float(v), 3) for v in cvec],
                          'fit_rms_m': round(float(np.sqrt(np.mean(resid ** 2))), 3),
                          'apply': '[x,y]_vicon = R(rotation) @ [east, north]_px4 + translation'})
        pose['landing_error_m'] = round(err, 3)
        pose['landing_error_source'] = 'Vicon (ground truth)'
        V = (vt, vx, start_v, land_v, yaw_v, subj)

    (folder / 'start_pose.json').write_text(json.dumps(pose, indent=2) + '\n')
    draw(folder / 'start_pose.png', name, note, T, i0, i1, (s_n, s_e), hdg, mapping, room, V, pose)
    return folder, pose


# ---------------------------------------------------------------- figure

def arrow(ax, x, y, yaw_ccw_deg, L, color):
    a = math.radians(yaw_ccw_deg)
    ax.annotate('', xy=(x + L * math.cos(a), y + L * math.sin(a)), xytext=(x, y),
                arrowprops=dict(arrowstyle='-|>', color=color, lw=2.2, mutation_scale=18), zorder=6)


def draw(path, name, note, T, i0, i1, start_ne, hdg, mapping, room, V, pose):
    panels = 1 + (room is not None) + (V is not None)
    fig, axes = plt.subplots(1, panels, figsize=(6.2 * panels, 6.2), squeeze=False)
    axes = axes[0]
    START, LAND, PATH, HEAD = '#2e9d57', '#d1495b', '#8aa1b9', '#1f5fa8'

    # panel 1: run frame (east right, north up), SLAM map underneath when we have one
    ax = axes[0]
    occ = mapping / 'map' / 'occupancy.npz'
    if occ.exists():
        d = np.load(occ)
        p, obs, res, org = d['probability'], d['observed'], float(d['resolution']), d['origin']
        img = np.full(p.shape + (3,), 0.93)
        img[obs & (p < 0.35)] = 1.0
        img[obs & (p > 0.65)] = 0.25
        h, w = p.shape
        ax.imshow(img, origin='lower', extent=[org[0], org[0] + w * res, org[1], org[1] + h * res], zorder=0)
    sl = slice(i0, i1 + 1)
    ax.plot(T['e'][sl], T['n'][sl], color=PATH, lw=1, zorder=2, label='flight path')
    s_n, s_e = start_ne
    L = 0.25 + 0.06 * max(np.ptp(T['e'][sl]), np.ptp(T['n'][sl]))
    ax.plot(s_e, s_n, 'o', ms=11, color=START, zorder=5, label='start (takeoff)')
    arrow(ax, s_e, s_n, 90 - hdg, L, HEAD)
    ax.plot(T['e'][i1], T['n'][i1], 'X', ms=11, color=LAND, zorder=5, label='landing (EKF2)')
    fl = pose['frames']['px4_local']
    ax.set_title(f'Run frame (PX4 local)\nstart E {s_e:+.2f} N {s_n:+.2f} m, heading {hdg:.1f}° (cw from PX4 N)\n'
                 f'landing {fl["landing_error_m"]*100:.0f} cm from start (EKF2)', fontsize=9)
    ax.set_xlabel('east (m)'); ax.set_ylabel('north (m)')
    ax.plot([], [], color=HEAD, lw=2, label='nose at takeoff')
    ax.legend(loc='best', fontsize=8, framealpha=0.9)

    k = 1
    if room is not None:
        ax = axes[k]; k += 1
        rm = json.loads((REPO / 'maps/room_measured.json').read_text())
        # map x = forward, y = right: draw right along +x axis of the plot, forward up
        for sgm in rm['segments']:
            (x0, y0), (x1, y1) = sgm['p0'], sgm['p1']
            ax.plot([y0, y1], [x0, x1], color='#333', lw=2)
        st = room['start']
        ax.plot(st['y_m'], st['x_m'], 'o', ms=11, color=START, zorder=5, label='start box')
        arrow(ax, st['y_m'], st['x_m'], 90 - st['yaw_deg'], 0.6, HEAD)
        ttl = f'Room map frame (maps/room_measured.json)\nstart x {st["x_m"]:+.2f} y {st["y_m"]:+.2f} m, yaw {st["yaw_deg"]:.1f}°'
        if 'landing' in room:
            ax.plot(room['landing']['y_m'], room['landing']['x_m'], 'X', ms=11, color=LAND, zorder=5, label='landing (tape)')
            ttl += f'\nlanding {room["landing_error_m"]*100:.0f} cm from start (tape)'
        ax.set_title(ttl, fontsize=9)
        ax.set_xlabel('right (m)'); ax.set_ylabel('forward (m)')
        ax.legend(loc='best', fontsize=8, framealpha=0.9)

    if V is not None:
        ax = axes[k]
        vt, vx, sv, lv, yaw_v, subj = V
        m = (vt > T['t'][i0] - 1) & (vt < T['t'][i1] + 3)
        ax.plot(vx[m, 0], vx[m, 1], color=PATH, lw=1, label=f'Vicon path ({subj})')
        ax.plot(sv[0], sv[1], 'o', ms=11, color=START, zorder=5, label='start (Vicon)')
        arrow(ax, sv[0], sv[1], yaw_v, 0.8, HEAD)
        ax.plot(lv[0], lv[1], 'X', ms=11, color=LAND, zorder=5, label='landing (Vicon)')
        fv = pose['frames']['vicon']
        ax.set_title(f'Vicon frame\nstart x {sv[0]:+.2f} y {sv[1]:+.2f} m, yaw {yaw_v:.1f}° (ccw from +x)\n'
                     f'landing {fv["landing_error_m"]*100:.0f} cm from start (Vicon)', fontsize=9)
        ax.set_xlabel('Vicon x (m)'); ax.set_ylabel('Vicon y (m)')
        ax.legend(loc='best', fontsize=8, framealpha=0.9)

    for a in axes:
        a.set_aspect('equal'); a.grid(color='#ddd', lw=0.6); a.set_facecolor('white')
    fig.suptitle(f'{name}  ·  {pose["mode"]} {pose["path_size_m"][0]}x{pose["path_size_m"][1]} m'
                 + (f'\n{note}' if note else ''), fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=130, facecolor='white')
    plt.close(fig)


# ---------------------------------------------------------------- common files + index

def copy_common(out_root):
    c = out_root / 'common'
    (c / 'maps').mkdir(parents=True, exist_ok=True)
    for f in ['room_measured.json', 'viconroom_measured.json', 'run11_maps.json', 'run11walls_walls.json']:
        if (REPO / 'maps' / f).exists():
            shutil.copy2(REPO / 'maps' / f, c / 'maps' / f)
    shutil.copytree(REPO / 'config/experiments', c / 'tof_geometry', dirs_exist_ok=True)
    shutil.copytree(REPO / 'qgc-params', c / 'px4_params', dirs_exist_ok=True)
    shutil.copytree(RES / 'tof_calib', c / 'tof_bench_calibration', dirs_exist_ok=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', type=Path, required=True, help='dataset folder; <out>.zip is written next to it')
    ap.add_argument('--no-zip', action='store_true')
    args = ap.parse_args()
    out = args.out
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    copy_common(out)
    index = []
    for i, spec in enumerate(RUNS, 1):
        folder, p = build_run(spec, out, i)
        fl = p['frames']['px4_local']
        index.append(dict(folder=folder.name, run=p['run'], date=p['date'], mode=p['mode'],
                          size_m=f'{p["path_size_m"][0]}x{p["path_size_m"][1]}', tof_profile=p['tof_profile'],
                          outcome=p['outcome'], landing_error_m=p['landing_error_m'],
                          landing_error_source=p['landing_error_source'],
                          start_heading_px4_deg=fl['start']['heading_deg'],
                          has_px4_log='px4' in p['contents'], has_slam_map='slam_map' in p['contents'],
                          has_localisation='localisation' in p['contents'], has_vicon='vicon' in p['contents'],
                          note=p['note']))
        print(f'{folder.name:45s} landing {p["landing_error_m"]*100:5.1f} cm ({p["landing_error_source"]})  {"+".join(p["contents"])}')
    with open(out / 'runs_index.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(index[0]))
        w.writeheader(); w.writerows(index)
    readme = Path(__file__).with_name('DATASET_README.md')
    if readme.exists():
        shutil.copy2(readme, out / 'README.md')
    if not args.no_zip:
        z = out.with_suffix('.zip')
        with zipfile.ZipFile(z, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
            for f in sorted(out.rglob('*')):
                if f.is_file() and '__pycache__' not in f.parts:
                    zf.write(f, Path(out.name) / f.relative_to(out))
        print(f'wrote {z} ({z.stat().st_size / 1e6:.0f} MB)')


if __name__ == '__main__':
    main()
