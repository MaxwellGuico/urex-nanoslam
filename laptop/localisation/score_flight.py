#!/usr/bin/env python3
"""Score one go-to flight against Vicon and split the error into its causes.

    python3 score_flight.py RESULTS_DIR RUN_NAME [--subject safmc_drone2]

Finds the Vicon log that covers the flight, then prints:
- start and landing position (Vicon), landing error vs the commanded target
- the direction actually flown vs the commanded direction
- the Vicon yaw at rest before takeoff vs after landing (heading change the drone did not see)
- PX4's own heading change over the flight
- PX4 position jumps (steps > 0.15 m between telemetry rows)
"""
import argparse, csv, glob, json, math, os, sys
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('results'); ap.add_argument('run'); ap.add_argument('--subject', default='safmc_drone2')
a = ap.parse_args()
E = os.path.join(a.results, 'experiments', a.run)
ev = [json.loads(l) for l in open(os.path.join(E, 'events.jsonl'))]
mids = [e['mission_id'] for e in ev if e['event'] == 'mission_requested']
if not mids:
    sys.exit(f'{a.run}: no mission was sent (preflight check refused it?)')
mid = mids[-1]   # this run's mission only
ph = {}
for e in ev:
    if e['event'] == 'phase' and e.get('mission_id') == mid:
        ph.setdefault(e['phase'], e['host_unix_ns'] / 1e9)
run = json.load(open(os.path.join(E, 'run.json')))
tgt = run.get('target') or [run.get('length'), run.get('width')]
t_to, t_done = ph.get('TAKEOFF'), ph.get('DONE') or ph.get('ABORT')
if t_to is None:
    sys.exit(f'{a.run}: never reached TAKEOFF (phases: {", ".join(ph) or "none"})')
tel = list(csv.DictReader(open(os.path.join(E, 'telemetry.csv'))))
th = np.array([int(r['host_receive_ns']) for r in tel]) / 1e9
hd = np.array([float(r['heading_rad']) for r in tel])
nx = np.array([float(r['ned_x']) for r in tel]); ny = np.array([float(r['ned_y']) for r in tel])
arm = np.array([r['px4_armed'] in ('1', 'True') for r in tel])

best = None
for f in glob.glob(os.path.join(a.results, 'vicon', '*', 'vicon.csv')):
    rows = [r for r in csv.DictReader(open(f)) if r['subject'] == a.subject and r['occluded'] in ('0', 'False', 'false')]
    if not rows: continue
    t = np.array([int(r['host_receive_ns']) for r in rows]) / 1e9
    if t[0] < t_to - 3 and t[-1] > (t_done or t_to) + 1:
        best = (f, t, np.array([[float(r['x_m']), float(r['y_m']), float(r['z_m']), float(r['rz_rad'] or 'nan')] for r in rows]))
if best is None:
    sys.exit(f'{a.run}: no Vicon log for {a.subject} covers takeoff to landing')
f, t, v = best
pre = v[(t > t_to - 4) & (t < t_to - 0.5)]
post = v[(t > t_done + 0.5) & (t < t_done + 4)] if t_done else v[-20:]
s, l = pre[:, :2].mean(0), post[:, :2].mean(0)
fwd = lambda p: (p[0] - s[0], -(p[1] - s[1]))     # forward = +x, right = -y (drone 6, start box)
lf, lr = fwd(l)
cmd_dir = math.degrees(math.atan2(tgt[1], tgt[0])); fly_dir = math.degrees(math.atan2(lr, lf))
yaw0 = math.degrees(np.nanmedian(pre[:, 3])); yaw1 = math.degrees(np.nanmedian(post[:, 3]))
armed = arm.nonzero()[0]
h0, h1 = hd[armed[0]], hd[armed[-1]]
steps = np.hypot(np.diff(nx[armed]), np.diff(ny[armed]))
print(f'{a.run}  (Vicon {os.path.basename(os.path.dirname(f))})')
print(f'  start Vicon ({s[0]:+.3f}, {s[1]:+.3f})   landed Vicon ({l[0]:+.3f}, {l[1]:+.3f})')
print(f'  target fwd {tgt[0]:+.2f} right {tgt[1]:+.2f} | landed fwd {lf:+.2f} right {lr:+.2f} | error fwd {lf-tgt[0]:+.2f} right {lr-tgt[1]:+.2f} = {math.hypot(lf-tgt[0], lr-tgt[1]):.2f} m')
print(f'  distance commanded {math.hypot(*tgt):.2f} m, flown {math.hypot(lf, lr):.2f} m ({100*(math.hypot(lf, lr)/math.hypot(*tgt)-1):+.1f} %)')
print(f'  direction commanded {cmd_dir:+.1f} deg, flown {fly_dir:+.1f} deg  -> {fly_dir-cmd_dir:+.1f} deg (+ = to the right)')
print(f'  Vicon yaw (rz, ccw) before {yaw0:+.1f}, after landing {yaw1:+.1f} -> turned {(yaw1-yaw0+180)%360-180:+.1f} deg')
print(f'  PX4 heading (cw) at arm {math.degrees(h0):+.1f}, at the end {math.degrees(h1):+.1f} -> changed {(math.degrees(h1-h0)+180)%360-180:+.1f} deg')
print(f'  PX4 position steps > 0.15 m between telemetry rows: {int((steps > 0.15).sum())} (max {steps.max():.2f} m); telemetry {len(tel)} rows')
