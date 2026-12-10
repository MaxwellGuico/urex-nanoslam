#!/usr/bin/env python3
"""Guided ToF ring bench capture: one sensor at a time, one distance at a time.

Point sensor 0 at a flat board D metres away, check its live 8x8 heatmap, press
"Record & next" (or space). It records --frames fresh frames from that sensor,
saves them, and moves on to sensor 1 at the same D. After the last sensor it
asks you to move the board to the next D. Default distances: 0.5 1.0 1.5 2.0 2.5 m.

    python3 laptop/tof_bench_capture.py
    python3 laptop/tof_bench_capture.py --distances 0.5 1 1.5 2 2.5 3
    python3 laptop/tof_bench_capture.py --out results/tof_calib/drone8   # resume
    python3 laptop/tof_bench_capture.py --demo                          # no drone

Needs firmware with CONFIG_TOF_LEGACY_DEBUG=y and an 8x8 profile (raw frames on
UDP 5007 at 10 Hz); close tof_heatmap.py / tof_debug.py first (same port).

Battery voltage comes from the drone's telemetry (UDP 5005, PX4 SYS_STATUS), so close
run_experiment.py / telemetry_monitor.py too. It is shown live and saved with each capture.

Keys: space/enter = record & next, backspace = back one step, k = skip.
Output (--out, default results/tof_calib/<date-time>/):
  captures.jsonl  every recorded frame, one capture per line (raw distances + status)
  summary.csv     per distance and sensor: centre-zone median, error, noise, valid share, battery V
  meta.json       distances, how D was measured, frames per capture
Re-running with the same --out resumes at the first step not yet recorded.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
import socket
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tof_heatmap import PIXELS, SENSORS, VALID_STATUS, decode_packet  # noqa: E402
from protocol import parse_telemetry  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
GEOMETRY = REPO / "config" / "experiments" / "tof_geometry.json"
CENTRE = [r * 8 + c for r in (3, 4) for c in (3, 4)]   # 2x2 centre zones
DIRECTIONS = {0: "front", 45: "front-right", 90: "right", 135: "back-right",
              180: "back", 225: "back-left", 270: "left", 315: "front-left"}


def sensor_directions() -> list[str]:
    try:
        yaws = json.loads(GEOMETRY.read_text())["sensor_yaw_deg_cw"]
        return [f"{DIRECTIONS.get(int(y) % 360, f'{y} deg')} ({int(y) % 360} deg cw from nose)"
                for y in yaws]
    except (OSError, KeyError, ValueError):
        return ["" for _ in range(SENSORS)]


def stats(frames: list[dict], d_mm: float) -> dict:
    """Centre 2x2 zones over all frames: median, error vs D, spread; valid share of all zones."""
    centre, valid = [], 0
    for f in frames:
        for i in range(PIXELS):
            ok = f["s"][i] in VALID_STATUS and f["d"][i] > 0
            valid += ok
            if ok and i in CENTRE:
                centre.append(f["d"][i])
    n = len(frames)
    if not centre:
        return {"frames": n, "valid_share": 0.0 if n else math.nan,
                "centre_median_mm": math.nan, "error_mm": math.nan, "centre_std_mm": math.nan}
    med = float(sorted(centre)[len(centre) // 2])
    mean = sum(centre) / len(centre)
    std = math.sqrt(sum((c - mean) ** 2 for c in centre) / len(centre))
    return {"frames": n, "valid_share": valid / (n * PIXELS), "centre_median_mm": med,
            "error_mm": med - d_mm, "centre_std_mm": std}


class Store:
    """Append-only capture log; the latest capture of a (distance, sensor) wins."""

    def __init__(self, out: Path):
        self.out = out
        out.mkdir(parents=True, exist_ok=True)
        self.path = out / "captures.jsonl"
        self.latest: dict[tuple[float, int], dict] = {}
        if self.path.exists():
            for line in self.path.read_text().splitlines():
                if line.strip():
                    c = json.loads(line)
                    self.latest[(c["distance_m"], c["sensor"])] = c

    def add(self, cap: dict) -> None:
        with self.path.open("a") as fh:
            fh.write(json.dumps(cap) + "\n")
        self.latest[(cap["distance_m"], cap["sensor"])] = cap
        self.write_summary()

    def drop(self, key) -> None:
        self.latest.pop(key, None)   # the log keeps it; a new capture replaces it
        self.write_summary()

    def write_summary(self) -> None:
        cols = ["distance_m", "sensor", "frames", "valid_share", "centre_median_mm",
                "error_mm", "centre_std_mm", "battery_v", "recorded_at"]
        with (self.out / "summary.csv").open("w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=cols)
            w.writeheader()
            for (d, s), c in sorted(self.latest.items()):
                st = stats(c["frames"], d * 1000)
                w.writerow({"distance_m": d, "sensor": s, "recorded_at": c["recorded_at"],
                            "battery_v": c.get("battery_v"),
                            **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in st.items()}})


class Battery:
    """Latest PX4 battery voltage from the drone's telemetry packets."""

    def __init__(self, bind: str, port: int, demo: bool):
        self.v, self.at, self.demo, self.sock = None, 0.0, demo, None
        if demo:
            return
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((bind, port))
            self.sock.setblocking(False)
        except OSError as exc:
            print(f"Battery voltage off: cannot listen on UDP {bind}:{port} ({exc}). "
                  "Close run_experiment.py / telemetry_monitor.py to see it.")
            self.sock.close()
            self.sock = None

    def poll(self) -> float | None:
        """Voltage, or None if unknown or older than 5 s."""
        if self.demo:
            return 12.4 - 0.0005 * (time.monotonic() % 1000)
        while self.sock is not None:
            try:
                data, _ = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            pkt = parse_telemetry(data)
            if pkt is not None and pkt.battery_v is not None:
                self.v, self.at = pkt.battery_v, time.monotonic()
        return self.v if self.v is not None and time.monotonic() - self.at < 5 else None


class UdpSource:
    def __init__(self, bind: str, port: int, source: str | None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((bind, port))
        except OSError as exc:
            sys.exit(f"Cannot listen on UDP {bind}:{port}: {exc}\n"
                     "Close tof_heatmap.py / tof_debug.py (same port).")
        self.sock.setblocking(False)
        self.source = source

    def poll(self, distance_m: float, sensor: int):
        out = []
        while True:
            try:
                data, (ip, _) = self.sock.recvfrom(512)
            except BlockingIOError:
                return out
            if self.source is None:
                self.source = ip
            if ip != self.source:
                continue
            f = decode_packet(data)
            if f is not None:
                out.append(f)


class DemoSource:
    """Synthetic flat board: small per-sensor offset, 5 mm noise, floor in the bottom rows far away."""

    def __init__(self):
        self.t0, self.last, self.rng = time.monotonic(), -1, random.Random(1)
        self.offset = [self.rng.uniform(-25, 25) for _ in range(SENSORS)]

    def poll(self, distance_m: float, sensor: int):
        from types import SimpleNamespace
        tick = int((time.monotonic() - self.t0) * 10)
        if tick == self.last:
            return []
        self.last = tick
        out = []
        for s in range(SENSORS):
            d, st = [], []
            for r in range(8):
                for c in range(8):
                    a, b = math.radians((c - 3.5) * 5.625), math.radians((r - 3.5) * 5.625)
                    mm = distance_m * 1000 / (math.cos(a) * math.cos(b)) + self.offset[s]
                    if s != sensor:
                        mm = 3000
                    elif r >= 6 and distance_m > 1.2:
                        mm = 500 / math.sin(math.radians((r - 3.5) * 5.625 + 1))
                    d.append(int(mm + self.rng.gauss(0, 5)))
                    st.append(5 if self.rng.random() > 0.03 else 255)
            out.append(SimpleNamespace(sensor=s, ok=True, timestamp_ms=tick * 100,
                                       distances=tuple(d), statuses=tuple(st)))
        return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distances", type=float, nargs="+", default=[0.5, 1.0, 1.5, 2.0, 2.5],
                    help="board distances in metres, in capture order")
    ap.add_argument("--sensors", type=int, nargs="+", default=list(range(SENSORS)))
    ap.add_argument("--frames", type=int, default=30, help="fresh frames per capture (10 Hz: 30 = 3 s)")
    ap.add_argument("--measured-from", choices=["sensor-face", "drone-centre"], default="sensor-face",
                    help="what D is measured from (recorded in meta.json)")
    ap.add_argument("--out", type=Path, help="output folder (reuse one to resume)")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5007)
    ap.add_argument("--source", help="ESP32 IPv4 address; otherwise lock to the first sender")
    ap.add_argument("--telem-port", type=int, default=5005, help="telemetry port for battery voltage")
    ap.add_argument("--demo", action="store_true", help="synthetic data, no drone needed")
    args = ap.parse_args()
    if args.frames < 1 or any(d <= 0 for d in args.distances) or any(not 0 <= s < SENSORS for s in args.sensors):
        ap.error("need --frames >= 1, positive distances and sensors 0-7")

    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.colors import TwoSlopeNorm
    from matplotlib.widgets import Button
    import numpy as np
    for k in ("keymap.save", "keymap.back", "keymap.forward", "keymap.home", "keymap.pan", "keymap.zoom"):
        matplotlib.rcParams[k] = []

    out = args.out or REPO / "results" / "tof_calib" / datetime.now().strftime("%Y%m%d-%H%M%S")
    if args.demo and not args.out:
        out = out.with_name(out.name + "-demo")
    store = Store(out)
    meta = {"distances_m": args.distances, "sensors": args.sensors, "frames_per_capture": args.frames,
            "measured_from": args.measured_from, "demo": args.demo,
            "geometry": str(GEOMETRY.relative_to(REPO)), "centre_zones": CENTRE}
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    src = DemoSource() if args.demo else UdpSource(args.bind, args.port, args.source)
    battery = Battery(args.bind, args.telem_port, args.demo)
    dirs = sensor_directions()

    steps = [(d, s) for d in args.distances for s in args.sensors]
    done = lambda i: steps[i] in store.latest  # noqa: E731
    state = {"i": next((i for i in range(len(steps)) if not done(i)), len(steps)),
             "rec": None, "msg": "", "live": {}, "last_ts": {}, "rate": [], "began": 0.0}

    fig = plt.figure(figsize=(13, 7.5))
    fig.canvas.manager.set_window_title("ToF bench capture")
    ax_hm = fig.add_axes([0.04, 0.16, 0.46, 0.74])
    ax_tx = fig.add_axes([0.55, 0.50, 0.42, 0.40]); ax_tx.axis("off")
    ax_pg = fig.add_axes([0.58, 0.16, 0.38, 0.28])
    cmap = matplotlib.colormaps["RdBu"].copy(); cmap.set_bad("#d1d5db")
    img = ax_hm.imshow(np.full((8, 8), np.nan), cmap=cmap, norm=TwoSlopeNorm(0, -20, 20),
                       origin="upper", interpolation="nearest")
    cbar = fig.colorbar(img, ax=ax_hm, fraction=0.046, pad=0.03)
    cbar.set_label("reading − D (cm)   red = short, blue = long")
    cells = [ax_hm.text(c, r, "", ha="center", va="center", fontsize=9) for r in range(8) for c in range(8)]
    for i in CENTRE:
        ax_hm.add_patch(plt.Rectangle((i % 8 - .5, i // 8 - .5), 1, 1, fill=False, lw=2, ec="black"))
    ax_hm.set_xticks(range(8)); ax_hm.set_yticks(range(8))
    ax_hm.set_xlabel("raw column"); ax_hm.set_ylabel("raw row")
    title = fig.text(0.04, 0.95, "", fontsize=16, weight="bold")
    info = ax_tx.text(0, 1, "", va="top", fontsize=12, family="monospace")
    banner = ax_tx.text(0, 0.02, "", va="bottom", fontsize=13, weight="bold", color="#c1121f")

    def draw_progress():
        ax_pg.clear()
        grid = np.zeros((len(args.distances), len(args.sensors)))
        for i, (d, s) in enumerate(steps):
            r, c = args.distances.index(d), args.sensors.index(s)
            grid[r, c] = 2 if done(i) else 0
            if i == state["i"]:
                grid[r, c] = 1
        ax_pg.imshow(grid, cmap=matplotlib.colors.ListedColormap(["#f1f3f6", "#ffd84a", "#7fb2e5"]),
                     vmin=0, vmax=2, aspect="auto")
        ax_pg.set_xticks(range(len(args.sensors)), [f"S{s}" for s in args.sensors])
        ax_pg.set_yticks(range(len(args.distances)), [f"{d:g} m" for d in args.distances])
        ax_pg.set_title("progress (blue = recorded, yellow = current)", fontsize=10)

    def go(i):
        prev = steps[state["i"]][0] if state["i"] < len(steps) else None
        state["i"], state["rec"] = max(0, min(i, len(steps))), None
        if state["i"] < len(steps) and prev is not None and steps[state["i"]][0] != prev:
            state["msg"] = f"Move the board to D = {steps[state['i']][0]:g} m"
        elif state["i"] >= len(steps):
            state["msg"] = f"All done. Saved in {out}"
        else:
            state["msg"] = ""
        draw_progress()

    def record(_=None):
        if state["i"] >= len(steps) or state["rec"] is not None:
            return
        state["rec"], state["began"], state["msg"] = [], time.monotonic(), ""

    def back(_=None):
        if state["i"] > 0:
            store.drop(steps[state["i"] - 1])
            go(state["i"] - 1)

    def skip(_=None):
        if state["i"] < len(steps):
            go(state["i"] + 1)

    def tick():
        d, s = steps[state["i"]] if state["i"] < len(steps) else (args.distances[-1], args.sensors[-1])
        now = time.monotonic()
        volts = battery.poll()
        for f in src.poll(d, s):
            if state["last_ts"].get(f.sensor) == f.timestamp_ms:
                continue          # same frame sent again: not a new measurement
            state["last_ts"][f.sensor] = f.timestamp_ms
            state["live"][f.sensor] = f
            if f.sensor == s:
                state["rate"] = [t for t in state["rate"] if now - t < 2] + [now]
                if state["rec"] is not None and f.ok:
                    state["rec"].append({"t_ms": f.timestamp_ms, "d": list(f.distances), "s": list(f.statuses)})
        rec = state["rec"]
        if rec is not None and len(rec) >= args.frames:
            store.add({"distance_m": d, "sensor": s, "recorded_at": datetime.now().isoformat(timespec="seconds"),
                       "measured_from": args.measured_from, "battery_v": None if volts is None else round(volts, 3), "frames": rec})
            go(state["i"] + 1)
        elif rec is not None and now - state["began"] > max(10, args.frames / 10 * 3):
            state["rec"], state["msg"] = None, f"Timed out: only {len(rec)} frames from sensor {s}. Check it, then retry."

        f = state["live"].get(s)
        d_mm = d * 1000
        if f is not None:
            dist = np.array(f.distances, float).reshape(8, 8)
            ok = np.array([st in VALID_STATUS and v > 0 for st, v in zip(f.statuses, f.distances)]).reshape(8, 8)
            img.set_data(np.where(ok, (dist - d_mm) / 10, np.nan))
            for k, t in enumerate(cells):
                t.set_text(f"{int(dist.flat[k])}" if ok.flat[k] else "×")
                t.set_color("white" if ok.flat[k] and abs(dist.flat[k] - d_mm) > 120 else "black")
            live = stats([{"d": f.distances, "s": f.statuses}], d_mm)
        else:
            img.set_data(np.full((8, 8), np.nan))
            live = None
        if state["i"] < len(steps):
            title.set_text(f"D = {d:g} m   ·   sensor {s}   ·   step {state['i'] + 1} of {len(steps)}")
        else:
            title.set_text("Capture complete")
        hz = len(state["rate"]) / 2
        lines = [f"Point: sensor {s}, {dirs[s]}" if dirs[s] else f"Point: sensor {s}",
                 f"Board at {d:g} m from the {args.measured_from.replace('-', ' ')}", "",
                 "No frames from this sensor yet" if live is None else
                 ("SENSOR OFFLINE" if not f.ok else
                  f"Centre 2x2 median  {live['centre_median_mm']:6.0f} mm\n"
                  f"Error vs D         {live['error_mm']:+6.0f} mm\n"
                  f"Valid zones        {live['valid_share'] * 100:5.0f} %"),
                 f"Frame rate         {hz:5.1f} Hz",
                 f"Battery            {volts:5.2f} V" if volts is not None else
                 "Battery            --  (no PX4 reading)", ""]
        if rec is not None:
            lines.append(f"RECORDING  {len(rec)}/{args.frames} frames, hold still")
        elif (d, s) in store.latest:
            st = stats(store.latest[(d, s)]["frames"], d_mm)
            lines.append(f"Recorded: {st['centre_median_mm']:.0f} mm ({st['error_mm']:+.0f}), "
                         f"noise {st['centre_std_mm']:.1f} mm")
        info.set_text("\n".join(lines))
        banner.set_text(state["msg"])
        fig.canvas.draw_idle()

    b_back = Button(fig.add_axes([0.04, 0.03, 0.12, 0.07]), "Back  [⌫]")
    b_rec = Button(fig.add_axes([0.18, 0.03, 0.22, 0.07]), "Record & next  [space]", color="#cfe3f5")
    b_skip = Button(fig.add_axes([0.42, 0.03, 0.10, 0.07]), "Skip  [k]")
    b_back.on_clicked(back); b_rec.on_clicked(record); b_skip.on_clicked(skip)
    fig.canvas.mpl_connect("key_press_event", lambda e: {" ": record, "enter": record,
                                                         "backspace": back, "k": skip}.get(e.key, lambda: None)())
    draw_progress()
    if state["i"] > 0:
        state["msg"] = f"Resuming: {sum(map(done, range(len(steps))))} captures already in {out.name}"
    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(tick)
    timer.start()
    print(f"Saving to {out}")
    plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
