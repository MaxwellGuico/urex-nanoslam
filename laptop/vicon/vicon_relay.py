#!/usr/bin/env python3
"""Vicon -> UDP relay. Runs on the Vicon laptop, next to Vicon Tracker.

Reads poses from Tracker's DataStream server (localhost:801) and sends one
small UDP packet per subject per frame to the drone laptop over the phone
hotspot. Standalone: copy this one file to the Vicon laptop. Needs Python 3
and the Vicon DataStream SDK's Python package (vicon_dssdk), except --fake.

    python vicon_relay.py --dest 172.20.10.3                   # all subjects
    python vicon_relay.py --dest 172.20.10.3 --subjects drone8
    python vicon_relay.py --dest 127.0.0.1 --fake              # no Vicon: test pattern

Receive with laptop/vicon/vicon_logger.py on the drone laptop.

Packet (little-endian, 84 bytes, one per subject per frame):
  4s  magic "VCN1"         B  version (1)        B  occluded (1 = not tracked)
  2x  pad                  I  seq (per packet)   I  Vicon frame number
  q   capture_unix_ns      Vicon laptop clock at capture: receipt time minus
                           DataStream's total latency
  f   latency_s            f  frame rate (Hz)
  3f  position x, y, z     metres, Vicon global frame (z up)
  4f  quaternion x, y, z, w  segment rotation, Vicon global frame
  24s subject name (UTF-8, zero padded)
Capture times are on the Vicon laptop's clock; the drone laptop's clock is
matched afterwards (shake the drone at the start of a recording).
"""
from __future__ import annotations

import argparse
import math
import socket
import struct
import sys
import time

PACKET = struct.Struct('<4sBBxxIIqff3f4f24s')
MAGIC, VERSION = b'VCN1', 1
DEFAULT_PORT = 51001   # same port as Tracker's UDP Object Stream default
assert PACKET.size == 84


def pack(seq: int, frame: int, capture_ns: int, latency_s: float, rate_hz: float, occluded: bool,
         pos_m, quat_xyzw, name: str) -> bytes:
    return PACKET.pack(MAGIC, VERSION, 1 if occluded else 0, seq & 0xFFFFFFFF, frame & 0xFFFFFFFF,
                       capture_ns, latency_s, rate_hz, *pos_m, *quat_xyzw, name.encode()[:24])


def fake_frames(rate_hz: float = 100.0):
    """Test pattern: 'drone8' flying a 1 m circle at 0.5 m height, yaw turning with it."""
    frame, t0 = 0, time.monotonic()
    while True:
        target = t0 + frame / rate_hz
        delay = target - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        t = frame / rate_hz
        yaw = 0.3 * t
        yield (frame, time.time_ns(), 0.004, rate_hz,
               [('drone8', False, (math.cos(0.3 * t), math.sin(0.3 * t), 0.5),
                 (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))])
        frame += 1


def vicon_frames(host: str, subjects: list[str] | None):
    try:
        from vicon_dssdk import ViconDataStream
    except ImportError:
        sys.exit('vicon_dssdk not found: install the Python package from the Vicon DataStream SDK '
                 '(or use --fake to test the link)')
    client = ViconDataStream.Client()
    print(f'Connecting to Vicon DataStream at {host} ...')
    while True:
        try:
            client.Connect(host)
            break
        except ViconDataStream.DataStreamException as exc:
            print(f'  not yet ({exc}); is Tracker running? retrying in 2 s')
            time.sleep(2)
    client.EnableSegmentData()
    try:  # lowest latency: the server pushes each frame as soon as it is ready
        client.SetStreamMode(ViconDataStream.Client.StreamMode.EServerPush)
    except Exception:  # noqa: BLE001 - older SDKs: keep the default mode
        pass
    print('Connected.')
    last = None
    while True:
        try:
            client.GetFrame()
        except ViconDataStream.DataStreamException:
            time.sleep(0.001)
            continue
        received = time.time_ns()
        frame = client.GetFrameNumber()
        if frame == last:
            continue
        last = frame
        latency = float(client.GetLatencyTotal())
        rate = float(client.GetFrameRate())
        out = []
        for subject in subjects or client.GetSubjectNames():
            try:
                segment = client.GetSubjectRootSegmentName(subject)
                (pos_mm, occ_t) = client.GetSegmentGlobalTranslation(subject, segment)
                (quat, occ_q) = client.GetSegmentGlobalRotationQuaternion(subject, segment)
            except ViconDataStream.DataStreamException:
                continue  # subject not in this frame
            out.append((subject, bool(occ_t or occ_q), tuple(v / 1000.0 for v in pos_mm), tuple(quat)))
        yield frame, received - int(latency * 1e9), latency, rate, out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dest', required=True, help="drone laptop's IP on the hotspot, e.g. 172.20.10.3")
    ap.add_argument('--port', type=int, default=DEFAULT_PORT)
    ap.add_argument('--host', default='localhost:801', help='Vicon DataStream server')
    ap.add_argument('--subjects', nargs='+', help='subject names to send (default: all)')
    ap.add_argument('--fake', action='store_true', help='send a synthetic circle instead of Vicon data')
    args = ap.parse_args(argv)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    frames = fake_frames() if args.fake else vicon_frames(args.host, args.subjects)
    seq, sent, report = 0, 0, time.monotonic() + 2
    print(f'Sending to {args.dest}:{args.port} (Ctrl-C to stop)')
    try:
        for frame, capture_ns, latency, rate, subjects in frames:
            for name, occluded, pos, quat in subjects:
                sock.sendto(pack(seq, frame, capture_ns, latency, rate, occluded, pos, quat, name),
                            (args.dest, args.port))
                seq += 1
                sent += 1
            if time.monotonic() >= report:
                tracked = ', '.join(f"{n}{' (OCCLUDED)' if o else ''}" for n, o, _, _ in subjects) or 'no subjects'
                print(f'  frame {frame}  {rate:.0f} Hz  latency {latency * 1000:.1f} ms  '
                      f'{sent / 2:.0f} packets/s  {tracked}')
                sent, report = 0, time.monotonic() + 2
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
