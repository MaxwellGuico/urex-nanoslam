"""Vicon relay -> logger over UDP on localhost, using the relay's fake test pattern."""
import csv
import math
import socket
import subprocess
import sys
from pathlib import Path

LAPTOP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAPTOP / 'vicon'))
import vicon_logger as vl  # noqa: E402
import vicon_relay as vr  # noqa: E402


def test_pack_decode_round_trip():
    q = (0.0, 0.0, math.sin(math.radians(30) / 2), math.cos(math.radians(30) / 2))
    data = vr.pack(7, 1234, 1_700_000_000_000_000_000, 0.004, 100.0, False, (1.5, -0.25, 0.5), q, 'drone8')
    assert len(data) == 84
    row = vl.decode(data)
    assert (row['seq'], row['frame'], row['subject'], row['occluded']) == (7, 1234, 'drone8', 0)
    assert row['capture_unix_ns'] == 1_700_000_000_000_000_000
    assert abs(row['x_m'] - 1.5) < 1e-6 and abs(row['y_m'] + 0.25) < 1e-6
    assert abs(row['yaw_deg'] - 30.0) < 1e-3
    assert vl.decode(data[:-1]) is None and vl.decode(b'XXXX' + data[4:]) is None


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def test_relay_to_logger_end_to_end(tmp_path):
    port = free_port()
    logger = subprocess.Popen([sys.executable, str(LAPTOP / 'vicon' / 'vicon_logger.py'), '--port', str(port),
                               '--out', str(tmp_path), '--duration', '2.5'], stdout=subprocess.DEVNULL)
    relay = subprocess.Popen([sys.executable, str(LAPTOP / 'vicon' / 'vicon_relay.py'), '--dest', '127.0.0.1',
                              '--port', str(port), '--fake'], stdout=subprocess.DEVNULL)
    try:
        logger.wait(timeout=10)
    finally:
        relay.kill()
    rows = list(csv.DictReader((tmp_path / 'vicon.csv').open()))
    assert len(rows) > 100                       # ~100 Hz for ~2 s
    frames = [int(r['frame']) for r in rows]
    assert frames == sorted(frames)
    assert all(r['subject'] == 'drone8' for r in rows)
    radius = [math.hypot(float(r['x_m']), float(r['y_m'])) for r in rows]
    assert max(abs(r - 1.0) for r in radius) < 1e-5
    assert all(int(r['host_receive_ns']) > 0 and int(r['host_monotonic_ns']) > 0 for r in rows)


def tracker_packet(frame, objects):
    """Vicon Tracker UDP Object Stream packet: objects = [(name, (tx, ty, tz) mm, (rx, ry, rz) rad)]."""
    import struct
    body = b''.join(struct.pack('<BH24s6d', i, 72, name.encode(), *t, *r) for i, (name, t, r) in enumerate(objects))
    return struct.pack('<IB', frame, len(objects)) + body


def test_tracker_stream_decode():
    data = tracker_packet(42, [('drone8', (1500.0, -250.0, 520.0), (0.01, -0.02, math.radians(90))),
                               ('board', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))])
    rows = vl.decode_any(data)
    assert [r['subject'] for r in rows] == ['drone8', 'board']
    d, b = rows
    assert d['frame'] == 42 and d['occluded'] == 0
    assert abs(d['x_m'] - 1.5) < 1e-9 and abs(d['z_m'] - 0.52) < 1e-9
    assert abs(d['yaw_deg'] - 90.0) < 1e-6
    assert b['occluded'] == 1                     # untracked objects come as all zeros
    assert vl.decode_any(data[:-3]) == []         # truncated
    assert vl.decode_any(b'\x00' * 3) == []


def test_tracker_stream_to_logger(tmp_path):
    port = free_port()
    logger = subprocess.Popen([sys.executable, str(LAPTOP / 'vicon' / 'vicon_logger.py'), '--port', str(port),
                               '--out', str(tmp_path), '--duration', '1.5'], stdout=subprocess.DEVNULL)
    import time
    time.sleep(0.5)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for f in range(50):
            s.sendto(tracker_packet(f, [('drone8', (10.0 * f, 0.0, 500.0), (0.0, 0.0, 0.01 * f))]), ('127.0.0.1', port))
            time.sleep(0.01)
    logger.wait(timeout=10)
    rows = list(csv.DictReader((tmp_path / 'vicon.csv').open()))
    assert len(rows) == 50
    assert [int(r['frame']) for r in rows] == list(range(50))
    assert abs(float(rows[-1]['x_m']) - 0.49) < 1e-9 and rows[-1]['qw'] == '' and rows[-1]['rz_rad'] != ''


def test_datastream_batches_with_fake_client(monkeypatch):
    import types
    Result = types.SimpleNamespace(Success='ok', NoFrame='none')
    fake_pv = types.SimpleNamespace(Result=Result, StreamMode=types.SimpleNamespace(ServerPush=1),
                                    PyViconDatastream=None)
    monkeypatch.setitem(sys.modules, 'pyvicon_datastream', fake_pv)

    class Client:
        frame = 0
        def connect(self, host): self.host = host; return Result.Success
        def enable_segment_data(self): pass
        def set_stream_mode(self, mode): pass
        def get_frame(self):
            self.frame += 1
            return Result.NoFrame if self.frame == 2 else Result.Success
        def get_frame_number(self): return 1000 + self.frame
        def get_latency_total(self): return 0.005
        def get_frame_rate(self): return 100.0
        def get_subject_count(self): return 1
        def get_subject_name(self, i): return 'drone8'
        def get_subject_root_segment_name(self, name): return 'drone8'
        def get_segment_global_translation(self, name, seg): return [1500.0, -250.0, 520.0]
        def get_segment_global_quaternion(self, name, seg):
            return [0.0, 0.0, math.sin(math.radians(45)), math.cos(math.radians(45))]

    client = Client()
    gen = vl.datastream_batches('172.20.10.2', client=client)
    rows, ip, received, mono, bad = next(gen)
    assert client.host == '172.20.10.2:801' and ip == '172.20.10.2' and bad == 0
    (r,) = rows
    assert r['frame'] == 1001 and r['subject'] == 'drone8' and r['occluded'] == 0
    assert abs(r['x_m'] - 1.5) < 1e-9 and abs(r['yaw_deg'] - 90.0) < 1e-6
    assert received - r['capture_unix_ns'] == 5_000_000
    assert next(gen) is None                      # NoFrame
    assert next(gen)[0][0]['frame'] == 1003
    client.get_latency_total = lambda: 1801.2      # start-up nonsense from Tracker
    assert next(gen)[0][0]['capture_unix_ns'] == ''
