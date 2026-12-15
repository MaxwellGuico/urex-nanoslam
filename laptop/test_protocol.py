import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from protocol import parse_telemetry


def test_parse_telemetry_includes_px4_status_fields() -> None:
    raw = struct.pack(
        "<BBfffBbf32sBHHHBBB",
        0x01,
        2,
        1.0,
        2.0,
        0.3,
        0,
        -1,
        0.5,
        b"\x00" * 32,
        0,
        0,
        0,
        0,
        1,
        6,
        0,
    )

    pkt = parse_telemetry(raw)
    assert pkt is not None
    assert pkt.px4_link_ok is True
    assert pkt.px4_hb_age_ms == 0
    assert pkt.px4_armed == 1
    assert pkt.px4_custom_main_mode == 6


@pytest.mark.parametrize("source", [0, 1])
def test_full_firmware_telemetry_attitude_extension(source):
    # Packed C layout: legacy 55 + health 9 + kinematics 16 + attitude 45.
    prefix = struct.pack(
        "<BBfffBbf32sBHHHHBBB4f", 1, 22, 1., 2., .3, 0, -1, .5,
        bytes(32), 0, 65535, 10, 20, 30, 1, 1, 6, -1., .1, .2, .3,
    )
    raw = prefix + struct.pack(
        "<9fIIB", .5, -.5, .5, -.5, .1, -.2, .3, -.4, .6,
        123456, 123457, source,
    )
    assert len(raw) == 125
    pkt = parse_telemetry(raw)
    assert pkt is not None
    assert (pkt.q_w, pkt.q_x, pkt.q_y, pkt.q_z) == (.5, -.5, .5, -.5)
    assert (pkt.roll_rate, pkt.pitch_rate, pkt.yaw_rate) == pytest.approx((.1, -.2, .3))
    assert (pkt.roll_rad, pkt.pitch_rad) == pytest.approx((-.4, .6))
    assert pkt.px4_pos_boot_ms == 123456
    assert pkt.px4_att_boot_ms == 123457
    assert pkt.q_from_px4 == source
    # Older firmware and an incomplete extension must not fabricate attitude.
    for length in (55, 64, 80, 124):
        older = parse_telemetry(raw[:length])
        assert older is not None
        assert older.q_w is None
        assert older.q_from_px4 is None


def test_tof_integration_extension():
    # 125 bytes up to attitude, + 40 timing (165), + 1 ToF integration byte (166)
    prefix = struct.pack(
        "<BBfffBbf32sBHHHHBBB4f", 1, 8, 1., 2., .3, 0, -1, .5,
        bytes(32), 0, 65535, 10, 20, 30, 1, 1, 6, -1., .1, .2, .3,
    ) + struct.pack("<9fIIB", .5, -.5, .5, -.5, .1, -.2, .3, -.4, .6, 1, 2, 1)
    timing = struct.pack("<QqIIHBBIBBBBI", 1, 2, 3, 4, 5, 1, 0, 9, 0, 8, 15, 0, 77)
    raw = prefix + timing + struct.pack("<B", 20)
    assert len(raw) == 166
    pkt = parse_telemetry(raw)
    assert (pkt.tof_side, pkt.tof_hz, pkt.tof_integration_ms, pkt.boot_id) == (8, 15, 20, 77)
    assert pkt.battery_v is None   # 166-byte packet: no battery field
    full = parse_telemetry(raw + struct.pack("<H", 11870))
    assert abs(full.battery_v - 11.87) < 1e-9
    assert parse_telemetry(raw + struct.pack("<H", 0)).battery_v is None
    # 165-byte packets from older firmware have no integration field
    assert parse_telemetry(raw[:165]).tof_integration_ms is None


def test_head_packet_roundtrip():
    """Wall-direction heading state packet (main/wifi_task.c, type 0x48)."""
    from experiment_protocol import HEAD_FIELDS, parse_head
    raw = struct.pack('<BBIQ5fBBII', 0x48, 8, 0xDEADBEEF, 123456789012, 12.5, -1.25, -0.05, 98.7, 8.2, 2, 1, 2524, 2555)
    assert len(raw) == 44
    h = parse_head(raw)
    assert h is not None
    assert (h['drone_id'], h['boot_id'], h['esp_us'], h['nref'], h['sending'], h['matched'], h['seen']) == \
        (8, 0xDEADBEEF, 123456789012, 2, 1, 2524, 2555)
    assert h['psi_deg'] == pytest.approx(12.5) and h['corr_deg'] == pytest.approx(-1.25)
    assert h['rate_dps'] == pytest.approx(-0.05) and h['ref0_deg'] == pytest.approx(98.7)
    assert list(h) == list(HEAD_FIELDS)
    assert parse_head(raw[:-1]) is None            # truncated
    assert parse_head(b'\x01' + raw[1:]) is None   # telemetry, not a head packet
