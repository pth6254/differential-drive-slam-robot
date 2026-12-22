import struct

from dd_base.yd_lidar import angle_correction, parse_packet


def packet(ct, first, last, samples):
    words = [0x55AA, ct | len(samples) << 8, int(first * 64) << 1 | 1, int(last * 64) << 1 | 1, 0, *samples]
    for i, w in enumerate(words):
        if i != 4:
            words[4] ^= w
    return struct.pack(f'<{len(words)}H', *words)


def test_points_across_zero():
    new_turn, pts = parse_packet(packet(0, 350.0, 10.0, [4000, 0, 4000]))
    assert not new_turn
    assert [mm for _, mm in pts] == [1000.0, 1000.0]            # 0 은 측정 실패라 빠진다
    corr = angle_correction(1000.0)
    assert abs(pts[0][0] - (350.0 + corr)) < 0.02
    assert abs(pts[1][0] - (10.0 + corr)) < 0.02


def test_turn_start_and_checksum():
    p = packet(1, 0.0, 0.0, [4000])
    assert parse_packet(p)[0]
    assert parse_packet(p[:-1] + bytes([p[-1] ^ 1])) is None
