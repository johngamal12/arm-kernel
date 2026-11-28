"""CAN-2, CAN-5, T-13: frame layouts, checksum, alive counter, error counting (roadmap section 5.2)."""
import math
import struct

from sim import can_codec as cc


def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False


def test_0x100_layout_and_roundtrip():
    data = cc.encode_0x100((0.0123, -0.456, 0.789, -1.234))
    assert len(data) == 8
    assert struct.unpack("<hhhh", data) == (123, -456, 7890, -1234)         # 1e-4, 1e-3, 1e-4, 1e-3 per LSB
    got = cc.decode_0x100(data)
    for a, b in zip(got, (0.0123, -0.456, 0.789, -1.234)):
        assert abs(a - b) < 1e-9


def test_0x100_saturates_instead_of_wrapping():
    data = cc.encode_0x100((10.0, 100.0, -10.0, -100.0))
    assert struct.unpack("<hhhh", data) == (32767, 32767, -32768, -32768)


def test_0x100_rounds_to_nearest():
    assert struct.unpack("<h", cc.encode_0x100((0.00014, 0, 0, 0))[:2])[0] == 1
    assert struct.unpack("<h", cc.encode_0x100((0.00016, 0, 0, 0))[:2])[0] == 2


def test_non_finite_values_cannot_be_encoded():
    assert _raises(lambda: cc.encode_0x100((math.nan, 0, 0, 0)))
    assert _raises(lambda: cc.encode_0x200(math.inf, 0))


def test_0x100_wrong_length_rejected():
    assert _raises(lambda: cc.decode_0x100(bytes(7)))


def test_0x200_layout_and_checksum():
    data = cc.encode_0x200(-3.5, 7)
    assert len(data) == 4
    assert data[:2] == struct.pack("<h", -3500) and data[2] == 7
    assert data[3] == data[0] ^ data[1] ^ data[2] ^ 0xA5
    act = cc.decode_0x200(data)
    assert act.checksum_ok and act.alive == 7 and abs(act.force_n - (-3.5)) < 1e-12


def test_0x200_alive_counter_wraps_at_256():
    assert cc.decode_0x200(cc.encode_0x200(1.0, 256)).alive == 0
    assert cc.decode_0x200(cc.encode_0x200(1.0, 257)).alive == 1


def test_a_corrupted_checksum_increments_the_error_counter():
    chk = cc.ActuatorChecker()
    good = cc.encode_0x200(2.0, 0)
    assert chk.accept(good) is not None and chk.errors == 0
    bad = bytearray(cc.encode_0x200(2.0, 1))
    bad[3] ^= 0xFF
    assert chk.accept(bytes(bad)) is None
    assert chk.checksum_errors == 1 and chk.frames == 2


def test_every_single_bit_flip_is_detected():
    base = cc.encode_0x200(4.321, 9)
    for byte in range(4):
        for bit in range(8):
            flipped = bytearray(base)
            flipped[byte] ^= 1 << bit
            assert not cc.decode_0x200(bytes(flipped)).checksum_ok


def test_alive_counter_jump_is_counted_but_frame_is_used():
    chk = cc.ActuatorChecker()
    for a in (0, 1, 2):
        assert chk.accept(cc.encode_0x200(1.0, a)) is not None
    assert chk.alive_errors == 0
    assert chk.accept(cc.encode_0x200(1.0, 5)) is not None        # frames 3 and 4 were lost
    assert chk.alive_errors == 1
    assert chk.accept(cc.encode_0x200(1.0, 6)) is not None
    assert chk.alive_errors == 1


def test_alive_counter_wrap_is_not_an_error():
    chk = cc.ActuatorChecker()
    for a in (254, 255, 0, 1):
        chk.accept(cc.encode_0x200(0.0, a))
    assert chk.alive_errors == 0


def test_wrong_length_is_counted_and_dropped():
    chk = cc.ActuatorChecker()
    assert chk.accept(bytes(3)) is None and chk.length_errors == 1


def test_0x700_roundtrip():
    data = cc.encode_0x700(cc.FAULT_SAFE_STATE, 2, 3, 123_456)
    assert len(data) == 8
    f = cc.decode_0x700(data)
    assert (f.code, f.task_id, f.count, f.time_us) == (4, 2, 3, 123_456)
    assert data[:4] == bytes([4, 2, 3, 0])                          # u8, u8, u16 little-endian
