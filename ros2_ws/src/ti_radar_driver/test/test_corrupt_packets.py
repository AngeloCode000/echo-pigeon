import struct

from ti_radar_driver.tlv_parser import DetectedPoint, TlvParser, build_frame


def test_oversized_tlv_rejected_and_next_frame_recovers():
    bad = bytearray(build_frame(1, [DetectedPoint(1, 2, 3, 4)]))
    struct.pack_into('<I', bad, 44, 65535)
    frames = TlvParser().feed(bytes(bad) + build_frame(2, []))
    assert [frame.frame_number for frame in frames] == [2]


def test_incomplete_tlv_header_rejected():
    bad = bytearray(build_frame(1, []))
    struct.pack_into('<I', bad, 32, 3)
    assert TlvParser().feed(bytes(bad)) == []


def test_point_count_mismatch_rejected():
    bad = bytearray(build_frame(1, [DetectedPoint(1, 2, 3, 4)]))
    struct.pack_into('<I', bad, 28, 2)
    assert TlvParser().feed(bytes(bad)) == []


def test_side_info_count_mismatch_rejected():
    bad = bytearray(build_frame(1, [DetectedPoint(1, 2, 3, 4)]))
    struct.pack_into('<I', bad, 68, 0)
    assert TlvParser().feed(bytes(bad)) == []


def test_unaligned_point_payload_rejected():
    bad = bytearray(build_frame(1, [DetectedPoint(1, 2, 3, 4)], False))
    bad.append(0)
    struct.pack_into('<I', bad, 12, len(bad))
    struct.pack_into('<I', bad, 44, 17)
    assert TlvParser().feed(bytes(bad)) == []


def test_valid_packet_padding_and_optional_side_info():
    data = bytearray(build_frame(1, [DetectedPoint(1, 2, 3, 4)], False))
    data.extend(b'\0' * 12)
    struct.pack_into('<I', data, 12, len(data))
    assert len(TlvParser().feed(bytes(data))[0].points) == 1
