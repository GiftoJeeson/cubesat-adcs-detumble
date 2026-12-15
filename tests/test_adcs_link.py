import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

import adcs_link as link

# A frame worked out by hand: sequence 0x0102, field (1.0, -2.0, 0.5)
# 1.0 = 3F800000, -2.0 = C0000000, 0.5 = 3F000000 (IEEE 754, most significant byte first)
PINNED_BODY = bytes.fromhex("A6010102" "0C" "3F800000C00000003F000000")


class TestEncoding(unittest.TestCase):
    def test_crc_matches_the_published_value(self):
        self.assertEqual(link.crc16(b"123456789"), 0x29B1)

    def test_sensor_frame_layout(self):
        frame = link.encode_sensor(0x0102, (1.0, -2.0, 0.5))
        self.assertEqual(len(frame), 19)
        self.assertEqual(frame[:-2], PINNED_BODY)
        self.assertEqual(int.from_bytes(frame[-2:], "big"), link.crc16(PINNED_BODY))

    def test_sequence_number_wraps_at_16_bits(self):
        frame = link.encode_sensor(0x10001, (0.0, 0.0, 0.0))
        self.assertEqual(frame[2:4], bytes([0x00, 0x01]))

    def test_payload_too_long_is_refused(self):
        with self.assertRaises(ValueError):
            link.encode_frame(link.TYPE_SENSOR, 1, bytes(25))

    def test_command_round_trip(self):
        frame = link.encode_command(7, (0.01, -0.02, 0.03), 2, 513, 4)
        parser = link.FrameParser()
        [(frame_type, seq, payload)] = parser.push(frame)
        m, status, overruns, jitter = link.decode_command(payload)
        self.assertEqual((frame_type, seq, status, overruns, jitter), (link.TYPE_COMMAND, 7, 2, 513, 4))
        for sent, got in zip((0.01, -0.02, 0.03), m):
            self.assertAlmostEqual(sent, got, places=6)      # float32 rounding


class TestParser(unittest.TestCase):
    def test_frame_arriving_in_pieces(self):
        frame = link.encode_sensor(5, (1.0, -2.0, 0.5))
        parser = link.FrameParser()
        found = []
        for index in range(len(frame)):
            found += parser.push(frame[index:index + 1])
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0][1], 5)
        self.assertEqual(link.decode_sensor(found[0][2]), (1.0, -2.0, 0.5))

    def test_garbage_before_a_frame_is_skipped(self):
        parser = link.FrameParser()
        found = parser.push(b"\x00\x11\x22" + link.encode_sensor(1, (1.0, 1.0, 1.0)))
        self.assertEqual(len(found), 1)
        self.assertEqual(parser.ignored_bytes, 3)

    def test_two_frames_back_to_back(self):
        data = link.encode_sensor(1, (1.0, 0.0, 0.0)) + link.encode_sensor(2, (0.0, 1.0, 0.0))
        found = link.FrameParser().push(data)
        self.assertEqual([seq for _, seq, _ in found], [1, 2])

    def test_a_damaged_frame_is_dropped_and_the_next_one_is_found(self):
        good = link.encode_sensor(2, (1.0, 2.0, 3.0))
        bad = bytearray(link.encode_sensor(1, (1.0, 2.0, 3.0)))
        bad[8] ^= 0x01
        parser = link.FrameParser()
        found = parser.push(bytes(bad) + good)
        self.assertEqual([seq for _, seq, _ in found], [2])
        self.assertGreaterEqual(parser.bad_crc, 1)

    def test_sync_byte_inside_the_payload_is_not_a_new_frame(self):
        frame = link.encode_frame(link.TYPE_SENSOR, 9, bytes([0xA6] * 12))
        found = link.FrameParser().push(frame)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0][2], bytes([0xA6] * 12))

    def test_impossible_length_is_rejected(self):
        parser = link.FrameParser()
        found = parser.push(bytes([0xA6, 0x01, 0x00, 0x01, 0xFF]) + link.encode_sensor(3, (0.0, 0.0, 1.0)))
        self.assertEqual([seq for _, seq, _ in found], [3])
        self.assertGreaterEqual(parser.bad_length, 1)


if __name__ == "__main__":
    unittest.main()