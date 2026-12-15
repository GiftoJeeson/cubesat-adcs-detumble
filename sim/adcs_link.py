import binascii
import struct

SYNC = 0xA6
TYPE_SENSOR = 0x01
TYPE_COMMAND = 0x02
MAX_PAYLOAD = 24
HEADER_LEN = 5
CRC_LEN = 2


def crc16(data):
    """CRC-16/CCITT-FALSE from Python's standard library."""
    return binascii.crc_hqx(data, 0xFFFF)



def encode_frame(frame_type, seq, payload):
    """Build one frame: sync, type, sequence, length, payload, CRC."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([SYNC, frame_type]) + struct.pack(">HB", seq & 0xFFFF, len(payload)) + bytes(payload)
    return body + struct.pack(">H", crc16(body))


def encode_sensor(seq, b):
    """Magnetometer sample (three floats, tesla) from the plant to the firmware."""
    return encode_frame(TYPE_SENSOR, seq, struct.pack(">3f", *b))


def encode_command(seq, m, status, overruns, max_jitter_ms):
    """Dipole command and diagnostics from the firmware to the plant."""
    return encode_frame(TYPE_COMMAND, seq, struct.pack(">3fBHH", *m, status, overruns, max_jitter_ms))



def decode_sensor(payload):
    return struct.unpack(">3f", payload)


def decode_command(payload):
    """Returns (m, status, overruns, max_jitter_ms)."""
    values = struct.unpack(">3fBHH", payload)
    return values[:3], values[3], values[4], values[5]


class FrameParser:
    """Finds frames in a stream of bytes that may arrive in pieces, with garbage between."""

    def __init__(self):

        self.buffer = bytearray()
        self.bad_crc = 0
        self.bad_length = 0
        self.ignored_bytes = 0

    def push(self, data):
        """Add received bytes. Returns a list of (type, seq, payload) for each valid frame."""
        self.buffer += data
        frames = []
        while True:
            start = self.buffer.find(bytes([SYNC]))
            if start < 0:
                self.ignored_bytes += len(self.buffer)
                self.buffer.clear()
                break
            if start > 0:

                self.ignored_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < HEADER_LEN:
                break
            length = self.buffer[4]
            if length > MAX_PAYLOAD:
                self.bad_length += 1
                del self.buffer[:1]
                continue
            total = HEADER_LEN + length + CRC_LEN
            if len(self.buffer) < total:
                break
            frame = bytes(self.buffer[:total])
            if crc16(frame[:-CRC_LEN]) == struct.unpack(">H", frame[-CRC_LEN:])[0]:
                frame_type = frame[1]
                seq = struct.unpack(">H", frame[2:4])[0]

                frames.append((frame_type, seq, frame[HEADER_LEN:HEADER_LEN + length]))
                del self.buffer[:total]
            else:
                self.bad_crc += 1
                del self.buffer[:1]       # skip this sync byte and look for the next one
        return frames