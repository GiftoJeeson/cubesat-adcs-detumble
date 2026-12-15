import socket
import time

import numpy as np

import adcs_link

STALL_S = 0.45       # slower than this and the firmware's 500 ms data-age limit may have expired
REPLY_TIMEOUT_S = 3.0


class FirmwareController:
    """The firmware in Renode (USART2 on a TCP port), used like the Python controller.

    Each update() sends one sensor frame and waits for the command frame with the same sequence
    number. The plant stays in lock-step with the firmware, so this checks the control path and
    the protocol, not real-time pacing.
    """

    def __init__(self, host="127.0.0.1", port=3456):
        try:
            self.sock = socket.create_connection((host, port), timeout=5)
        except OSError as error:
            raise SystemExit(f"Could not connect to Renode on port {port}: {error}")
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.2)
        self.parser = adcs_link.FrameParser()
        self.seq = 0
        self.rejected = 0            # frames the firmware answered with status "bad data"
        self.stalls = 0              # exchanges slower than STALL_S
        self.overruns = 0
        self.max_jitter_ms = 0

    def update(self, b_meas, age_s=0.0):
        """Send one magnetometer sample and return the firmware's dipole command."""
        self.seq = (self.seq + 1) & 0xFFFF
        b32 = np.asarray(b_meas, dtype=np.float32)
        start = time.time()
        self.sock.sendall(adcs_link.encode_sensor(self.seq, b32))
        deadline = start + REPLY_TIMEOUT_S
        while time.time() < deadline:
            try:
                data = self.sock.recv(256)
            except socket.timeout:
                continue
            if not data:
                raise RuntimeError("Renode closed the connection.")
            for frame_type, rx_seq, payload in self.parser.push(data):
                if frame_type == adcs_link.TYPE_COMMAND and rx_seq == self.seq:
                    m, status, self.overruns, self.max_jitter_ms = adcs_link.decode_command(payload)
                    if time.time() - start > STALL_S:
                        self.stalls += 1
                    if status == 2:
                        self.rejected += 1
                    return np.array(m, dtype=float)
        raise RuntimeError(f"No reply from the firmware for sequence {self.seq}.")

    def close(self):
        self.sock.close()
