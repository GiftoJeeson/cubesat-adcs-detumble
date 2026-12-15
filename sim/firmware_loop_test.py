"""Closed-loop check of the firmware running in Renode (USART2 on TCP port 3456).

Sends magnetometer frames one at a time, waits for the matching command frame, and checks:
sequence number, CRC (via the parser), dipole limit, agreement with the Python B-dot reference,
and the overrun / jitter counters. Every 50th frame is preceded by garbage bytes and a frame
with a wrong CRC, which the firmware must ignore (ADCS-07).

Usage: python sim/firmware_loop_test.py [frames] [--expect-overruns]
"""
import os
import socket
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import adcs_link                               # noqa: E402
from bdot_controller import BdotController     # noqa: E402

HOST = "127.0.0.1"
PORT = 3456
M_MAX = 0.05
ATOL = 1e-4          # float32 firmware against float64 reference
REPLY_TIMEOUT_S = 3.0
STALL_S = 0.45       # an exchange slower than this lets the firmware's 500 ms data-age limit expire


def field(k):
    """A 30 microtesla field that slowly rotates, so B-dot is not zero."""
    angle = 0.02 * k
    return np.array([30e-6 * np.cos(angle), 20e-6 * np.sin(angle), 15e-6 * np.cos(0.5 * angle)])


def wait_for_command(sock, parser, seq):
    deadline = time.time() + REPLY_TIMEOUT_S
    while time.time() < deadline:
        try:
            data = sock.recv(256)
        except socket.timeout:
            continue
        if not data:
            return None
        for frame_type, rx_seq, payload in parser.push(data):
            if frame_type == adcs_link.TYPE_COMMAND and rx_seq == seq:
                return adcs_link.decode_command(payload)
    return None


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    frames = int(args[0]) if args else 200
    expect_overruns = "--expect-overruns" in sys.argv

    try:
        sock = socket.create_connection((HOST, PORT), timeout=5)
    except OSError as error:
        print(f"Could not connect to Renode on port {PORT}: {error}")
        return 1
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(0.2)

    parser = adcs_link.FrameParser()
    reference = BdotController()
    rng = np.random.default_rng(1)
    failures = 0
    stalls = 0
    overruns = jitter = 0
    rtts = []

    for k in range(frames):
        seq = k & 0xFFFF
        b = field(k).astype(np.float32).astype(np.float64)   # what the firmware actually receives

        if k > 0 and k % 50 == 0:
            garbage = bytes(int(x) for x in rng.integers(0, 0xA6, 7))   # no sync byte inside
            bad = bytearray(adcs_link.encode_sensor(seq, b))
            bad[-1] ^= 0xFF
            sock.sendall(garbage + bytes(bad))

        start = time.time()
        sock.sendall(adcs_link.encode_sensor(seq, b))
        reply = wait_for_command(sock, parser, seq)
        if reply is None:
            failures += 1
            print(f"frame {k}: no matching reply")
            continue
        rtt = time.time() - start
        rtts.append(rtt)
        m, status, overruns, jitter = reply

        # After a stall the firmware has dropped its data as too old (ADCS-04) and starts again
        # from a first sample, so the reference is restarted too.
        stalled = rtt > STALL_S
        if stalled:
            stalls += 1
            reference.reset()
            print(f"frame {k}: link stall, round trip {1000 * rtt:.0f} ms, reference restarted")
        expected = reference.update(b)
        expected_status = 1 if (k == 0 or stalled) else 0
        if status != expected_status:
            failures += 1
            print(f"frame {k}: status {status}, expected {expected_status} (round trip {1000 * rtt:.0f} ms)")
        if np.max(np.abs(m)) > M_MAX + 1e-6:
            failures += 1
            print(f"frame {k}: dipole {m} exceeds {M_MAX}")
        if np.max(np.abs(np.array(m) - expected)) > ATOL:
            failures += 1
            print(f"frame {k}: dipole {m} differs from reference {expected}")

    if rtts:
        print(f"Replies: {len(rtts)} of {frames}, round trip mean {1000 * np.mean(rtts):.1f} ms, "
              f"max {1000 * np.max(rtts):.1f} ms (wall clock), stalls {stalls}")
    print(f"Firmware counters: overruns {overruns}, max jitter {jitter} ms (emulated time)")
    if expect_overruns and overruns == 0:
        failures += 1
        print("Expected overruns in the stress build, got none")
    if not expect_overruns and overruns != 0:
        failures += 1
        print("Unexpected overruns")
    print("PASS" if failures == 0 else f"FAIL: {failures} problems")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
