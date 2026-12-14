import socket
import sys
import time

HOST = "127.0.0.1"
PORT = 3456
PING_COUNT = 100


def read_exact(sock, count, timeout_s):
    """Read exactly `count` bytes, or fewer if the timeout runs out."""
    data = b""
    deadline = time.time() + timeout_s
    while len(data) < count and time.time() < deadline:
        try:
            chunk = sock.recv(count - len(data))
        except socket.timeout:
            continue
        if not chunk:
            break
        data += chunk
    return data


def main():
    try:
        sock = socket.create_connection((HOST, PORT), timeout=5)
    except OSError as error:
        print(f"Could not connect to Renode on port {PORT}: {error}")
        print("Is the Renode script running, and did it create the socket terminal?")
        return 1
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    sock.settimeout(0.2)
    failures = 0

    # 1. Anything that arrives without us sending something (for example terminal negotiation bytes)
    time.sleep(0.5)
    try:
        extra = sock.recv(1024)
    except socket.timeout:
        extra = b""
    print("Unsolicited bytes after connecting:", extra.hex(" ") if extra else "none")

    # 2. One burst of all 256 byte values
    pattern = bytes(range(256))
    sock.sendall(pattern)
    echoed = read_exact(sock, len(pattern), 20.0)
    if echoed == pattern:
        print("Burst of 256 bytes: PASS")
    else:
        failures += 1
        print(f"Burst of 256 bytes: FAIL, got {len(echoed)} bytes back")
        for index, (sent, got) in enumerate(zip(pattern, echoed)):
            if sent != got:
                print(f"  first difference at byte {index}: sent {sent:02x}, got {got:02x}")
                break

    # 3. Single bytes, one at a time, with the round-trip time
    times_ms = []
    for k in range(PING_COUNT):
        value = bytes([k % 256])
        start = time.perf_counter()
        sock.sendall(value)
        reply = read_exact(sock, 1, 5.0)

        times_ms.append((time.perf_counter() - start) * 1000.0)
        if reply != value:
            failures += 1
            print(f"Single byte {k}: FAIL, sent {value.hex()}, got {reply.hex() or 'nothing'}")
            break
    else:
        print(f"{PING_COUNT} single bytes: PASS")
        print(f"Round trip: min {min(times_ms):.1f} ms, average {sum(times_ms) / len(times_ms):.1f} ms, "
              f"max {max(times_ms):.1f} ms")

    sock.close()
    print("ECHO TEST PASSED" if failures == 0 else f"ECHO TEST FAILED: {failures} problem(s)")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())