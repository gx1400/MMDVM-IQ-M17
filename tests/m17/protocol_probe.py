#!/usr/bin/env python3
"""Talk MMDVM protocol v2 to a running MMDVM-IQ over UDP, as MMDVMHost would,
and check the M17 parts: capability bit, config enable, mode change, status
space, and that M17 frames are accepted. Run MMDVM-IQ first with
tests/m17/probe.ini (Driver=Multi, so no SDR is needed).

Usage: protocol_probe.py [modem_host] [modem_port] [local_port]
"""
import socket
import sys
import time

MODEM = (sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1",
         int(sys.argv[2]) if len(sys.argv) > 2 else 3334)
LOCAL_PORT = int(sys.argv[3]) if len(sys.argv) > 3 else 3335

GET_VERSION, GET_STATUS, SET_CONFIG, SET_MODE = 0x00, 0x01, 0x02, 0x03
M17_LINK_SETUP, M17_STREAM, M17_EOT = 0x45, 0x46, 0x49
ACK, NAK = 0x70, 0x7F

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", LOCAL_PORT))
sock.settimeout(1.0)
failures = 0


def check(ok, what):
    global failures
    print(f"  [{'PASS' if ok else 'FAIL'}] {what}")
    if not ok:
        failures += 1


def send(cmd, payload=b""):
    frame = bytes([0xE0, len(payload) + 3, cmd]) + payload
    sock.sendto(frame, MODEM)


def recv(want=None, timeout=1.0):
    end = time.time() + timeout
    while time.time() < end:
        try:
            data, _ = sock.recvfrom(1024)
        except socket.timeout:
            continue
        if want is None or data[2] in want:
            return data
    return None


def config(m17=True, mode=0):
    # Modem-side data[] layout, as MMDVMHost's setConfig2() builds it (37 bytes)
    d = bytearray(37)
    d[1] = 0x04 | (0x40 if m17 else 0x00)   # YSF + M17
    d[3] = 10                                 # TX delay, 100 ms
    d[4] = mode
    d[14] = 50                                # M17 TX level (ignored by MMDVM-IQ)
    d[20] = 4                                 # YSF TX hang
    d[23] = 5                                 # M17 TX hang
    d[26] = 1                                 # DMR colour code
    return bytes(d)


print(f"Probing MMDVM-IQ at {MODEM[0]}:{MODEM[1]}")

send(GET_VERSION)
r = recv({GET_VERSION})
check(r is not None, "GET_VERSION answered")
if r:
    print(f"    protocol {r[3]}, caps1 0x{r[4]:02X}, '{r[7:].decode(errors='replace')}'")
    check(r[4] & 0x20 == 0x20, "capability byte advertises M17 (0x20)")

send(SET_CONFIG, config(m17=True))
r = recv({ACK, NAK})
check(r is not None and r[2] == ACK, "SET_CONFIG with M17 enabled is ACKed")

send(GET_STATUS)
r = recv({GET_STATUS})
check(r is not None and r[12] > 0, f"status reports M17 TX space (byte 12 = {r[12] if r else None})")

send(SET_MODE, bytes([7]))
r = recv({ACK, NAK})
check(r is not None and r[2] == ACK, "SET_MODE M17 (7) is ACKed")

send(GET_STATUS)
r = recv({GET_STATUS})
check(r is not None and r[3] == 7, f"status reports mode 7 (got {r[3] if r else None})")
space_before = r[12] if r else 0

lsf = bytes([0x00, 0x55, 0xF7]) + bytes(range(46))
send(M17_LINK_SETUP, lsf)
stream = bytes([0x00, 0xFF, 0x5D]) + bytes(46)
for _ in range(3):
    send(M17_STREAM, stream)
r = recv({NAK}, timeout=0.5)
check(r is None, "LSF and stream frames accepted (no NAK)")

send(M17_STREAM, stream[:20])
r = recv({NAK}, timeout=1.0)
check(r is not None and r[3] == M17_STREAM, "short M17 frame is NAKed")

send(GET_STATUS)
r = recv({GET_STATUS})
check(r is not None, f"status after frames: M17 space {space_before} -> {r[12] if r else None}, tx={r[4] & 1 if r else None}")

send(SET_MODE, bytes([0]))
recv({ACK, NAK})
send(SET_CONFIG, config(m17=False))
recv({ACK, NAK})
send(SET_MODE, bytes([7]))
r = recv({ACK, NAK})
check(r is not None and r[2] == NAK, "SET_MODE M17 is NAKed when M17 is disabled in config")

print("ALL PASSED" if failures == 0 else f"FAILED ({failures})")
sys.exit(1 if failures else 0)
