#!/usr/bin/env python3
"""NTP server for the tests:  ntpd.py <port> <file>. Its time goes 2.7% slower than the
real one, so for the IOC its own clock is 2.7% fast, as on dante064. The time at the
start is right. No answers while the file exists."""
import os
import socket
import struct
import sys
import time

RATE = 1 / 1.027
start, mono = time.time(), time.monotonic()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", int(sys.argv[1])))
print(f"{start:.6f} {mono:.6f}", flush=True)
while True:
    data, peer = s.recvfrom(512)
    if len(data) < 48 or os.path.exists(sys.argv[2]):
        continue
    now = start + (time.monotonic() - mono) * RATE + 2208988800
    stamp = struct.pack("!II", int(now), int(now % 1 * 2**32))
    s.sendto(bytes([0x24, 2, 6, 0xEC]) + bytes(12) + stamp + data[40:48] + stamp + stamp, peer)
