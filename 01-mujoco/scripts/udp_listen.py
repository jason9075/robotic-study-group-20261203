"""Minimal link-pose-v1 receiver for testing: counts packets, prints rate and the latest cube pose.

    uv run python scripts/udp_listen.py [--port 15700] [--seconds 5]
"""
import argparse
import json
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=15700)
ap.add_argument("--seconds", type=float, default=5.0)
args = ap.parse_args()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", args.port))
s.settimeout(0.2)
n, last, t0 = 0, None, time.time()
while time.time() - t0 < args.seconds:
    try:
        data, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    pkt = json.loads(data)
    if pkt.get("schema") != "link-pose-v1":
        print("unknown schema!", pkt.get("schema"))
        continue
    n += 1
    last = pkt
el = time.time() - t0
print(f"received {n} packets in {el:.1f} s ({n/el:.1f} Hz)")
if last:
    print(f"last seq={last['seq']} sim_time={last['sim_time']} source={last['source']} "
          f"links={list(last['links'])} cube={last['objects'].get('cube')}")
