#!/usr/bin/env python3
"""Minimal link-pose-v1 receiver for testing demo 03's publisher (stdlib only).

    python3 scripts/udp_listen.py [--port 15700] [--seconds 5] [--save packets.jsonl]

Prints packet rate (wall and sim time), link names, objects, and the latest cube pose.
"""
import argparse
import json
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=15700)
ap.add_argument("--seconds", type=float, default=5.0)
ap.add_argument("--save", help="write received packets to this JSONL file")
a = ap.parse_args()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", a.port))
s.settimeout(0.2)
out = open(a.save, "w") if a.save else None
n, first, last, t0 = 0, None, None, time.time()
while time.time() - t0 < a.seconds:
    try:
        data, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    pkt = json.loads(data)
    if pkt.get("schema") != "link-pose-v1":
        print("unknown schema!", pkt.get("schema"))
        continue
    n += 1
    first = first or pkt
    last = pkt
    if out:
        out.write(data.decode() + "\n")
el = time.time() - t0
print(f"received {n} packets in {el:.1f} s wall ({n / el:.1f} Hz)")
if last:
    dt = last["sim_time"] - first["sim_time"]
    if dt > 0:
        print(f"sim time {first['sim_time']:.3f} -> {last['sim_time']:.3f} s: {(last['seq'] - first['seq']) / dt:.1f} packets per sim second")
    print(f"last seq={last['seq']} source={last['source']} links({len(last['links'])})={list(last['links'])}")
    print(f"objects={list(last['objects'])} cube={last['objects'].get('cube')}")
