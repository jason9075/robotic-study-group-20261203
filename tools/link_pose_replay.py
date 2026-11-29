#!/usr/bin/env python3
"""Replay a recorded link-pose-v1 JSONL file over UDP in real time.

Lets a renderer (02 Bevy, 04 Unreal, ...) be developed and tested without running any physics:

    python3 tools/link_pose_replay.py common/recordings/so101_pick.jsonl            # once
    python3 tools/link_pose_replay.py common/recordings/so101_pick.jsonl --loop     # forever
    python3 tools/link_pose_replay.py rec.jsonl --target 127.0.0.1:15701 --speed 0.5

Timing follows each packet's `sim_time` (scaled by --speed). `seq` is rewritten so it keeps
increasing across loops (receivers may use it to drop stale packets). Standard library only.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time


def parse_target(s: str) -> tuple[str, int]:
    host, _, port = s.rpartition(":")
    return (host or "127.0.0.1", int(port))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("jsonl", help="link-pose-v1 recording (one JSON packet per line)")
    ap.add_argument("--target", default="127.0.0.1:15700", help="HOST:PORT (default 127.0.0.1:15700)")
    ap.add_argument("--loop", action="store_true", help="restart at the end, forever")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed factor (default 1.0)")
    ap.add_argument("--pause", type=float, default=1.0, help="seconds to hold the last pose between loops")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    packets = []
    with open(args.jsonl) as fh:
        for n, line in enumerate(fh, 1):
            line = line.strip()
            if not line:
                continue
            pkt = json.loads(line)
            if pkt.get("schema") != "link-pose-v1":
                print(f"line {n}: unexpected schema {pkt.get('schema')!r}, skipping", file=sys.stderr)
                continue
            packets.append(pkt)
    if not packets:
        print("no link-pose-v1 packets found", file=sys.stderr)
        return 1

    addr = parse_target(args.target)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t0_sim = packets[0]["sim_time"]
    dur = packets[-1]["sim_time"] - t0_sim
    if not args.quiet:
        print(f"replaying {len(packets)} packets ({dur:.2f} s sim, source={packets[0].get('source')}) "
              f"to {addr[0]}:{addr[1]} at x{args.speed}{' (loop)' if args.loop else ''}")
    seq = 0
    loops = 0
    try:
        while True:
            wall0 = time.perf_counter()
            for pkt in packets:
                due = (pkt["sim_time"] - t0_sim) / args.speed
                delay = due - (time.perf_counter() - wall0)
                if delay > 0:
                    time.sleep(delay)
                pkt["seq"] = seq
                seq += 1
                try:
                    sock.sendto(json.dumps(pkt, separators=(",", ":")).encode(), addr)
                except OSError as e:
                    print(f"send failed: {e}", file=sys.stderr)
            loops += 1
            if not args.loop:
                break
            if not args.quiet:
                print(f"loop {loops} done")
            time.sleep(max(0.0, args.pause))
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    if not args.quiet:
        print(f"sent {seq} packets")
    return 0


if __name__ == "__main__":
    sys.exit(main())
