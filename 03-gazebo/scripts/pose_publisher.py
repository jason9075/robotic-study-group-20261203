#!/usr/bin/env python3
"""Gazebo -> link-pose-v1 UDP bridge (common/SPEC.md). Physics side of demo 04 (Gazebo + Unreal).

Reads every entity pose from /world/so101_pick/pose/info (gz.msgs.Pose_V, published by the
SceneBroadcaster at ~60 Hz of sim time), resolves which entity is which with the
/world/so101_pick/scene/info service (gz.msgs.Scene: model -> link tree with ids), and sends one
JSON datagram per pose/info message:

  sim_time: trajectory time = Gazebo sim time - t0 (t0 = sim time when the controller started this
            run; 0 for the first run of a fresh world, which starts paused at iteration 0)
  links   : every SO-101 link, keyed by URDF link name, pose of the URDF link frame in world
            (pose/info gives links relative to their model; we compose with the model pose)
  objects : non-robot dynamic models known to Gazebo -- here only "cube" (absent in the
            render-only scene, because Gazebo then has no cube at all). Static scenery (table,
            target marker, cameras) is not sent.

Run standalone next to a running world (any controller):
  python3 scripts/pose_publisher.py --target 127.0.0.1:15700 [--record out.jsonl]
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gzcommon as G  # noqa: E402

OBJECT_SIZES = {"cube": [0.03, 0.03, 0.03]}
STATIC = {"table", "place_target", "cameras", "ground_plane"}


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw]


def qrot(q, v):
    w, x, y, z = q
    p = qmul(qmul(q, [0.0, *v]), [w, -x, -y, -z])
    return p[1:]


def compose(pa, qa, pb, qb):
    r = qrot(qa, pb)
    return [pa[0] + r[0], pa[1] + r[1], pa[2] + r[2]], qmul(qa, qb)


class PosePublisher:
    def __init__(self, node, target: tuple[str, int], record: Path | None = None, source: str = "gazebo-dart"):
        self.node = node
        self.target = target
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.source = source
        self.record = open(record, "w") if record else None
        self.lock = threading.Lock()
        self.map_ok = False
        self.links: dict[int, tuple[int, str]] = {}   # link id -> (model id, link name) for the robot
        self.models: dict[int, str] = {}              # model id -> name
        self.robot_id = None
        self.last_refresh = 0.0
        self.sent = 0
        # Gazebo sim time at trajectory t = 0. controller.py sets it at the start of every run, so
        # the packet's sim_time is TRAJECTORY time on every loop, like 01-mujoco (which resets its
        # MjData per loop) and the replayed recording. Without it, loop 2+ sent t0 + t (e.g. 31.2 s
        # for t = 8.2 s) and the renderer HUD / sim-time shots no longer meant trajectory time.
        self.t0 = 0.0

    def refresh_map(self) -> bool:
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.scene_pb2 import Scene
        ok, sc = self.node.request(f"/world/{G.WORLD}/scene/info", Empty(), Empty, Scene, 3000)
        if not ok:
            return False
        links, models, robot = {}, {}, None
        for m in sc.model:
            models[m.id] = m.name
            if m.name == G.MODEL:
                robot = m.id
                for l in m.link:
                    links[l.id] = (m.id, l.name)
        with self.lock:
            self.links, self.models, self.robot_id = links, models, robot
            self.map_ok = robot is not None
        self.last_refresh = time.time()
        return self.map_ok

    def start(self):
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.refresh_map()
        self.node.subscribe(Pose_V, f"/world/{G.WORLD}/pose/info", self.on_poses)

    def stop(self):
        try:
            self.node.unsubscribe(f"/world/{G.WORLD}/pose/info")
        except Exception:
            pass
        if self.record:
            self.record.close()
            self.record = None

    def on_poses(self, msg):
        with self.lock:
            links, models, robot = self.links, self.models, self.robot_id
        poses = {}
        for p in msg.pose:
            poses[p.id] = ([p.position.x, p.position.y, p.position.z],
                           [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z])
        # models appear/disappear across world resets or spawns: re-resolve now and then
        unknown = robot is None or robot not in poses or any(i not in poses for i in links)
        if unknown and time.time() - self.last_refresh > 1.0:
            threading.Thread(target=self.refresh_map, daemon=True).start()
            if robot is None:
                return
        if robot not in poses:
            return
        mp, mq = poses[robot]
        out_links = {}
        for lid, (_mid, lname) in links.items():
            if lid in poses:
                p, q = compose(mp, mq, *poses[lid])
                out_links[lname] = {"p": [round(x, 6) for x in p], "q": [round(x, 7) for x in q]}
        objects = {}
        for mid, name in models.items():
            if mid == robot or name in STATIC or mid not in poses:
                continue
            p, q = poses[mid]
            o = {"p": [round(x, 6) for x in p], "q": [round(x, 7) for x in q]}
            if name in OBJECT_SIZES:
                o["size"] = OBJECT_SIZES[name]
            objects[name] = o
        self.seq += 1
        pkt = {"schema": "link-pose-v1", "source": self.source, "seq": self.seq,
               "sim_time": round(G.stamp_s(msg.header) - self.t0, 4), "links": out_links, "objects": objects}
        data = json.dumps(pkt, separators=(",", ":"))
        try:
            self.sock.sendto(data.encode(), self.target)
            self.sent += 1
        except OSError:
            pass
        if self.record:
            self.record.write(data + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--target", default="127.0.0.1:15700", help="HOST:PORT of the renderer")
    ap.add_argument("--record", type=Path, help="also write every packet to this JSONL file")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N wall seconds (0 = forever)")
    ap.add_argument("--partition", help="gz transport partition (default $GZ_PARTITION or 'so101')")
    a = ap.parse_args()
    G.apply_env(a.partition)
    from gz.transport13 import Node
    node = Node()
    host, port = a.target.rsplit(":", 1)
    print(f"[pose_publisher] waiting for world '{G.WORLD}' (GZ_PARTITION={G.gz_env(a.partition)['GZ_PARTITION']})")
    if not G.wait_for_service(node, f"/world/{G.WORLD}/scene/info", 120):
        sys.exit("world not found")
    pub = PosePublisher(node, (host, int(port)), a.record)
    pub.start()
    print(f"[pose_publisher] streaming link-pose-v1 -> {a.target}")
    t0 = time.time()
    try:
        while not a.seconds or time.time() - t0 < a.seconds:
            time.sleep(1.0)
            print(f"[pose_publisher] sent {pub.sent} packets, seq {pub.seq}", flush=True)
    except KeyboardInterrupt:
        pass
    pub.stop()


if __name__ == "__main__":
    main()
