"""link-pose-v1 packet construction and UDP publishing (see common/SPEC.md)."""

from __future__ import annotations

import json
import socket

import mujoco
import numpy as np

from .common import LINKS

SCHEMA = "link-pose-v1"
DEFAULT_ADDR = ("127.0.0.1", 15700)


def parse_addr(s: str | None) -> tuple[str, int]:
    if not s:
        return DEFAULT_ADDR
    if ":" in s:
        h, p = s.rsplit(":", 1)
        return (h or DEFAULT_ADDR[0], int(p))
    if s.isdigit():
        return (DEFAULT_ADDR[0], int(s))
    return (s, DEFAULT_ADDR[1])


def _r(v, n=6):
    return [round(float(x), n) + 0.0 for x in v]  # +0.0 turns -0.0 into 0.0


class PacketBuilder:
    def __init__(self, m: mujoco.MjModel, objects: dict[str, list[float]], source: str = "mujoco"):
        self.m = m
        self.source = source
        self.link_ids = {n: m.body(n).id for n in LINKS}
        # objects: name -> size; only those that exist in this physics scene are reported
        self.obj_ids = {}
        for name, size in objects.items():
            try:
                self.obj_ids[name] = (m.body(name).id, list(size))
            except KeyError:
                pass
        self.seq = 0

    def build(self, d: mujoco.MjData, sim_time: float) -> dict:
        links = {n: {"p": _r(d.xpos[i]), "q": _r(d.xquat[i])} for n, i in self.link_ids.items()}
        objs = {}
        for n, (i, size) in self.obj_ids.items():
            q = np.array(d.xquat[i])
            objs[n] = {"p": _r(d.xpos[i]), "q": _r(q / np.linalg.norm(q)), "size": size}
        pkt = {"schema": SCHEMA, "source": self.source, "seq": self.seq,
               "sim_time": round(float(sim_time), 6), "links": links, "objects": objs}
        self.seq += 1
        return pkt


class UdpPublisher:
    def __init__(self, addr: tuple[str, int]):
        self.addr = addr
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, pkt: dict | str) -> None:
        data = pkt if isinstance(pkt, str) else json.dumps(pkt, separators=(",", ":"))
        try:
            self.sock.sendto(data.encode(), self.addr)
        except OSError:
            pass  # nobody listening / transient: UDP is fire-and-forget

    def close(self) -> None:
        self.sock.close()
