"""Shared helpers for the SO-101 x Mini Jenga comparison (common/jenga.yaml).

Pure Python + PyYAML so that both the uv env of 01-mujoco and Gazebo's system python3 can import
it. It owns the block layout, the blocks.csv column layout and the outcome metrics, so the two
engines are always measured the same way.
"""
from __future__ import annotations

import csv
import math
import os
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
# JENGA_CONFIG=common/jenga_short.yaml selects a variant scene; its trajectory and outputs follow
# the file name: common/<stem>_trajectory.yaml and out/<stem>/
JENGA_YAML = (ROOT / os.environ.get("JENGA_CONFIG", "common/jenga.yaml")).resolve()
JENGA_TRAJ = JENGA_YAML.with_name(JENGA_YAML.stem + "_trajectory.yaml")
OUT = ROOT / "out" / JENGA_YAML.stem
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]

MOVED_M = 0.005      # a block counts as disturbed when it ends this far from its start
FALLEN_M = 0.006     # ... and as fallen when it ends this far below its start (half a block)


def load(path: Path = JENGA_YAML) -> dict:
    return yaml.safe_load(path.read_text())


def blocks(cfg: dict) -> dict[str, dict]:
    """name -> {p: [x, y, z], yaw: rad, layer: k, index: i} for every block of the initial tower."""
    lx, ly, lz = cfg["block"]["size"]
    cx, cy = cfg["tower"]["center_xy"]
    out = {}
    removed = set(cfg["tower"].get("removed", []))
    for k in range(cfg["tower"]["layers"]):
        z = lz / 2 + k * lz
        along_x = k % 2 == 0
        for i in range(3):
            off = (i - 1) * ly
            # even layers: long axis along x, blocks side by side along y (i = 0 at -y)
            # odd layers:  long axis along y, blocks side by side along x (i = 0 at -x)
            p = [cx, cy + off, z] if along_x else [cx + off, cy, z]
            if f"b{k}_{i}" in removed:
                continue
            out[f"b{k}_{i}"] = {"p": p, "yaw": 0.0 if along_x else math.pi / 2, "layer": k, "index": i}
    return out


def target_name(cfg: dict) -> str:
    t = cfg["target"]
    assert t["layer"] % 2 == 0, "the target layer must run along x (even layer index)"
    return f"b{t['layer']}_{t['index']}"


def tower_face_x(cfg: dict) -> float:
    """x of the tower face nearest the robot (where the poker enters)."""
    return cfg["tower"]["center_xy"][0] - cfg["block"]["size"][0] / 2


def yaw_quat(yaw: float) -> list[float]:
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def csv_header(names) -> list[str]:
    cols = ["t", *JOINTS]
    for n in names:
        cols += [f"{n}_{c}" for c in ("x", "y", "z", "qw", "qx", "qy", "qz")]
    return cols


# ------------------------------------------------------------------------------- outcome metrics
def read_csv(path: Path) -> tuple[list[str], list[list[float]]]:
    with open(path) as fh:
        r = csv.reader(fh)
        header = next(r)
        rows = [[float(v) for v in row] for row in r if row]
    return header, rows


def tilt_deg(qw, qx, qy, qz) -> float:
    """Angle between the block's z axis and world z."""
    zz = 1 - 2 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def outcome(path: Path, cfg: dict | None = None) -> dict:
    """Final state of a blocks.csv: how far the target went and what else moved or fell."""
    cfg = cfg or load()
    header, rows = read_csv(path)
    col = {h: i for i, h in enumerate(header)}
    start = blocks(cfg)
    tgt = target_name(cfg)
    last = rows[-1]
    moved, fallen, max_disp = [], [], 0.0
    disp = {}
    for n, b in start.items():
        p = [last[col[f"{n}_{c}"]] for c in "xyz"]
        d = math.dist(p, b["p"])
        disp[n] = d
        if n == tgt:
            continue
        max_disp = max(max_disp, d)
        if d > MOVED_M:
            moved.append(n)
        if p[2] < b["p"][2] - FALLEN_M:
            fallen.append(n)
    top = cfg["tower"]["layers"] - 1
    top_names = [n for n, b in start.items() if b["layer"] == top] or list(start)
    top_drift = sum(math.dist([last[col[f"{n}_x"]], last[col[f"{n}_y"]]], start[n]["p"][:2])
                    for n in top_names) / len(top_names)
    tq = [last[col[f"{tgt}_{c}"]] for c in ("qw", "qx", "qy", "qz")]
    tp = [last[col[f"{tgt}_{c}"]] for c in "xyz"]
    return {
        "t_end_s": round(last[0], 3),
        "target": tgt,
        "target_dx_mm": round(1000 * (tp[0] - start[tgt]["p"][0]), 1),
        "target_dz_mm": round(1000 * (tp[2] - start[tgt]["p"][2]), 1),
        "target_tilt_deg": round(tilt_deg(*tq), 1),
        "target_fell": tp[2] < start[tgt]["p"][2] - FALLEN_M,
        "others_moved": len(moved),
        "others_fallen": len(fallen),
        "max_other_disp_mm": round(1000 * max_disp, 1),
        "top_layer_drift_mm": round(1000 * top_drift, 1),
        "moved_blocks": moved,
    }
