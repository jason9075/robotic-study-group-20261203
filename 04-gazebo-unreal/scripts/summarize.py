#!/usr/bin/env python3
"""Summarise what each scene mode's Gazebo run.csv shows -> out/04-gazebo-unreal/<mode>/summary.json
and out/04-gazebo-unreal/summary.json (all modes found).   python3 scripts/summarize.py [mode ...]"""
import csv
import json
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "out/04-gazebo-unreal"
MODES = ["matched", "render-only", "physics-only"]
scene = yaml.safe_load((ROOT / "common/scene.yaml").read_text())
tgt, tol = scene["place_target"]["p"], scene["place_target"]["tolerance"]


def summarize(mode):
    path = OUT / mode / "run.csv"
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(path))]
    at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))  # noqa: E731
    hold = [r for r in rows if 6.0 <= r["t"] <= 10.5]          # trajectory: closed 5.7 s, opens ~11 s
    has_cube = not math.isnan(rows[0]["cube_z"])
    s = {"mode": mode, "csv": str(path), "rows": len(rows), "t_end": rows[-1]["t"],
         "gazebo_has_cube": has_cube,
         "gripper_at_8.2s_rad": round(at(8.2)["gripper"], 4),
         "gripper_hold_min_max_rad": [round(min(r["gripper"] for r in hold), 4),
                                      round(max(r["gripper"] for r in hold), 4)]}
    if has_cube:
        z0 = rows[0]["cube_z"]
        last = rows[-1]
        s.update({"cube_start": [round(rows[0][k], 4) for k in ("cube_x", "cube_y", "cube_z")],
                  "cube_end": [round(last[k], 4) for k in ("cube_x", "cube_y", "cube_z")],
                  "cube_z_at_8.2s": round(at(8.2)["cube_z"], 4),
                  "cube_max_z": round(max(r["cube_z"] for r in rows), 4),
                  "lifted": max(r["cube_z"] for r in rows) > z0 + 0.02})
        err = math.hypot(last["cube_x"] - tgt[0], last["cube_y"] - tgt[1])
        s["place_err_xy_m"] = round(err, 5)
        s["placed"] = bool(s["lifted"] and err <= tol)
    else:
        s["note"] = "no cube in Gazebo: cube columns are NaN; the gripper closes to its limit"
    (OUT / mode / "summary.json").write_text(json.dumps(s, indent=1))
    return s


modes = sys.argv[1:] or [m for m in MODES if (OUT / m / "run.csv").exists()]
for m in modes:
    print(json.dumps(summarize(m)))
allm = {m: json.loads((OUT / m / "summary.json").read_text()) for m in MODES if (OUT / m / "summary.json").exists()}
(OUT / "summary.json").write_text(json.dumps(allm, indent=1))
