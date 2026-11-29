#!/usr/bin/env python3
"""Check a run.csv against the shared success criterion and print tracking stats.

    python3 scripts/check_run.py ../out/03-gazebo/run.csv [--json result.json]   (exit 0 = PASS)

PASS = cube lifted > 2 cm above its start height AND final cube xy within scene.yaml tolerance of
the place target. Also reports joint tracking error vs. common/trajectory.yaml (measured - target).
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gzcommon as G  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("csv", type=Path, nargs="?", default=G.OUT / "run.csv")
ap.add_argument("--json", type=Path)
a = ap.parse_args()

scene = yaml.safe_load((G.ROOT / "common/scene.yaml").read_text())
tgt = scene["place_target"]["p"]
tol = scene["place_target"]["tolerance"]
rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(a.csv))]
traj = G.Trajectory()
last = rows[-1]
res = {"csv": str(a.csv), "rows": len(rows), "t_end": last["t"]}
err_max = {j: 0.0 for j in G.JOINTS}
for r in rows:
    q = traj(r["t"])
    for j, qt in zip(G.JOINTS, q):
        if j == "gripper" and 5.0 < r["t"] < 11.6:
            continue  # gripper is commanded through the cube on purpose while holding it
        err_max[j] = max(err_max[j], abs(r[j] - qt))
res["max_tracking_err_deg"] = {j: round(math.degrees(e), 2) for j, e in err_max.items()}
if math.isnan(last["cube_x"]):
    res.update(success=False, note="no cube in the physics scene (render-only)")
    print(json.dumps(res, indent=1))
    sys.exit(1)
x, y, z = last["cube_x"], last["cube_y"], last["cube_z"]
w, qx, qy, qz = last["cube_qw"], last["cube_qx"], last["cube_qy"], last["cube_qz"]
zmax = max(r["cube_z"] for r in rows)
grip_hold = [r["gripper"] for r in rows if 6.0 <= r["t"] <= 10.0]
err = math.hypot(x - tgt[0], y - tgt[1])
tilt = math.degrees(2 * math.acos(min(1.0, math.sqrt(w * w + qz * qz))))
yaw = math.degrees(2 * math.atan2(qz, w))
yaw = (yaw + 45) % 90 - 45
start = scene["cube"]["start"]["p"]
ok = err <= tol and zmax > start[2] + 0.02
res.update(cube_final=[round(x, 5), round(y, 5), round(z, 5)], target=tgt, err_xy_m=round(err, 5),
           tilt_deg=round(tilt, 2), yaw_mod90_deg=round(yaw, 2), max_cube_z=round(zmax, 4),
           moved_m=round(math.hypot(x - start[0], y - start[1]), 5),
           gripper_while_holding_rad=[round(min(grip_hold), 3), round(max(grip_hold), 3)] if grip_hold else None,
           success=ok)
print(json.dumps(res, indent=1))
print(f"cube final = ({x:.5f}, {y:.5f}, {z:.5f})  target = ({tgt[0]:.3f}, {tgt[1]:.3f}, {tgt[2]:.3f})")
print(f"xy error = {err*1000:.2f} mm (tol {tol*1000:.0f} mm), max lift z = {zmax:.4f} m")
print("PASS" if ok else "FAIL")
if a.json:
    a.json.write_text(json.dumps(res, indent=1) + "\n")
sys.exit(0 if ok else 1)
