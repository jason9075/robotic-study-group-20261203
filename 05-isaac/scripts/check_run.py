"""Check a run.csv against the success criterion in common/scene.yaml (stdlib + PyYAML).

    scripts/isaac-python.sh scripts/check_run.py [out/05-isaac/run.csv]     (exit code 0 = pass)
Same rule as 01-mujoco/scripts/check_run.py: final cube xy within tolerance and the cube was lifted.
"""
import csv
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
HEADER = ("t,shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper,"
          "cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz")
scene = yaml.safe_load(open(ROOT / "common/scene.yaml"))
tgt, tol = scene["place_target"]["p"], scene["place_target"]["tolerance"]
path = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "out/05-isaac/run.csv")
with open(path) as fh:
    header_ok = fh.readline().strip() == HEADER
rows = list(csv.DictReader(open(path)))
last = rows[-1]
x, y, z = (float(last[k]) for k in ("cube_x", "cube_y", "cube_z"))
zmax = max(float(r["cube_z"]) for r in rows)
err = math.hypot(x - tgt[0], y - tgt[1])
dts = {round(float(b["t"]) - float(a["t"]), 6) for a, b in zip(rows, rows[1:])}
ok = header_ok and err <= tol and zmax > tgt[2] + 0.02
print(f"{path}: {len(rows)} rows, t_end={float(last['t']):.2f} s, header {'OK' if header_ok else 'WRONG'}, "
      f"row spacing {sorted(dts)} s")
print(f"cube final = ({x:.5f}, {y:.5f}, {z:.5f})  target = ({tgt[0]:.3f}, {tgt[1]:.3f}, {tgt[2]:.3f})")
print(f"xy error = {err*1000:.2f} mm (tolerance {tol*1000:.0f} mm), max lift z = {zmax:.4f} m")
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
