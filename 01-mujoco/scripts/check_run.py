"""Check a run.csv against the success criterion: final cube xy within tolerance of the target.

    uv run python scripts/check_run.py ../out/01-mujoco/run.csv     (exit code 0 = pass)
"""
import csv
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
scene = yaml.safe_load(open(ROOT / "common/scene.yaml"))
tgt = scene["place_target"]["p"]
tol = scene["place_target"]["tolerance"]
path = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "out/01-mujoco/run.csv")
rows = list(csv.DictReader(open(path)))
last = rows[-1]
x, y, z = (float(last[k]) for k in ("cube_x", "cube_y", "cube_z"))
zmax = max(float(r["cube_z"]) for r in rows)
err = math.hypot(x - tgt[0], y - tgt[1])
ok = err <= tol and zmax > tgt[2] + 0.02
print(f"{path}: {len(rows)} rows, t_end={float(last['t']):.2f} s")
print(f"cube final = ({x:.5f}, {y:.5f}, {z:.5f})  target = ({tgt[0]:.3f}, {tgt[1]:.3f}, {tgt[2]:.3f})")
print(f"xy error = {err*1000:.2f} mm (tolerance {tol*1000:.0f} mm), max lift z = {zmax:.4f} m")
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
