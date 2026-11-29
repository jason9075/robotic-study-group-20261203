#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "matplotlib", "pyyaml"]
# ///
"""Overlay any number of run.csv files (SPEC "Log" format) and save a PNG.

    uv run tools/compare.py out/01-mujoco/run.csv out/03-gazebo/run.csv out/05-isaac/run.csv
    uv run tools/compare.py out/*/run.csv -o out/compare.png --labels mujoco gazebo isaac

The figure has: one panel per joint (measured positions, plus the trajectory targets from
common/trajectory.yaml as a dashed black line), cube height over time, cube top-down xy path
(with start and place target from common/scene.yaml), and a final-placement error table.
The table is also printed to stdout (markdown).
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
HEADER = ["t", *JOINTS, "cube_x", "cube_y", "cube_z", "cube_qw", "cube_qx", "cube_qy", "cube_qz"]


def load_csv(path: Path) -> dict[str, np.ndarray]:
    with open(path) as fh:
        rd = csv.reader(fh)
        header = next(rd)
        if header != HEADER:
            print(f"warning: {path}: header differs from SPEC:\n  {header}", file=sys.stderr)
        rows = [r for r in rd if r]
    arr = np.array([[float(x) if x not in ("", "nan") else np.nan for x in r] for r in rows])
    return {h: arr[:, i] for i, h in enumerate(header)}


def label_for(path: Path) -> str:
    # out/<demo>/run.csv -> <demo>; otherwise file stem
    return path.parent.name if path.name == "run.csv" else path.stem


def load_traj(path: Path):
    try:
        doc = yaml.safe_load(open(path))
        t = np.array([k["t"] for k in doc["keyframes"]], float)
        q = np.array([[k["q"][j] for j in JOINTS] for k in doc["keyframes"]], float)
        return t, q
    except Exception as e:  # noqa: BLE001
        print(f"note: no trajectory overlay ({e})", file=sys.stderr)
        return None


def yaw_mod90(qw, qx, qy, qz) -> float:
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return math.degrees((yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)


def joint_rms(run, traj) -> list[float]:
    """Per-joint RMS of measured - target over the whole run (all 6 joints, gripper included)."""
    if traj is None:
        return [float("nan")] * len(JOINTS)
    tt, qq = traj
    return [float(np.sqrt(np.nanmean((run[j] - np.interp(run["t"], tt, qq[:, i])) ** 2)))
            for i, j in enumerate(JOINTS)]


def tracking_rms(run, traj) -> float:
    """RMS over arm joints (gripper excluded: it is blocked by the cube on purpose) of measured - target."""
    if traj is None:
        return float("nan")
    tt, qq = traj
    errs = []
    for i, j in enumerate(JOINTS[:5]):
        tgt = np.interp(run["t"], tt, qq[:, i])
        errs.append(run[j] - tgt)
    e = np.concatenate(errs)
    return float(np.sqrt(np.nanmean(e ** 2)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", type=Path)
    ap.add_argument("-o", "--output", type=Path, default=ROOT / "out/compare.png")
    ap.add_argument("--labels", nargs="*", help="legend labels (default: demo dir name)")
    ap.add_argument("--scene", type=Path, default=ROOT / "common/scene.yaml")
    ap.add_argument("--trajectory", type=Path, default=ROOT / "common/trajectory.yaml")
    ap.add_argument("--title", default="SO-101 pick-and-place: engine comparison")
    ap.add_argument("--md", type=Path, help="also write the tables as a markdown file")
    args = ap.parse_args()

    runs = [load_csv(p) for p in args.csv]
    labels = args.labels if args.labels and len(args.labels) == len(runs) else [label_for(p) for p in args.csv]
    scene = yaml.safe_load(open(args.scene))
    start = np.array(scene["cube"]["start"]["p"])
    target = np.array(scene["place_target"]["p"])
    tol = float(scene["place_target"].get("tolerance", 0.01))
    traj = load_traj(args.trajectory)

    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    fig = plt.figure(figsize=(18, 13), constrained_layout=True)
    gs = fig.add_gridspec(4, 4, height_ratios=[1, 1, 1.25, 0.75])
    fig.suptitle(args.title, fontsize=15)

    # joint panels (2 rows x 3)
    for i, j in enumerate(JOINTS):
        ax = fig.add_subplot(gs[i // 3, i % 3])
        if traj is not None:
            ax.plot(traj[0], traj[1][:, i], "k--", lw=1.0, label="target", zorder=5)
        for k, r in enumerate(runs):
            ax.plot(r["t"], r[j], color=colors[k % len(colors)], lw=1.4, label=labels[k])
        ax.set_title(j)
        ax.set_xlabel("t [s]")
        ax.set_ylabel("rad")
        ax.grid(alpha=0.3)
        if i == 0:
            ax.legend(fontsize=8)

    # cube height
    ax = fig.add_subplot(gs[0:2, 3])
    for k, r in enumerate(runs):
        ax.plot(r["t"], r["cube_z"], color=colors[k % len(colors)], lw=1.4, label=labels[k])
    ax.axhline(target[2], color="g", ls=":", lw=1, label="resting z")
    ax.set_title("cube z (lift)")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("m")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    # cube xy path (top view)
    ax = fig.add_subplot(gs[2, 0:2])
    for k, r in enumerate(runs):
        c = colors[k % len(colors)]
        ax.plot(r["cube_x"], r["cube_y"], color=c, lw=1.4, label=labels[k])
        ax.plot(r["cube_x"][-1], r["cube_y"][-1], "o", color=c, ms=6)
    ax.plot(*start[:2], "s", color="tab:red", ms=10, mfc="none", label="start")
    ax.add_patch(plt.Circle(target[:2], tol, color="g", alpha=0.2, label=f"target ±{tol*100:.0f} cm"))
    ax.plot(*target[:2], "+", color="g", ms=12)
    ax.plot(0, 0, "k^", ms=8, label="robot base")
    ax.set_aspect("equal")
    ax.set_title("cube path, top view (world x/y)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="best")

    # cube xy path, zoom on target
    ax = fig.add_subplot(gs[2, 2:4])
    for k, r in enumerate(runs):
        c = colors[k % len(colors)]
        ax.plot((r["cube_x"] - target[0]) * 1000, (r["cube_y"] - target[1]) * 1000, color=c, lw=1.2)
        ax.plot((r["cube_x"][-1] - target[0]) * 1000, (r["cube_y"][-1] - target[1]) * 1000, "o", color=c,
                ms=7, label=labels[k])
    ax.add_patch(plt.Circle((0, 0), tol * 1000, color="g", alpha=0.15))
    ax.plot(0, 0, "+", color="g", ms=14)
    lim = tol * 1000 * 2.5
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_title("final placement, zoom around target [mm]")
    ax.set_xlabel("dx [mm]")
    ax.set_ylabel("dy [mm]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    # table
    cols = ["run", "final x", "final y", "final z", "xy err [mm]", "yaw mod 90 [deg]",
            "max lift z [m]", "arm RMS track err [rad]", "result"]
    rows = []
    for lab, r in zip(labels, runs):
        x, y, z = r["cube_x"][-1], r["cube_y"][-1], r["cube_z"][-1]
        err = math.hypot(x - target[0], y - target[1])
        yaw = yaw_mod90(r["cube_qw"][-1], r["cube_qx"][-1], r["cube_qy"][-1], r["cube_qz"][-1])
        ok = "NO CUBE" if math.isnan(err) else ("PASS" if err <= tol else "FAIL")
        rows.append([lab, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}", f"{err*1000:.1f}", f"{yaw:+.1f}",
                     f"{(np.nanmax(r['cube_z']) if np.isfinite(r['cube_z']).any() else float('nan')):.3f}", f"{tracking_rms(r, traj):.5f}", ok])
    ax = fig.add_subplot(gs[3, :])
    ax.axis("off")
    tb = ax.table(cellText=rows, colLabels=cols, loc="center", cellLoc="center")
    tb.auto_set_font_size(False)
    tb.set_fontsize(10)
    tb.scale(1, 1.6)
    for (ri, ci), cell in tb.get_celld().items():
        if ri > 0 and ci == len(cols) - 1:
            cell.set_facecolor({"PASS": "#c8f0c8", "FAIL": "#f5c6c6"}.get(rows[ri - 1][-1], "#e6e6e6"))
    ax.set_title(f"target = ({target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}) m, tolerance {tol*1000:.0f} mm",
                 fontsize=10)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=110)
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    lines += ["| " + " | ".join(r) + " |" for r in rows]
    jcols = ["run", *[f"{j} [rad]" for j in JOINTS]]
    jlines = ["| " + " | ".join(jcols) + " |", "|" + "---|" * len(jcols)]
    for lab, r in zip(labels, runs):
        jlines.append("| " + " | ".join([lab, *[f"{v:.5f}" for v in joint_rms(r, traj)]]) + " |")
    print("\n".join(lines))
    print()
    print("\n".join(jlines))
    if args.md:
        args.md.parent.mkdir(parents=True, exist_ok=True)
        src = "\n".join(f"- `{lab}`: `{p}`" for lab, p in zip(labels, args.csv))
        args.md.write_text(
            f"# {args.title}\n\n"
            f"Target ({target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}) m, tolerance {tol*1000:.0f} mm. "
            f"Plot: `{args.output.name}`.\n\n{src}\n\n"
            "## Final cube placement\n\n"
            "`arm RMS track err` = RMS of measured - target over the 5 arm joints (gripper excluded: "
            "the cube blocks it on purpose).\n\n" + "\n".join(lines) + "\n\n"
            "## Joint tracking RMS per joint (measured - trajectory target)\n\n"
            "The gripper value is large by design: it is commanded closed past the cube and held open by it.\n\n"
            + "\n".join(jlines) + "\n")
        print(f"saved {args.md}")
    print(f"saved {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
