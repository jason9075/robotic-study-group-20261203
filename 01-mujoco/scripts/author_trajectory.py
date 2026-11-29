"""Author common/trajectory.yaml from common/scene.yaml with IK in MuJoCo.

1. IK (damped least squares, so101_mj/ik.py) gives joint keyframes for top-down gripper poses
   above / at the cube and the target.
2. The resulting trajectory is simulated in MuJoCo; the residual placement error (gravity sag of
   the position servos, the cube settling in the grasp) is fed back into the place IK target.
   A couple of iterations bring the placement error well below a millimetre in MuJoCo.

Usage:  uv run python scripts/author_trajectory.py [--iters 3] [--dry-run]
"""

from __future__ import annotations

import argparse
import datetime as dt
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from so101_mj import ik  # noqa: E402
from so101_mj.common import JOINTS, ROOT, TRAJ_YAML, Trajectory, build_model, load_yaml, SCENE_YAML  # noqa: E402
from so101_mj.sim import Sim, placement_report  # noqa: E402

# ------------------------------------------------------------------ task parameters
GRIP_OPEN = 0.70      # rad, moving jaw well clear of a 3 cm cube
GRIP_CLOSED = -0.15   # rad, command *past* contact: the force-limited servo then squeezes the cube
GRIP_HOME = 0.0
HOVER = 0.055         # m, cube-centre height above its resting height for approach / carry
MID = 0.025           # m, intermediate height so joint-linear descents stay ~vertical
PICK_DZ = 0.004       # m, grasp a bit above the cube centre so the jaw tips clear the table
PLACE_DZ = 0.003      # m, release with the cube this far above resting (it drops ~3 mm)
CLOSING_AXIS = np.array([1.0, 0.0, 0.0])  # world direction of the jaw closing axis (cube faces)

SEED = np.array([0.0, -0.3, 0.6, 1.2, 0.0, 0.0])


def solve(m, point, p, seed):
    q, ep, er = ik.solve(m, point, np.asarray(p, float), ik.top_down_R(CLOSING_AXIS), seed)
    if ep > 5e-4 or er > 5e-3:
        raise RuntimeError(f"IK failed for {p}: pos err {ep*1000:.2f} mm, rot err {er:.4f} rad")
    return q


def keyframes(m, scene, place_corr=np.zeros(2)):
    c0 = np.array(scene["cube"]["start"]["p"], float)
    tg = np.array(scene["place_target"]["p"], float)
    tgc = tg.copy()
    tgc[:2] += place_corr
    up = np.array([0, 0, 1.0])
    home_p = np.array([0.20, 0.0, 0.08])

    home = solve(m, ik.HELD_CUBE, home_p, SEED)
    a_pick = solve(m, ik.PICK_POINT, c0 + up * HOVER, home)
    m_pick = solve(m, ik.PICK_POINT, c0 + up * MID, a_pick)
    g_pick = solve(m, ik.PICK_POINT, c0 + up * PICK_DZ, m_pick)
    # after closing, the cube sits against the fixed pad -> track the HELD_CUBE point from here on
    held_off = PICK_DZ  # cube is held PICK_DZ lower than HELD_CUBE's nominal z
    l_mid = solve(m, ik.HELD_CUBE, c0 + up * (MID + held_off), g_pick)
    l_hi = solve(m, ik.HELD_CUBE, c0 + up * (HOVER + held_off), l_mid)
    a_place = solve(m, ik.HELD_CUBE, tgc + up * (HOVER + held_off), l_hi)
    m_place = solve(m, ik.HELD_CUBE, tgc + up * (MID + held_off), a_place)
    g_place = solve(m, ik.HELD_CUBE, tgc + up * (PLACE_DZ + held_off), m_place)
    r_place = solve(m, ik.PICK_POINT, tg + up * HOVER, g_place)

    def kf(t, q5, g, label):
        return {"t": t, "q": dict(zip(JOINTS, [*map(float, q5), float(g)])), "label": label}

    # time (s), arm pose, gripper, label   -- total ~14 s, slow enough for every engine to track
    return [
        kf(0.0, home, GRIP_HOME, "home (initial joint state)"),
        kf(0.8, home, GRIP_OPEN, "open gripper"),
        kf(2.6, a_pick, GRIP_OPEN, "hover above cube"),
        kf(3.4, m_pick, GRIP_OPEN, "descend (midway)"),
        kf(4.1, g_pick, GRIP_OPEN, "grasp pose"),
        kf(4.5, g_pick, GRIP_OPEN, "settle"),
        kf(5.3, g_pick, GRIP_CLOSED, "close gripper (squeeze)"),
        kf(5.7, g_pick, GRIP_CLOSED, "hold"),
        kf(6.5, l_mid, GRIP_CLOSED, "lift (midway)"),
        kf(7.2, l_hi, GRIP_CLOSED, "lifted"),
        kf(9.0, a_place, GRIP_CLOSED, "carry: hover above target"),
        kf(9.7, m_place, GRIP_CLOSED, "lower (midway)"),
        kf(10.4, g_place, GRIP_CLOSED, "place pose"),
        kf(10.8, g_place, GRIP_CLOSED, "settle"),
        kf(11.5, g_place, GRIP_OPEN, "release"),
        kf(11.8, g_place, GRIP_OPEN, "hold"),
        kf(12.6, r_place, GRIP_OPEN, "retreat up"),
        kf(14.0, home, GRIP_HOME, "home"),
    ]


def to_traj(kfs) -> Trajectory:
    return Trajectory(np.array([k["t"] for k in kfs]),
                      np.array([[k["q"][j] for j in JOINTS] for k in kfs]),
                      [k["label"] for k in kfs])


def write_yaml(kfs, scene, report, path: Path):
    lines = [
        "# Shared pick-and-place trajectory for every demo (see common/SPEC.md, \"Task and trajectory\").",
        "#",
        "# Joint-space keyframes for the SO-101. Joint names are the URDF joint names, values in radians.",
        "# Contract:",
        "#   * the robot STARTS at the first keyframe (set the joint state there at t = 0),",
        "#   * targets are LINEARLY interpolated between keyframes and sent as position targets to each",
        "#     joint's position controller; after the last keyframe hold it (01-mujoco logs 1 s more),",
        "#   * gripper < ~0.2 rad is commanded *through* the cube on purpose: the force-limited gripper",
        "#     servo then squeezes it. Measured gripper angle while holding the cube is ~0.2 rad.",
        "#",
        "# Generated by 01-mujoco/scripts/author_trajectory.py (IK in MuJoCo against common/scene.yaml,",
        "# then refined by simulating it). Re-generate with `just -f 01-mujoco/Justfile author`;",
        "# do not hand-edit numbers.",
        f"# Generated: {dt.date.today().isoformat()}.  MuJoCo result with this file:",
        f"#   cube final p = {report['cube_final_p']}, target = {report['target_p']},",
        f"#   xy error = {report['err_xy_m']*1000:.2f} mm, yaw (mod 90) = {report['yaw_mod90_deg']:.2f} deg",
        "",
        "schema: so101-trajectory-v1",
        f"joints: [{', '.join(JOINTS)}]",
        "interpolation: linear",
        f"duration: {kfs[-1]['t']}",
        "",
        "keyframes:",
    ]
    for k in kfs:
        q = ", ".join(f"{j}: {k['q'][j]:+.4f}" for j in JOINTS)
        lines.append(f"  - {{t: {k['t']:5.2f}, label: \"{k['label']}\",")
        lines.append(f"     q: {{{q}}}}}")
    path.write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=3)
    ap.add_argument("--dry-run", action="store_true", help="do not write trajectory.yaml")
    args = ap.parse_args()

    scene = load_yaml(SCENE_YAML)
    m, _ = build_model(scene)
    corr = np.zeros(2)
    for it in range(args.iters + 1):
        kfs = keyframes(m, scene, corr)
        sim = Sim(m, to_traj(kfs), scene)
        sim.run()
        rep = placement_report(sim)
        err = np.array(rep["cube_final_p"][:2]) - np.array(rep["target_p"][:2])
        print(f"iter {it}: corr={np.round(corr*1000, 2)} mm  final={rep['cube_final_p']}  "
              f"err_xy={rep['err_xy_m']*1000:.2f} mm moved={rep['moved_m']*1000:.1f} mm")
        if rep["moved_m"] < 0.05:
            print("cube was not carried: refinement would be meaningless; fix the grasp first")
            break
        if it < args.iters:
            corr = corr - err
    if not args.dry_run:
        write_yaml(kfs, scene, rep, TRAJ_YAML)
        print(f"wrote {TRAJ_YAML.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
