"""SO-101 x Mini Jenga in MuJoCo: the arm pokes one block out of a 36-block tower.

Same scene as 03-gazebo/scripts/jenga.py (common/jenga.yaml) so the two engines can be compared
side by side (tools/jenga_side_by_side.py).

  uv run python jenga.py author              # IK -> common/jenga_trajectory.yaml (shared by both engines)
  uv run python jenga.py run                 # headless: out/jenga/mujoco/{blocks.csv,frames/,jenga_mujoco.mp4}
  uv run python jenga.py run --viewer --loop # native viewer, real time (live talk)
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

if "--viewer" not in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "tools"))
import jenga_scene as J  # noqa: E402
from so101_mj import ik  # noqa: E402
from so101_mj.common import JOINTS, SCENE_YAML, TRAJ_YAML, Trajectory, build_spec, load_yaml, look_at  # noqa: E402
from so101_mj.sim import Sim  # noqa: E402

OUT = J.OUT / "mujoco"


# ------------------------------------------------------------------------------------- model
def build(cfg: dict) -> mujoco.MjModel:
    scene = load_yaml(SCENE_YAML)
    spec = build_spec(scene, with_cube=False)
    spec.modelname = "so101_jenga"
    spec.option.timestep = cfg["physics"]["timestep"]
    spec.option.gravity = cfg["physics"]["gravity"]
    mu = cfg["block"]["friction"]
    spec.geom("table").friction = [mu, 0.005, 0.0001]
    spec.geom("place_target").rgba = [0, 0, 0, 0]   # pick-and-place marker: not in this scene

    # blocks: free boxes. condim 3 = sliding friction only (no torsional / rolling friction), the
    # part of the contact model that DART has too. Contact stiffness as for the pick cube.
    hx, hy, hz = (s / 2 for s in cfg["block"]["size"])
    tgt = J.target_name(cfg)
    for name, b in J.blocks(cfg).items():
        body = spec.worldbody.add_body(name=name, pos=b["p"], quat=J.yaw_quat(b["yaw"]))
        body.add_freejoint(name=name)
        rgba = cfg["block"]["target_rgba"] if name == tgt else cfg["block"]["colors"][b["layer"] % 2]
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=cfg["block"]["mass"],
                      rgba=rgba, friction=[mu, 0.0, 0.0], condim=3, solref=[0.004, 1.0])

    # poker: welded to gripper_link. Same-body and parent/child contacts are filtered by MuJoCo, so
    # it never touches the jaw pads; it collides with the blocks and the table.
    pk = cfg["poker"]
    spec.body("gripper_link").add_geom(name="poker", type=mujoco.mjtGeom.mjGEOM_BOX,
                                       size=[s / 2 for s in pk["size"]], pos=pk["pos"], rgba=pk["rgba"],
                                       density=0, friction=[mu, 0.0, 0.0], condim=3, solref=[0.004, 1.0])

    c = cfg["camera"]
    eye, target = np.array(c["eye"]), np.array(c["target"])
    back = eye - target
    dist = float(np.linalg.norm(back))
    az = float(np.degrees(np.arctan2(back[1], back[0])))
    el = float(np.degrees(np.arcsin(back[2] / dist)))
    pos, xyaxes = look_at(target, az, el, dist)
    spec.worldbody.add_camera(name="jenga", pos=pos, xyaxes=xyaxes, fovy=c["fovy_deg"])
    spec.visual.global_.offwidth = c["width"]
    spec.visual.global_.offheight = c["height"]
    return spec.compile()


# ------------------------------------------------------------------------------- trajectory
def hold_angle(m: mujoco.MjModel, q_arm: np.ndarray) -> float:
    """Gripper angle that brings the moving-jaw pad closest to the poker (visual only: the stick is
    welded to gripper_link and the jaws never collide with it). The 6 mm stick is thinner than the
    jaws can close, so this ends at the -0.15 rad squeeze command used by the pick task."""
    d = mujoco.MjData(m)
    qadr = [m.joint(j).qposadr[0] for j in JOINTS]
    g1, g2 = m.geom("moving_jaw_pad").id, m.geom("poker").id
    best, best_d = 0.0, np.inf
    for g in np.linspace(0.6, -0.15, 151):
        d.qpos[qadr] = [*q_arm, g]
        mujoco.mj_kinematics(m, d)
        dist = mujoco.mj_geomDistance(m, d, g1, g2, 0.05, None)
        if dist < best_d - 1e-6:
            best, best_d = float(g), dist
        if dist <= 0.0005:
            break
    return best


def author(cfg: dict):
    m = build(cfg)
    home_kf = load_yaml(TRAJ_YAML)["keyframes"][0]   # same home as the pick task (gz_initial_state uses it)
    home = np.array([home_kf["q"][j] for j in JOINTS])
    tip = np.array(cfg["poker"]["tip"])
    face = J.tower_face_x(cfg)
    lz = cfg["block"]["size"][2]
    z = lz / 2 + cfg["target"]["layer"] * lz
    y = J.blocks(cfg)[J.target_name(cfg)]["p"][1]
    ax_x, ax_y = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])   # jaw closing axis in the world

    seed = home[:5]

    def solve(point, p, axis):
        nonlocal seed
        q, ep, er = ik.solve(m, point, np.asarray(p, float), ik.top_down_R(axis), np.r_[seed, 0])
        if ep > 5e-4 or er > 5e-3:
            raise RuntimeError(f"IK failed for {p}: pos err {ep*1000:.2f} mm, rot err {er:.4f} rad")
        seed = q
        return q

    # top-down poses are only reachable low over the table (held point z <~ 0.08 m), so the poker is
    # turned towards the tower close to the base, where its 9 cm sweep stays clear of the tower
    back = [0.12, 0.0, 0.05]
    grip = hold_angle(m, solve(ik.HELD_CUBE, back, ax_x))
    kfs = []

    def kf(t, q5, g, label):
        kfs.append({"t": round(t, 3), "q": dict(zip(JOINTS, [*map(float, q5), float(g)])), "label": label})

    kf(0.0, home[:5], home[5], "home (initial joint state)")
    seed = home[:5]
    kf(1.2, solve(ik.HELD_CUBE, back, ax_x), grip, "back off, hold the poker")
    kf(2.4, solve(ik.HELD_CUBE, back, ax_y), grip, "turn the poker towards the tower")
    kf(4.0, solve(tip, [face - 0.012, y, z], ax_y), grip, "line up with the target block")
    t = 4.8
    kf(t, solve(tip, [face - 0.001, y, z], ax_y), grip, "touch")
    # push in a straight line: joint-linear interpolation between dense waypoints (5 mm apart)
    push, v = cfg["target"]["push"], cfg["target"]["speed"]
    n = max(1, int(np.ceil((push + 0.001) / 0.005)))
    for i in range(1, n + 1):
        x = face - 0.001 + (push + 0.001) * i / n
        t += (push + 0.001) / n / v
        kf(t, solve(tip, [x, y, z], ax_y), grip, "push" if i < n else "pushed")
    t += 0.6
    kf(t, solve(tip, [face + push, y, z], ax_y), grip, "hold")
    for i, x in enumerate(np.linspace(face + push, face - 0.03, 5)[1:]):
        t += 0.45
        kf(t, solve(tip, [x, y, z], ax_y), grip, "pull back")
    t += 1.2
    kf(t, solve(ik.HELD_CUBE, back, ax_y), grip, "back off")
    t += 1.2
    kf(t, solve(ik.HELD_CUBE, back, ax_x), grip, "turn the poker away")
    t += 2.0
    kf(t, solve(ik.HELD_CUBE, back, ax_x), grip, "watch the tower")

    lines = [
        "# SO-101 x Mini Jenga: shared joint trajectory for 01-mujoco/jenga.py and 03-gazebo/scripts/jenga.py.",
        "# Same contract as common/trajectory.yaml: start at the first keyframe, linear interpolation,",
        "# position targets per joint. The first keyframe is the pick-and-place home pose.",
        "# Generated by `just mujoco jenga-author` (IK in MuJoCo on common/jenga.yaml, purely kinematic:",
        "# no refinement against either engine's physics). Do not hand-edit numbers.",
        f"# Generated: {dt.date.today().isoformat()}. Gripper hold angle on the poker: {grip:.3f} rad.",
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
        lines.append(f"  - {{t: {k['t']:6.3f}, label: \"{k['label']}\",")
        lines.append(f"     q: {{{q}}}}}")
    J.JENGA_TRAJ.write_text("\n".join(lines) + "\n")
    print(f"wrote {J.JENGA_TRAJ.relative_to(J.ROOT)}: {len(kfs)} keyframes, {kfs[-1]['t']:.1f} s, grip {grip:.3f} rad")


# ------------------------------------------------------------------------------------- run
def run(cfg: dict, args):
    m = build(cfg)
    traj = Trajectory.load(J.JENGA_TRAJ)
    sim = Sim(m, traj, {}, settle=args.settle)
    names = list(J.blocks(cfg))
    qadr = {n: m.joint(n).qposadr[0] for n in names}
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    print(f"[jenga/mujoco] MuJoCo {mujoco.__version__}, dt={m.opt.timestep*1000:.1f} ms, {len(names)} blocks, "
          f"{traj.duration:.1f} s + {sim.settle:.1f} s")

    rows = []

    def on_log(s: Sim):
        vals = [s.t, *s.measured_q()]
        for n in names:
            vals += list(s.d.qpos[qadr[n]:qadr[n] + 7])
        rows.append(vals)

    renderer = None
    frames = out / "frames"
    if not args.viewer and not args.no_render:
        shutil.rmtree(frames, ignore_errors=True)
        frames.mkdir(parents=True)
        renderer = mujoco.Renderer(m, height=cfg["camera"]["height"], width=cfg["camera"]["width"])

    def on_frame(s: Sim):
        if renderer is None:
            return
        from PIL import Image
        renderer.update_scene(s.d, camera="jenga")
        Image.fromarray(renderer.render()).save(frames / f"frame_{round(s.t * cfg['camera']['fps']):05d}.png")

    viewer = None
    wall0 = [0.0]

    def pacer(s: Sim):
        if viewer is None:
            return True
        if not viewer.is_running():
            return False
        if round(s.t / s.m.opt.timestep) % 8 == 0:
            viewer.sync()
        ahead = s.t - (time.perf_counter() - wall0[0])
        if ahead > 0.002:
            time.sleep(ahead)
        return True

    if args.viewer:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(m, sim.d)
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = m.camera("jenga").id

    first = True
    while True:
        sim.reset()
        wall0[0] = time.perf_counter()
        ok = sim.run(on_log=on_log if first else None, on_frame=on_frame if first else None,
                     frame_hz=cfg["camera"]["fps"], pacer=pacer)
        if first and ok:
            csv_path = out / "blocks.csv"
            with open(csv_path, "w") as fh:
                fh.write(",".join(J.csv_header(names)) + "\n")
                for r in rows:
                    fh.write(",".join(f"{v:.6f}" for v in r) + "\n")
            rep = {"engine": f"mujoco {mujoco.__version__}", "timestep_s": m.opt.timestep, **J.outcome(csv_path, cfg)}
            (out / "result.json").write_text(json.dumps(rep, indent=2) + "\n")
            print("[jenga/mujoco] outcome:", json.dumps({k: v for k, v in rep.items() if k != "moved_blocks"}))
            print(f"[jenga/mujoco] csv: {csv_path}")
        first = False
        if not ok or not args.loop:
            break
    if viewer is not None:
        viewer.close()
    if renderer is not None and shutil.which("ffmpeg"):
        mp4 = out / "jenga_mujoco.mp4"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(cfg["camera"]["fps"]),
                        "-i", str(frames / "frame_%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", str(mp4)],
                       check=False)
        print(f"[jenga/mujoco] video: {mp4}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["author", "run"])
    ap.add_argument("--viewer", action="store_true", help="native viewer, real time")
    ap.add_argument("--loop", action="store_true", help="repeat (with --viewer)")
    ap.add_argument("--no-render", action="store_true", help="headless without frames")
    ap.add_argument("--settle", type=float, default=2.0, help="seconds logged after the last keyframe")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args()
    cfg = J.load()
    if args.cmd == "author":
        author(cfg)
    else:
        run(cfg, args)


if __name__ == "__main__":
    main()
