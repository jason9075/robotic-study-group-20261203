"""Demo 01: SO-101 pick-and-place — MuJoCo physics + MuJoCo native viewer.

Examples
  uv run python run.py --headless                       # CSV + screenshots + frames + result.json
  uv run python run.py --headless --record ../common/recordings/so101_pick.jsonl
  uv run python run.py --viewer                         # live, native MuJoCo viewer (real time)
  uv run python run.py --viewer --publish               # + link-pose-v1 to 127.0.0.1:15700
  uv run python run.py --publish 127.0.0.1:15701 --loop # headless physics server for a renderer
  uv run python run.py --failure explosion --publish    # failure-mode scene (common/failures.yaml)
"""

from __future__ import annotations

import argparse
import math
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HEADLESS = "--viewer" not in sys.argv
if HEADLESS:
    os.environ.setdefault("MUJOCO_GL", "egl")  # offscreen GPU rendering without a display

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from so101_mj import failures  # noqa: E402
from so101_mj.common import OUT_DIR, ROOT, TRAJ_YAML, SCENE_YAML, Trajectory, build_model, load_yaml  # noqa: E402
from so101_mj.linkpose import PacketBuilder, UdpPublisher, parse_addr  # noqa: E402
from so101_mj.sim import CSV_HEADER, Sim, placement_report  # noqa: E402

# moments worth a screenshot (sim time, name)
SHOTS = [(0.0, "00_home"), (4.3, "01_grasp_pose"), (5.8, "02_grasped"), (8.1, "03_carry"),
         (10.9, "04_placed"), (12.0, "05_released"), (14.99, "06_end")]


def jitter_report(sim: Sim, objects: dict) -> dict:
    """Torso speed of each doll at the end of the run: the tuned one rests, the broken one does not."""
    speeds = {}
    for name in objects:
        if name.endswith("_torso"):
            res = np.zeros(6)
            mujoco.mj_objectVelocity(sim.m, sim.d, mujoco.mjtObj.mjOBJ_BODY, sim.m.body(name).id, res, 0)
            speeds[name] = round(float(np.linalg.norm(res[3:])), 5)
    broken = [v for k, v in speeds.items() if k.startswith("broken")]
    tuned = [v for k, v in speeds.items() if k.startswith("tuned")]
    return {"torso_speed_m_s": speeds, "success": bool(broken and tuned and min(broken) > 10 * max(tuned) + 1e-3)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--headless", action="store_true", help="no window (default unless --viewer)")
    mode.add_argument("--viewer", action="store_true", help="open the native MuJoCo viewer (real time)")
    ap.add_argument("--publish", nargs="?", const="127.0.0.1:15700", default=None, metavar="HOST:PORT",
                    help="stream link-pose-v1 over UDP (default 127.0.0.1:15700)")
    ap.add_argument("--record", type=Path, default=None, help="write link-pose-v1 packets (60 Hz) as JSONL")
    ap.add_argument("--csv", type=Path, default=OUT_DIR / "run.csv", help="100 Hz log per SPEC")
    ap.add_argument("--out", type=Path, default=OUT_DIR, help="screenshots / frames / result.json")
    ap.add_argument("--frames", type=float, default=10.0, help="headless frame-sequence rate in fps (0 = off)")
    ap.add_argument("--no-render", action="store_true", help="headless: skip all offscreen rendering")
    ap.add_argument("--realtime", action="store_true", help="pace to wall clock (implied by --viewer/--publish)")
    ap.add_argument("--loop", action="store_true", help="restart the task forever (live talk)")
    ap.add_argument("--no-cube", action="store_true", help="physics scene without the cube")
    ap.add_argument("--settle", type=float, default=1.0, help="seconds to hold after the last keyframe")
    ap.add_argument("--wall", action="store_true")
    ap.add_argument("--failure", choices=failures.KINDS, default=None,
                    help="failure-mode scene for the slides (common/failures.yaml); not the pick contract")
    args = ap.parse_args()

    scene = load_yaml(SCENE_YAML)
    trajectory_path = TRAJ_YAML.with_name("wall.yaml") if args.wall else TRAJ_YAML
    if args.wall:
        scene["blocks"] = load_yaml(trajectory_path)["blocks"]
    size = scene["cube"]["size"]
    guard = None
    if args.failure:
        m, traj, objects, settle = failures.build(args.failure, scene)
        if args.failure == "explosion":
            guard = failures.BlowupGuard()

            def fresh_guard(s: Sim):
                guard.__init__()  # every pass starts unexploded

            sim = Sim(m, traj, scene, settle=settle, after_reset=fresh_guard, stepper=guard.step)
        else:
            sim = Sim(m, traj, scene, settle=settle)
    else:
        m, _ = build_model(scene, with_cube=not args.no_cube)
        traj = Trajectory.load(trajectory_path)
        sim = Sim(m, traj, scene, settle=args.settle)
        objects = {n: [size] * 3 for n in scene.get("blocks", ["cube"])}
    packets = PacketBuilder(m, objects)
    pub = UdpPublisher(parse_addr(args.publish)) if args.publish else None
    realtime = args.realtime or args.viewer or args.publish is not None
    args.out.mkdir(parents=True, exist_ok=True)

    print(f"[01-mujoco] MuJoCo {mujoco.__version__}, dt={m.opt.timestep*1000:.1f} ms, "
          f"trajectory {traj.duration:.1f} s + {sim.settle:.1f} s settle, "
          f"{'failure ' + args.failure + ', ' if args.failure else ''}"
          f"{'viewer' if args.viewer else 'headless'}"
          f"{', publish ' + ':'.join(map(str, pub.addr)) if pub else ''}")

    # ---------------------------------------------------------------- rendering side (optional)
    renderer = None
    if HEADLESS and not args.no_render:
        renderer = mujoco.Renderer(m, height=720, width=1280)
        frames_dir = args.out / "frames"
        if frames_dir.exists():
            shutil.rmtree(frames_dir)
        if args.frames > 0:
            frames_dir.mkdir(parents=True)
    shots_left = list(SHOTS)
    frame_period = 1.0 / args.frames if args.frames > 0 else None
    next_frame_t = [0.0]

    def render_png(path: Path, cam: str):
        from PIL import Image
        renderer.update_scene(sim.d, camera=cam)
        Image.fromarray(renderer.render()).save(path)

    # ---------------------------------------------------------------- hooks
    csv_fh = None
    rec_fh = None
    viewer = None

    def on_log(s: Sim):
        if csv_fh:
            csv_fh.write(s.csv_row() + "\n")

    def on_frame(s: Sim):
        pkt = None
        if pub or rec_fh:
            pkt = packets.build(s.d, s.t)
            line = json.dumps(pkt, separators=(",", ":"))
            if pub:
                pub.send(line)
            if rec_fh:
                rec_fh.write(line + "\n")
        if renderer is not None:
            while shots_left and s.t + 1e-9 >= shots_left[0][0]:
                _, name = shots_left.pop(0)
                render_png(args.out / f"{name}_overview.png", "overview")
                render_png(args.out / f"{name}_closeup.png", "closeup")
            if frame_period and s.t + 1e-9 >= next_frame_t[0]:
                render_png(args.out / "frames" / f"frame_{int(round(s.t * 1000)):06d}.png", "overview")
                next_frame_t[0] += frame_period

    wall0 = [time.perf_counter()]
    sim_t0 = [0.0]

    def pacer(s: Sim):
        if viewer is not None:
            if not viewer.is_running():
                return False
            # sync the viewer at ~60 Hz wall clock
            if int(s.t / s.m.opt.timestep) % 8 == 0:
                viewer.sync()
        if realtime:
            ahead = (s.t - sim_t0[0]) - (time.perf_counter() - wall0[0])
            if ahead > 0.002:
                time.sleep(ahead)
        return True

    if args.viewer:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(m, sim.d)
        with viewer.lock():
            viewer.cam.lookat[:] = [0.17, 0.0, 0.06]
            viewer.cam.distance = 0.75
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -25

    first = True
    try:
        while True:
            sim.reset()
            wall0[0] = time.perf_counter()
            if first:
                # write to *.partial and rename only after a complete pass, so an interrupted
                # live run (viewer closed, Ctrl-C) never clobbers a good run.csv / recording
                csv_tmp = args.csv.with_name(args.csv.name + ".partial")
                csv_tmp.parent.mkdir(parents=True, exist_ok=True)
                csv_fh = open(csv_tmp, "w")
                csv_fh.write(CSV_HEADER + "\n")
                if args.record:
                    rec_tmp = args.record.with_name(args.record.name + ".partial")
                    rec_tmp.parent.mkdir(parents=True, exist_ok=True)
                    rec_fh = open(rec_tmp, "w")
            ok = sim.run(on_log=on_log, on_frame=on_frame, pacer=pacer)
            if first:
                csv_fh.close()
                csv_fh = None
                if rec_fh:
                    rec_fh.close()
                    rec_fh = None
                if ok:
                    csv_tmp.replace(args.csv)
                    if args.record:
                        rec_tmp.replace(args.record)
                    if args.failure == "explosion":
                        rep = {"failure": "explosion", "blowup_sim_time_s": guard.t_blowup,
                               "success": guard.t_blowup is not None}
                    elif args.failure == "jitter":
                        rep = {"failure": "jitter", **jitter_report(sim, objects)}
                    elif args.wall:
                        moved = [n for n, p in scene["blocks"].items() if n in packets.obj_ids
                                 and math.dist(sim.d.xpos[m.body(n).id], p) > size / 2]
                        rep = {"blocks_displaced": moved, "success": bool(moved)}
                    else:
                        rep = placement_report(sim)
                    rep.update({"engine": f"mujoco {mujoco.__version__}", "timestep_s": m.opt.timestep,
                                "csv": str(args.csv)})
                    (args.out / "result.json").write_text(json.dumps(rep, indent=2) + "\n")
                    print("[01-mujoco] placement:", json.dumps(rep))
                    print(f"[01-mujoco] csv: {args.csv}")
                    if args.record:
                        print(f"[01-mujoco] recording: {args.record}")
                shots_left.clear()
                frame_period = None
                first = False
            if not ok or not args.loop:
                break
            if viewer is not None and not viewer.is_running():
                break
    except KeyboardInterrupt:
        print("[01-mujoco] interrupted")
    finally:
        for fh in (csv_fh, rec_fh):
            if fh:
                fh.close()
        if viewer is not None:
            viewer.close()
        if pub:
            pub.close()

    if renderer is not None and args.frames > 0 and shutil.which("ffmpeg"):
        mp4 = args.out / "so101_pick.mp4"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.frames),
                        "-pattern_type", "glob", "-i", str(args.out / "frames" / "frame_*.png"),
                        "-pix_fmt", "yuv420p", "-vf", "scale=960:-2", str(mp4)], check=False)
        if mp4.exists():
            print(f"[01-mujoco] video: {mp4}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
