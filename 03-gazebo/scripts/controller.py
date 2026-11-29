#!/usr/bin/env python3
"""Play common/trajectory.yaml on the Gazebo SO-101 and log out/03-gazebo/run.csv (SPEC format).

Pure gz-transport (Python bindings shipped with Gazebo Harmonic; no ROS needed):
  * subscribes  /world/so101_pick/model/so101/joint_state   (gz.msgs.Model, every physics step)
                /model/cube/pose                               (gz.msgs.Pose, every physics step)
                /cam/overview, /cam/closeup                    (gz.msgs.Image, Ogre2 offscreen, 10 Hz)
  * publishes   /model/so101/joint/<joint>/0/cmd_pos           (gz.msgs.Double -> JointPositionController)
  * calls       /world/so101_pick/control                      (reset / unpause / pause)

Timing: the world is reset (iteration 0 -> the gz_initial_state system puts the arm at the home
keyframe) and paused; we then unpause, so trajectory time == sim time. Every joint_state message
(one per 2 ms step) triggers a new target for t + 1 step, so commands are at most ~1 step late.

Examples
  python3 scripts/controller.py --launch headless --csv ../out/03-gazebo/run.csv --shots ../out/03-gazebo
  python3 scripts/controller.py --launch gui --loop --publish 127.0.0.1:15700
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gzcommon as G  # noqa: E402

SHOTS = [  # (sim time, name) — same moments as 01-mujoco where it makes sense
    (0.5, "00_home"), (2.6, "01_hover"), (4.4, "02_grasp_pose"), (5.7, "03_closed"),
    (7.2, "04_lifted"), (8.2, "05_carry"), (10.8, "06_place"), (11.8, "07_released"),
    (14.95, "08_end"),
]
FRAME_DT = 0.1   # frame sequence for the mp4 (camera update_rate is 10 Hz)


class Run:
    def __init__(self, node, traj: G.Trajectory, step: float, csv_path: Path | None, shots_dir: Path | None,
                 t_end: float):
        from gz.msgs10.double_pb2 import Double
        self.Double = Double
        self.node = node
        self.traj = traj
        self.step = step
        self.t_end = t_end
        self.csv_path = csv_path
        self.shots_dir = shots_dir
        self.lock = threading.Lock()
        self.joint_rows: dict[int, list[float]] = {}   # step index -> measured joints
        self.cube_rows: dict[int, list[float]] = {}    # step index -> p + q(wxyz)
        self.sim_t = -1.0
        self.t0 = 0.0          # sim time at trajectory t = 0 (non-zero on loop iterations)
        self.active = False
        self.pubs = {j: node.advertise(f"/model/{G.MODEL}/joint/{j}/0/cmd_pos", Double) for j in G.JOINTS}
        self.img_q: queue.Queue = queue.Queue()
        self.next_frame = {"overview": 0.0, "closeup": 0.0}
        self.shot_idx = {"overview": 0, "closeup": 0}
        self.n_cmd = 0

    # -- commands --------------------------------------------------------------------------
    def send_targets(self, t: float):
        q = self.traj(t)
        for j, v in zip(G.JOINTS, q):
            m = self.Double()
            m.data = v
            self.pubs[j].publish(m)
        self.n_cmd += 1

    # -- callbacks (gz-transport threads) ------------------------------------------------------
    def on_joint_state(self, msg):
        t = G.stamp_s(msg.header) - self.t0
        pos = {j.name: (j.axis1.position if j.HasField("axis1") else 0.0) for j in msg.joint}
        with self.lock:
            self.sim_t = t
            if self.active:
                self.joint_rows[round(t / self.step)] = [pos.get(j, math.nan) for j in G.JOINTS]
        if self.active:
            self.send_targets(t + self.step)

    def on_cube(self, msg):
        t = G.stamp_s(msg.header) - self.t0
        p, o = msg.position, msg.orientation
        with self.lock:
            if self.active:
                self.cube_rows[round(t / self.step)] = [p.x, p.y, p.z, o.w, o.x, o.y, o.z]

    def on_image(self, cam: str, msg):
        if not self.active or self.shots_dir is None:
            return
        t = G.stamp_s(msg.header) - self.t0
        jobs = []
        k = self.shot_idx[cam]
        while k < len(SHOTS) and t >= SHOTS[k][0] - 1e-6:
            jobs.append(self.shots_dir / f"{SHOTS[k][1]}_{cam}.png")
            k += 1
        self.shot_idx[cam] = k
        if cam == "overview" and t >= self.next_frame[cam] - 1e-6:
            jobs.append(self.shots_dir / "frames" / f"frame_{round(t / FRAME_DT):04d}.png")
            self.next_frame[cam] = (math.floor(t / FRAME_DT + 1e-6) + 1) * FRAME_DT
        if jobs:
            self.img_q.put((jobs, msg.width, msg.height, bytes(msg.data), msg.step))

    # -- output ------------------------------------------------------------------------------
    def drain_images(self):
        from PIL import Image
        while True:
            try:
                jobs, w, h, data, step = self.img_q.get_nowait()
            except queue.Empty:
                return
            img = Image.frombuffer("RGB", (w, h), data, "raw", "RGB", step, 1)
            for p in jobs:
                p.parent.mkdir(parents=True, exist_ok=True)
                img.save(p)

    def write_csv(self, cube_present: bool) -> dict:
        """100 Hz rows; for a grid time use the latest sample at or before it (normally exact)."""
        with self.lock:
            js = dict(self.joint_rows)
            cs = dict(self.cube_rows)
        if not js:
            raise RuntimeError("no joint_state received")
        jkeys = sorted(js)
        ckeys = sorted(cs)
        per = round(0.01 / self.step)
        n = int(round(self.t_end / 0.01))
        import bisect
        rows, exact = [], 0
        nan7 = [math.nan] * 7
        for i in range(n + 1):
            k = i * per
            a = bisect.bisect_right(jkeys, k) - 1
            jr = js[jkeys[max(a, 0)]]
            exact += (a >= 0 and jkeys[a] == k)
            if ckeys:
                b = bisect.bisect_right(ckeys, k) - 1
                cr = cs[ckeys[max(b, 0)]]
            else:
                cr = nan7
            rows.append([i * 0.01] + jr + cr)
        tmp = self.csv_path.with_suffix(".csv.partial")
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        with open(tmp, "w") as f:
            f.write(G.CSV_HEADER + "\n")
            for r in rows:
                f.write(f"{r[0]:.2f}," + ",".join("nan" if math.isnan(x) else f"{x:.6f}" for x in r[1:]) + "\n")
        tmp.replace(self.csv_path)
        return {"rows": len(rows), "grid_rows_exact": exact, "joint_samples": len(js), "cube_samples": len(cs)}


def reset_cube(node, offset=(0.0, 0.0)):
    """Put the cube back at its start pose (loop mode). No-op when Gazebo has no cube (render-only)."""
    import yaml
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    c = yaml.safe_load((G.ROOT / "common/scene.yaml").read_text())["cube"]
    req = Pose()
    req.name = c["name"]
    x, y, z = c["start"]["p"]
    req.position.x, req.position.y, req.position.z = x + offset[0], y + offset[1], z
    req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = c["start"]["q"]
    node.request(f"/world/{G.WORLD}/set_pose", req, Pose, Boolean, 2000)


def gui_screenshot(node, out_dir: Path, log=print):
    """Ask the gz GUI's Screenshot plugin (service /gui/screenshot) to save the 3D view.

    The request string is a *directory*; the plugin names the file by wall-clock time. The plugin
    only answers after the next GUI frame (often later than any sane timeout), and a blocking
    request from the Python bindings stalls our subscriber callbacks -> no joint commands for that
    long. So we fire the `gz service` CLI as a detached child process and never wait for it.
    """
    import subprocess
    d = out_dir / "gui"
    d.mkdir(parents=True, exist_ok=True)
    subprocess.Popen(["gz", "service", "-s", "/gui/screenshot", "--reqtype", "gz.msgs.StringMsg",
                      "--reptype", "gz.msgs.Boolean", "--timeout", "10000", "--req", f'data: "{d}"'],
                     env=G.gz_env(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    log(f"[controller] GUI screenshot requested -> {d}/<timestamp>.png")


def run_once(node, args, traj, csv_path, shots_dir, log=print, pub=None) -> dict:
    t_end = traj.duration + args.hold
    run = Run(node, traj, args.step, csv_path, shots_dir, t_end)
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.pose_pb2 import Pose
    node.subscribe(Model, f"/world/{G.WORLD}/model/{G.MODEL}/joint_state", run.on_joint_state)
    node.subscribe(Pose, "/model/cube/pose", run.on_cube)
    if shots_dir is not None:
        for cam in ("overview", "closeup"):
            node.subscribe(Image, f"/cam/{cam}", lambda m, c=cam: run.on_image(c, m))

    # A fresh world sits paused at iteration 0 with the arm at the home keyframe (gz_initial_state).
    # We do NOT use the world reset service: in gz-sim 8.15 it re-creates the PosePublisher system
    # and /model/cube/pose then stays silent. For loop iterations the arm has already returned home
    # (last keyframe), so we only put the cube back with /world/<w>/set_pose and offset the time.
    G.world_control(node, pause=True)
    t_wait = time.time() + 10
    while run.sim_t < 0 and time.time() < t_wait:
        time.sleep(0.05)
    if run.sim_t < 0:
        raise RuntimeError("no joint_state from the world")
    time.sleep(0.2)
    with run.lock:
        run.t0 = run.sim_t
    if pub is not None:
        pub.t0 = run.t0                         # link-pose-v1 sim_time = trajectory time on every loop
    if run.t0 > 0 or args.cube_offset:
        reset_cube(node, args.cube_offset or (0.0, 0.0))
        time.sleep(0.2)
    run.send_targets(0.0)                       # controllers hold home from the first step
    time.sleep(0.3 if shots_dir is None else 1.5)  # let camera subscriptions connect
    with run.lock:
        run.active = True
    # Unpause WITHOUT blocking: with the GUI attached the server answers the control request only
    # after ~3 s, and a blocking request from the Python bindings also blocks our subscriber
    # callbacks -> the first ~3 s of commands were lost. The `gz service` CLI in a child process
    # does not hold up this process.
    wall0 = time.time()
    G.world_control_async(pause=False)
    last_print = -1
    while True:
        with run.lock:
            t = run.sim_t
        run.drain_images()
        if t >= t_end:
            break
        if time.time() - wall0 > t_end * 6 + 30:
            raise RuntimeError(f"timeout: sim time stuck at {t:.3f}")
        if args.gui_shot is not None and args.first_loop and not getattr(run, "gui_shot_done", False) \
                and t >= args.gui_shot:
            run.gui_shot_done = True
            gui_screenshot(node, args.gui_shot_dir, log)
        if int(t) != last_print and t >= 0:
            last_print = int(t)
            if args.verbose:
                log(f"  sim t = {t:5.1f} s")
        time.sleep(0.01)
    G.world_control(node, pause=True)
    wall = time.time() - wall0
    time.sleep(0.5)
    run.drain_images()
    for cam in ("overview", "closeup"):
        node.unsubscribe(f"/cam/{cam}") if shots_dir is not None else None
    node.unsubscribe(f"/world/{G.WORLD}/model/{G.MODEL}/joint_state")
    node.unsubscribe("/model/cube/pose")
    info = {"t0_sim": round(run.t0, 3), "wall_s": round(wall, 2), "rtf": round(t_end / wall, 3), "commands": run.n_cmd}
    with run.lock:
        last_cube = run.cube_rows[max(run.cube_rows)] if run.cube_rows else None
        zmax = max(r[2] for r in run.cube_rows.values()) if run.cube_rows else None
    if last_cube is not None:   # quick per-loop verdict (the full check is scripts/check_run.py)
        import yaml
        tgt = yaml.safe_load((G.ROOT / "common/scene.yaml").read_text())["place_target"]["p"]
        info["cube_final"] = [round(v, 4) for v in last_cube[:3]]
        info["err_xy_mm"] = round(1000 * math.hypot(last_cube[0] - tgt[0], last_cube[1] - tgt[1]), 2)
        info["max_cube_z"] = round(zmax, 4)
    else:
        info["cube"] = "none in physics (render-only scene)"
    if csv_path is not None:
        info.update(run.write_csv(cube_present=True))
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--launch", choices=["headless", "gui", "none"], default="none",
                    help="start gz sim ourselves (and stop it at the end) or attach to a running one")
    ap.add_argument("--scene", choices=G.SCENES, default="matched")
    ap.add_argument("--control", choices=["velocity", "pid"], default="velocity",
                    help="joint controller mode baked into the generated model (with --launch)")
    ap.add_argument("--detector", choices=["", "ode", "bullet", "fcl", "dart"], default="",
                    help="DART collision detector baked into the generated world (with --launch)")
    ap.add_argument("--pad-twist", type=float, help="moving-jaw pad rotation [rad] (with --launch; default -0.2, 0 = 01-mujoco pads)")
    ap.add_argument("--csv", type=Path, help="write the SPEC run.csv here")
    ap.add_argument("--shots", type=Path, help="save camera screenshots + frames/ here")
    ap.add_argument("--loop", action="store_true", help="repeat forever (live talk)")
    ap.add_argument("--publish", metavar="HOST:PORT", help="also stream link-pose-v1 over UDP")
    ap.add_argument("--cube-offset", type=lambda s: tuple(float(v) for v in s.split(",")), metavar="DX,DY",
                    help="robustness test: move the cube start by DX,DY metres (via set_pose)")
    ap.add_argument("--hold", type=float, default=1.0, help="seconds logged after the last keyframe")
    ap.add_argument("--step", type=float, default=0.002, help="physics step of the world [s]")
    ap.add_argument("--partition", help="gz transport partition (default $GZ_PARTITION or 'so101')")
    ap.add_argument("--gui-shot", type=float, metavar="T",
                    help="GUI mode: save a screenshot of the gz GUI window at trajectory time T (first loop) "
                         "into <--shots or out/03-gazebo>/gui/")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    G.apply_env(args.partition)
    import functools
    import signal
    global print
    print = functools.partial(print, flush=True)
    # SIGTERM (e.g. `timeout`, just Ctrl-C forwarding) -> same clean shutdown as Ctrl-C, so the
    # gz sim process group we launched is always stopped
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    from gz.transport13 import Node

    server = None
    if args.launch != "none":
        probe = Node()
        t_wait = time.time() + 15
        while f"/world/{G.WORLD}/control" in probe.service_list() and time.time() < t_wait:
            time.sleep(0.5)   # a previous world on this partition is still shutting down
        if f"/world/{G.WORLD}/control" in probe.service_list():
            sys.exit(f"another '{G.WORLD}' world is already running on GZ_PARTITION="
                     f"{G.gz_env(args.partition)['GZ_PARTITION']}; stop it (just stop) or use --partition")
        G.OUT.mkdir(parents=True, exist_ok=True)
        server = G.launch_server(args.scene, gui=(args.launch == "gui"), log_path=G.OUT / f"gz_{args.launch}.log",
                                 partition=args.partition, control=args.control,
                                 detector=args.detector, pad_twist=args.pad_twist)
        print(f"[controller] launched gz sim ({args.launch}, scene={args.scene}), pid {server.pid}")
    pub = None
    try:
        node = Node()
        if not G.wait_for_service(node, f"/world/{G.WORLD}/control", 90):
            raise RuntimeError("gz world not found (is gz sim running with the same GZ_PARTITION?)")
        time.sleep(1.0 if args.launch == "none" else 3.0)
        if args.publish:
            from pose_publisher import PosePublisher
            host, port = args.publish.rsplit(":", 1)
            pub = PosePublisher(node, (host, int(port)))
            pub.start()
            print(f"[controller] streaming link-pose-v1 to {args.publish}")
        traj = G.Trajectory()
        args.gui_shot_dir = args.shots or G.OUT
        if args.launch == "gui" and args.shots:
            # Offscreen camera sensors + GUI in one server stalls the first seconds of the run
            # (observed: the first ~3 s of commands are lost). The GUI is the renderer here anyway.
            print("[controller] --shots is ignored in GUI mode (use --gui-shot T for a GUI screenshot)")
            args.shots = None
        n = 0
        while True:
            n += 1
            csv = args.csv if n == 1 else None    # only the first loop writes the log
            shots = args.shots if n == 1 else None
            args.first_loop = n == 1
            info = run_once(node, args, traj, csv, shots, pub=pub)
            print(f"[controller] run {n} done: " + json.dumps(info))
            if csv is not None:
                print(f"[controller] wrote {csv}")
            if not args.loop:
                break
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        if pub is not None:
            pub.stop()
        G.stop_process(server)


if __name__ == "__main__":
    main()
