"""Shared helpers for demo 03 (Gazebo Harmonic): paths, environment, trajectory, world control."""
from __future__ import annotations

import bisect
import os
import shutil
import subprocess
import time
from pathlib import Path

import yaml

DEMO = Path(__file__).resolve().parent.parent            # 03-gazebo/
ROOT = DEMO.parent
OUT = ROOT / "out" / "03-gazebo"
WORLD = "so101_pick"
MODEL = "so101"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
CSV_HEADER = ("t,shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper,"
              "cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz")
SCENES = ("matched", "physics-only", "render-only")


def gz_env(partition: str | None = None) -> dict:
    """Environment for the gz server/GUI and for our transport clients.

    GZ_PARTITION isolates our topics from any other Gazebo running on the machine; every process
    of this demo must use the same value (default "so101", override with $GZ_PARTITION).
    """
    env = dict(os.environ)
    env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
        [str(DEMO / "models")] + [p for p in env.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep) if p])
    env["PYTHONPATH"] = os.pathsep.join([str(DEMO / "scripts")] + [p for p in env.get("PYTHONPATH", "").split(os.pathsep) if p])
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
        [str(DEMO / "scripts")] + [p for p in env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(os.pathsep) if p])
    env["GZ_PARTITION"] = partition or env.get("GZ_PARTITION") or "so101"
    env.setdefault("GZ_IP", "127.0.0.1")   # keep discovery on loopback
    return env


def apply_env(partition: str | None = None):
    """Make *this* process use the demo's transport partition (call before creating a Node)."""
    os.environ.update({k: v for k, v in gz_env(partition).items() if k in ("GZ_PARTITION", "GZ_IP")})


def world_file(scene: str) -> Path:
    return DEMO / "worlds" / f"{WORLD}_{scene}.sdf"


def launch_server(scene: str, gui: bool, log_path: Path | None = None, verbose: int = 2,
                  partition: str | None = None, control: str = "velocity",
                  detector: str = "", pad_twist: float | None = None) -> subprocess.Popen:
    """Start gz sim PAUSED (the controller unpauses at trajectory t = 0).

    headless: `gz sim -s --headless-rendering` (server only; Ogre2 cameras render offscreen via EGL)
    gui:      `gz sim` (server + Ogre2 GUI window)
    """
    subprocess.run(["python3", str(DEMO / "scripts/build_world.py"), "--scene", scene, "--control", control,
                    "--detector", detector]
                   + ([] if pad_twist is None else ["--pad-twist", str(pad_twist)]),
                   check=True, stdout=subprocess.DEVNULL)
    cmd = ["gz", "sim", "-v", str(verbose)]
    cmd += ["-s", "--headless-rendering"] if not gui else []
    cmd += [str(world_file(scene))]
    out = open(log_path, "w") if log_path else subprocess.DEVNULL
    return subprocess.Popen(cmd, env=gz_env(partition), stdout=out, stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop_process(p: subprocess.Popen | None, timeout: float = 8.0):
    if p is None or p.poll() is not None:
        return
    import signal
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout)
    except Exception:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass


class Trajectory:
    """common/trajectory.yaml: linear interpolation of joint keyframes, hold after the last one."""

    def __init__(self, path: Path = ROOT / "common/trajectory.yaml"):
        d = yaml.safe_load(path.read_text())
        self.joints = d["joints"]
        assert self.joints == JOINTS, self.joints
        self.t = [float(k["t"]) for k in d["keyframes"]]
        self.q = [[float(k["q"][j]) for j in self.joints] for k in d["keyframes"]]
        self.labels = [k.get("label", "") for k in d["keyframes"]]
        self.duration = float(d.get("duration", self.t[-1]))

    def __call__(self, t: float) -> list[float]:
        if t <= self.t[0]:
            return list(self.q[0])
        if t >= self.t[-1]:
            return list(self.q[-1])
        i = bisect.bisect_right(self.t, t) - 1
        a = (t - self.t[i]) / (self.t[i + 1] - self.t[i])
        return [x0 + a * (x1 - x0) for x0, x1 in zip(self.q[i], self.q[i + 1])]


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nsec * 1e-9


def world_control(node, *, pause: bool | None = None, reset: bool = False, multi_step: int = 0,
                  timeout_ms: int = 3000) -> bool:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.world_control_pb2 import WorldControl
    req = WorldControl()
    if pause is not None:
        req.pause = pause
    if reset:
        req.reset.all = True
    if multi_step:
        req.multi_step = multi_step
    ok, rep = node.request(f"/world/{WORLD}/control", req, WorldControl, Boolean, timeout_ms)
    return bool(ok and rep.data)


def world_control_async(pause: bool, partition: str | None = None):
    """Fire-and-forget pause/unpause through the `gz service` CLI (see controller.run_once)."""
    return subprocess.Popen(
        ["gz", "service", "-s", f"/world/{WORLD}/control", "--reqtype", "gz.msgs.WorldControl",
         "--reptype", "gz.msgs.Boolean", "--timeout", "10000", "--req", f"pause: {str(pause).lower()}"],
        env=gz_env(partition), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def wait_for_service(node, name: str, timeout: float = 60.0) -> bool:
    t_end = time.time() + timeout
    while time.time() < t_end:
        if name in node.service_list():
            return True
        time.sleep(0.2)
    return False


def have_gz() -> bool:
    return shutil.which("gz") is not None
