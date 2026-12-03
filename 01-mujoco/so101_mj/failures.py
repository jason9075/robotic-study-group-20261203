"""Failure-mode scenes (common/failures.yaml): articulation explosion and ragdoll jitter.

Both reuse the normal scene and Sim loop; only the model settings and the trajectory differ.
"""

from __future__ import annotations

import itertools
from pathlib import Path

import mujoco
import numpy as np

from .common import JOINTS, ROOT, Trajectory, build_spec, load_yaml

FAILURES_YAML = ROOT / "common/failures.yaml"
KINDS = ("explosion", "jitter")


def load(path: Path = FAILURES_YAML) -> dict:
    return load_yaml(path)


def _yaw_quat(yaw: float) -> list[float]:
    return [float(np.cos(yaw / 2)), 0.0, 0.0, float(np.sin(yaw / 2))]


def _add_doll(spec: mujoco.MjSpec, cfg: dict, doll: dict) -> dict[str, list[float]]:
    """One ragdoll as a free torso with ball-jointed boxes; returns {body name: full box size}."""
    broken = doll["broken"]
    style = cfg["broken"] if broken else cfg["tuned"]
    ov = style.get("overlap", 0.0)
    prefix = doll["prefix"]
    bodies, sizes = {}, {}
    for part in cfg["parts"]:
        name, half = part["name"], part["half"]
        full = f"{prefix}_{name}"
        if "parent" not in part:
            body = spec.worldbody.add_body(name=full, pos=doll["p"], quat=_yaw_quat(doll["yaw"]))
            body.add_freejoint(name=full)
        else:
            pos = list(part["pos"])
            if broken and ov:
                # push each limb `ov` into its neighbour: arms into the torso, legs into each other
                if name.startswith("arm"):
                    pos[1] -= float(np.sign(pos[1]) * ov)
                elif name.startswith("leg"):
                    pos[1] = float(np.sign(pos[1]) * (half[1] - ov / 2))
            body = bodies[part["parent"]].add_body(name=full, pos=pos)
            joint = body.add_joint(name=full, type=mujoco.mjtJoint.mjJNT_BALL, pos=part["anchor"],
                                   range=[0, style["joint_range"]], limited=mujoco.mjtLimited.mjLIMITED_TRUE,
                                   damping=[style["joint_damping"]] * 3)
            if "solref" in style:
                joint.solref_limit = style["solref"]
        geom = body.add_geom(name=full, type=mujoco.mjtGeom.mjGEOM_BOX, size=half, density=cfg["density"],
                             rgba=doll["rgba"], friction=[0.8, 0.01, 0.001], condim=3)
        if "solref" in style:
            geom.solref = style["solref"]
        bodies[name] = body
        sizes[full] = [2 * h for h in half]
    if not style["self_collision"]:
        for a, b in itertools.combinations(bodies, 2):
            spec.add_exclude(bodyname1=f"{prefix}_{a}", bodyname2=f"{prefix}_{b}")
    return sizes


def build(kind: str, scene: dict, cfg: dict | None = None):
    """-> (model, trajectory, objects {name: size} for link-pose-v1, settle seconds)."""
    cfg = cfg or load()
    traj = Trajectory.load()
    if kind == "explosion":
        ex = cfg["explosion"]
        spec = build_spec(scene, with_cube=True)
        spec.option.timestep = ex["timestep"]
        spec.option.integrator = getattr(mujoco.mjtIntegrator, f"mjINT_{ex['integrator'].upper()}")
        armature = {j.name: j.armature for j in spec.joints if j.name in JOINTS}
        for j in spec.joints:
            if j.name in JOINTS and not ex["joint_limits"]:
                j.limited = mujoco.mjtLimited.mjLIMITED_FALSE
        for a in spec.actuators:
            a.biasprm[2] = -ex["kv_factor"] * armature[a.name] / ex["timestep"]  # position actuator: bias = -kp q - kv qdot
            a.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
            if not ex["force_limits"]:
                a.forcelimited = mujoco.mjtLimited.mjLIMITED_FALSE
        size = scene["cube"]["size"]
        return spec.compile(), traj, {scene["cube"]["name"]: [size] * 3}, 1.0
    if kind == "jitter":
        rd = cfg["ragdoll"]
        spec = build_spec(scene, with_cube=False)
        spec.option.solver = getattr(mujoco.mjtSolver, f"mjSOL_{rd['solver'].upper()}")
        spec.option.iterations = spec.option.ls_iterations = rd["iterations"]
        objects = {}
        for doll in rd["dolls"]:
            objects.update(_add_doll(spec, rd, doll))
        q0 = traj(0.0)
        hold = Trajectory(np.array([0.0, rd["duration"]]), np.array([q0, q0]), ["home", "home"])
        return spec.compile(), hold, objects, 0.0
    raise ValueError(f"unknown failure {kind!r}, expected one of {KINDS}")


class BlowupGuard:
    """Steps MuJoCo but, on a non-finite acceleration, restores the last finite state and freezes
    there (MuJoCo itself would reset to qpos0 and keep going). The clock keeps running so renderers
    and screenshot schedules keyed on sim_time still advance."""

    def __init__(self):
        self.t_blowup: float | None = None
        self._qpos = self._qvel = None

    def step(self, m: mujoco.MjModel, d: mujoco.MjData) -> None:
        if self.t_blowup is not None:
            d.time += m.opt.timestep
            return
        self._qpos, self._qvel, t = d.qpos.copy(), d.qvel.copy(), d.time
        mujoco.mj_step(m, d)
        # MuJoCo's divergence reset rewinds the clock (its warning counter is reset too, so the
        # count is not a reliable signal)
        if d.time < t + 0.5 * m.opt.timestep:
            self.t_blowup = t
            d.qpos[:], d.qvel[:] = self._qpos, self._qvel
            d.time = t + m.opt.timestep
            mujoco.mj_forward(m, d)
