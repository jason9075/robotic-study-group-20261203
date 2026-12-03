"""Physics loop for demo 01: MuJoCo steps the world, the trajectory feeds position actuators.

Physics and rendering are decoupled on purpose:
  * `Sim.step()` only advances MuJoCo physics (500 Hz).
  * hooks are called at fixed *sim-time* rates: CSV logging (100 Hz) and "frame" consumers (60 Hz):
    the native viewer, the offscreen renderer, the link-pose-v1 UDP publisher, the JSONL recorder.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .common import JOINTS, Trajectory

CSV_HEADER = ("t,shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper,"
              "cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz")


@dataclass
class Sim:
    m: mujoco.MjModel
    traj: Trajectory
    scene: dict
    settle: float = 1.0          # extra seconds after the last keyframe (hold final targets)
    # failure scenes (so101_mj/failures.py): called after every reset; steps MuJoCo in place of mj_step
    after_reset: object = None
    stepper: object = None
    d: mujoco.MjData = field(init=False)

    def __post_init__(self):
        self.d = mujoco.MjData(self.m)
        self.qadr = np.array([self.m.joint(j).qposadr[0] for j in JOINTS])
        self.has_cube = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "cube") >= 0
        if self.has_cube:
            self.cube_qadr = self.m.joint("cube").qposadr[0]
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        q0 = self.traj(0.0)
        self.d.qpos[self.qadr] = q0       # initial joint state = first keyframe (SPEC contract)
        self.d.ctrl[:] = q0
        mujoco.mj_forward(self.m, self.d)
        if self.after_reset:
            self.after_reset(self)

    @property
    def t(self) -> float:
        # d.time accumulates float error; snap to the step grid so logs are exactly 0.01 s apart
        dt = self.m.opt.timestep
        return round(self.d.time / dt) * dt

    @property
    def end_time(self) -> float:
        return self.traj.duration + self.settle

    def step(self):
        self.d.ctrl[:] = self.traj(self.d.time)
        if self.stepper:
            self.stepper(self.m, self.d)
        else:
            mujoco.mj_step(self.m, self.d)

    def measured_q(self) -> np.ndarray:
        return self.d.qpos[self.qadr].copy()

    def cube_pose(self) -> np.ndarray:
        if not self.has_cube:
            return np.full(7, np.nan)
        return self.d.qpos[self.cube_qadr:self.cube_qadr + 7].copy()  # x y z qw qx qy qz

    def csv_row(self) -> str:
        vals = [self.t, *self.measured_q(), *self.cube_pose()]
        return ",".join(f"{v:.6f}" for v in vals)

    def run(self, on_log=None, on_frame=None, log_hz: float = 100.0, frame_hz: float = 60.0,
            until: float | None = None, pacer=None):
        """Advance to `until` (default end_time). on_log(sim) at log_hz, on_frame(sim) at frame_hz.
        pacer(sim) is called after every physics step (used for real-time pacing / viewer)."""
        until = self.end_time if until is None else until
        dt = self.m.opt.timestep
        n_end = int(round(until / dt))
        n = int(round(self.t / dt))
        k_log = k_frame = 0
        while True:
            t = n * dt  # exact sim time of this step (avoids float drift in d.time)
            if on_log and t + 1e-9 >= k_log / log_hz:
                on_log(self)
                k_log += 1
            if on_frame and t + 1e-9 >= k_frame / frame_hz:
                on_frame(self)
                k_frame += 1
            if n >= n_end:
                break
            self.step()
            n += 1
            if pacer and pacer(self) is False:
                return False
        return True


def placement_report(sim: Sim) -> dict:
    sc = sim.scene
    tgt = np.array(sc["place_target"]["p"])
    start = np.array(sc["cube"]["start"]["p"])
    pose = sim.cube_pose()
    p, q = pose[:3], pose[3:]
    err_xy = float(np.linalg.norm(p[:2] - tgt[:2]))
    # yaw of the cube (mod 90 deg, a cube is 4-fold symmetric about z)
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    yaw90 = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    tilt = math.degrees(math.acos(min(1.0, abs(1 - 2 * (x * x + y * y)))))
    return {
        "cube_final_p": [round(float(v), 5) for v in p],
        "cube_final_q": [round(float(v), 5) for v in q],
        "target_p": tgt.tolist(),
        "start_p": start.tolist(),
        "err_xy_m": round(err_xy, 5),
        "err_xyz_m": round(float(np.linalg.norm(p - tgt)), 5),
        "dz_m": round(float(p[2] - tgt[2]), 5),
        "moved_m": round(float(np.linalg.norm(p[:2] - start[:2])), 5),
        "yaw_mod90_deg": round(math.degrees(yaw90), 3),
        "tilt_deg": round(tilt, 3),
        "tolerance_m": sc["place_target"]["tolerance"],
        "success": bool(err_xy <= sc["place_target"]["tolerance"]),
    }
