"""Small damped-least-squares IK on the MuJoCo model (used only to *author* trajectory.yaml)."""

from __future__ import annotations

import mujoco
import numpy as np

from .common import JOINTS

# Points in the gripper_link frame (jaws point along -z; the moving jaw closes along -x onto the fixed jaw).
# Fixed-jaw pad inner face is at x = -0.0095 (see scripts/build_mjcf.py).
HELD_CUBE = np.array([0.0055, 0.0, -0.090])   # centre of a 3 cm cube pressed against the fixed pad
PICK_POINT = np.array([0.0115, 0.0, -0.090])  # same, but leaving a 6 mm gap to the fixed pad (margin
#   for engines that track slightly differently: the fixed jaw must not land on the cube)


def solve(m: mujoco.MjModel, point_local: np.ndarray, target_p: np.ndarray,
          target_R: np.ndarray, q0: np.ndarray, iters: int = 300, rot_w: float = 0.3) -> tuple[np.ndarray, float, float]:
    """Return arm q (first 5 joints) placing `point_local` (gripper_link frame) at target_p with
    gripper_link orientation target_R. Gripper joint is left untouched."""
    d = mujoco.MjData(m)
    bid = m.body("gripper_link").id
    dofs = [m.joint(j).dofadr[0] for j in JOINTS[:5]]
    qadr = [m.joint(j).qposadr[0] for j in JOINTS[:5]]
    lo = m.jnt_range[[m.joint(j).id for j in JOINTS[:5]], 0]
    hi = m.jnt_range[[m.joint(j).id for j in JOINTS[:5]], 1]
    d.qpos[qadr] = q0[:5]
    jacp = np.zeros((3, m.nv))
    jacr = np.zeros((3, m.nv))
    for _ in range(iters):
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        R = d.xmat[bid].reshape(3, 3)
        p = d.xpos[bid] + R @ point_local
        ep = target_p - p
        # rotation error as axis-angle of target_R * R^T
        Re = target_R @ R.T
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, Re.reshape(9))
        er = np.zeros(3)
        mujoco.mju_quat2Vel(er, q, 1.0)
        mujoco.mj_jac(m, d, jacp, jacr, p, bid)
        J = np.vstack([jacp[:, dofs], rot_w * jacr[:, dofs]])
        e = np.concatenate([ep, rot_w * er])
        lam = 1e-4
        dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
        d.qpos[qadr] = np.clip(d.qpos[qadr] + 0.5 * dq, lo, hi)
        if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4:
            break
    mujoco.mj_kinematics(m, d)
    R = d.xmat[bid].reshape(3, 3)
    p = d.xpos[bid] + R @ point_local
    Re = target_R @ R.T
    ang = float(np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1)))
    return d.qpos[qadr].copy(), float(np.linalg.norm(target_p - p)), ang


def top_down_R(closing_axis_world: np.ndarray) -> np.ndarray:
    """gripper_link orientation with jaws pointing straight down (gripper z = world +z) and the
    jaw closing direction (gripper x) along `closing_axis_world` (horizontal unit vector)."""
    z = np.array([0.0, 0.0, 1.0])
    x = np.asarray(closing_axis_world, float)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])
