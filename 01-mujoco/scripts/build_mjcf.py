"""Convert assets/so101/so101_new_calib.urdf into an MJCF model (01-mujoco/model/so101.xml).

Why a hand-written converter instead of MuJoCo's built-in URDF import:
  * we keep every URDF link name as the MuJoCo body name (link-pose-v1 needs them verbatim),
  * we add things URDF cannot express: position actuators, armature, damping, grasp site,
  * we replace the collision meshes with primitives we control (see JAW COLLISION below).

The URDF and STL files are read-only inputs; meshes are referenced by relative path, not copied.

JAW COLLISION (documented choice)
  MuJoCo collides meshes through their convex hull. The fixed jaw is part of one big printed part
  (wrist_roll_follower), so its hull would fill the space between the jaws and nothing could be
  grasped. We therefore give the robot *only* primitive collision boxes:
    - one pad on the inner face of the fixed jaw   (body gripper_link)
    - one pad on the inner face of the moving jaw  (body moving_jaw_so101_v1_link)
    - a coarse box per fingertip so the jaws cannot pass through the table
  All STL meshes are visual-only (contype=conaffinity=0). The arm links never touch anything in
  this task, so they have no collision at all (cheaper and avoids spurious self-contacts).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent.parent  # 01-mujoco/
ROOT = HERE.parent
URDF = ROOT / "assets/so101/so101_new_calib.urdf"
OUT = HERE / "model/so101.xml"
MESHDIR_REL = "../../assets/so101/assets"  # relative to model/

# ---------------------------------------------------------------- actuation parameters
# Position actuators (MuJoCo <position>): torque = kp*(q_target - q) - kv*qdot, clipped to forcerange.
# kp is high-ish so that gravity sag stays < ~0.5 deg (the trajectory is open-loop joint targets);
# armature models the STS3215 rotor inertia reflected through its ~1:345 gearbox and also keeps the
# light links numerically stable at a 2 ms step; damping gives near-critical response.
JOINT_PARAMS = {
    #               kp     kv    forcerange  armature damping frictionloss
    "shoulder_pan": (120.0, 4.0, 6.0, 0.03, 0.5, 0.02),
    "shoulder_lift": (150.0, 5.0, 6.0, 0.03, 0.5, 0.02),
    "elbow_flex": (150.0, 5.0, 6.0, 0.03, 0.5, 0.02),
    "wrist_flex": (80.0, 2.5, 4.0, 0.02, 0.3, 0.02),
    "wrist_roll": (50.0, 1.5, 3.0, 0.01, 0.2, 0.02),
    # gripper: force-limited so that squeezing the cube saturates at a gentle torque (~1.2 Nm,
    # ~14 N at the jaw tip) instead of crushing through it.
    "gripper": (30.0, 1.0, 1.2, 0.01, 0.2, 0.02),
}

RGBA = {"3d_printed": "1.0 0.82 0.12 1", "sts3215": "0.1 0.1 0.1 1"}


def f(x: float) -> str:
    s = f"{x:.6g}"
    return "0" if s in ("-0", "0") else s


def vec(v) -> str:
    return " ".join(f(x) for x in v)


def rpy_to_quat(r: float, p: float, y: float) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw -> quaternion [w x y z] (R = Rz(y) Ry(p) Rx(r))."""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    q = np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])
    return q / np.linalg.norm(q)


def quat_to_mat(q) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(m) -> np.ndarray:
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(m, dtype=float).reshape(9))
    return q


def parse_origin(el):
    o = el.find("origin") if el is not None else None
    if o is None:
        return np.zeros(3), np.array([1.0, 0, 0, 0])
    xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
    return np.array(xyz), rpy_to_quat(*rpy)


def main() -> None:
    urdf = ET.parse(URDF).getroot()
    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    children: dict[str, list] = {}
    child_set = set()
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)
        child_set.add(j.find("child").get("link"))
    root_link = next(n for n in links if n not in child_set)

    mesh_files = sorted({m.get("filename") for m in urdf.iter("mesh")})

    mj = ET.Element("mujoco", model="so101")
    ET.SubElement(mj, "compiler", angle="radian", meshdir=MESHDIR_REL, autolimits="true")
    default = ET.SubElement(mj, "default")
    dso = ET.SubElement(default, "default", {"class": "so101"})
    vis = ET.SubElement(dso, "default", {"class": "visual"})
    ET.SubElement(vis, "geom", type="mesh", contype="0", conaffinity="0", group="2", density="0")
    col = ET.SubElement(dso, "default", {"class": "pad"})
    # condim 4 adds torsional friction so the cube does not spin in the grasp
    ET.SubElement(col, "geom", type="box", group="3", rgba="0.9 0.2 0.2 0.5", density="0",
                  friction="1.0 0.02 0.001", condim="4", solref="0.004 1", solimp="0.95 0.99 0.001",
                  contype="1", conaffinity="1", priority="1")

    asset = ET.SubElement(mj, "asset")
    for fn in mesh_files:
        ET.SubElement(asset, "mesh", name=Path(fn).stem, file=Path(fn).name)
    for mname, rgba in RGBA.items():
        ET.SubElement(asset, "material", name=mname, rgba=rgba, specular="0.3", shininess="0.4")

    world = ET.SubElement(mj, "worldbody")

    def emit_link(parent_el, link_name: str, pos, quat, joint=None):
        attrs = {"name": link_name, "childclass": "so101"}
        if np.linalg.norm(pos) > 0:
            attrs["pos"] = vec(pos)
        if not np.allclose(quat, [1, 0, 0, 0]):
            attrs["quat"] = vec(quat)
        body = ET.SubElement(parent_el, "body", attrs)
        link = links[link_name]
        inert = link.find("inertial")
        if inert is not None:
            m = float(inert.find("mass").get("value"))
            if m > 1e-6:
                ipos, _ = parse_origin(inert)
                I = inert.find("inertia")
                fi = [float(I.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
                ET.SubElement(body, "inertial", pos=vec(ipos), mass=f(m), fullinertia=vec(fi))
        if joint is not None:
            jn = joint.get("name")
            lim = joint.find("limit")
            axis = [float(v) for v in joint.find("axis").get("xyz").split()]
            kp, kv, fr, arm, damp, fl = JOINT_PARAMS[jn]
            ET.SubElement(body, "joint", name=jn, type="hinge", axis=vec(axis),
                          range=f"{f(float(lim.get('lower')))} {f(float(lim.get('upper')))}",
                          armature=f(arm), damping=f(damp), frictionloss=f(fl))
        for v in link.findall("visual"):
            vp, vq = parse_origin(v)
            mesh = Path(v.find("geometry/mesh").get("filename")).stem
            mat = v.find("material").get("name")
            ET.SubElement(body, "geom", {"class": "visual", "mesh": mesh, "material": mat,
                                         "pos": vec(vp), "quat": vec(vq)})
        add_extras(body, link_name)
        for cj in children.get(link_name, []):
            cpos, cquat = parse_origin(cj)
            jtype = cj.get("type")
            emit_link(body, cj.find("child").get("link"), cpos, cquat,
                      None if jtype == "fixed" else cj)
        return body

    # gripper joint frame inside gripper_link (needed to express moving-jaw pads in jaw frame)
    gj = next(j for j in joints if j.get("name") == "gripper")
    gj_pos, gj_quat = parse_origin(gj)
    gj_R = quat_to_mat(gj_quat)

    def add_extras(body, link_name):
        # Pads are boxes; numbers derived from the jaw STL cross-sections (see README).
        # Gripper_link frame: jaws point along -z, they close along x; fixed jaw inner face at x~-0.009.
        if link_name == "gripper_link":
            ET.SubElement(body, "geom", {"class": "pad", "name": "fixed_jaw_pad",
                                         "pos": "-0.0125 0 -0.079", "size": "0.003 0.0075 0.021"})
            ET.SubElement(body, "geom", {"class": "pad", "name": "fixed_jaw_tip",
                                         "pos": "-0.016 0 -0.098", "size": "0.007 0.007 0.004"})
            # grasp site: where the centre of a held 3 cm cube sits (cube pressed against fixed pad)
            ET.SubElement(body, "site", name="grasp", pos="0.0055 0 -0.080", size="0.004",
                          rgba="0 1 0 1", group="4")
        if link_name == "moving_jaw_so101_v1_link":
            # pad defined in gripper_link frame at q_gripper = 0, mapped into the jaw frame
            for name, p_g, size in (("moving_jaw_pad", [0.0125, 0, -0.079], "0.003 0.0075 0.021"),
                                    ("moving_jaw_tip", [0.016, 0, -0.098], "0.007 0.007 0.004")):
                p_j = gj_R.T @ (np.array(p_g) - gj_pos)
                q_j = mat_to_quat(gj_R.T)
                ET.SubElement(body, "geom", {"class": "pad", "name": name, "pos": vec(p_j),
                                             "quat": vec(q_j), "size": size})

    emit_link(world, root_link, np.zeros(3), np.array([1.0, 0, 0, 0]))

    act = ET.SubElement(mj, "actuator")
    for j in joints:
        if j.get("type") == "fixed":
            continue
        jn = j.get("name")
        kp, kv, fr, *_ = JOINT_PARAMS[jn]
        lim = j.find("limit")
        ET.SubElement(act, "position", name=jn, joint=jn, kp=f(kp), kv=f(kv),
                      forcerange=f"{f(-fr)} {f(fr)}",
                      ctrlrange=f"{f(float(lim.get('lower')))} {f(float(lim.get('upper')))}")

    # keep actuator order = SPEC joint order
    order = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    acts = sorted(list(act), key=lambda e: order.index(e.get("name")))
    for e in list(act):
        act.remove(e)
    for e in acts:
        act.append(e)

    ET.indent(mj, space="  ")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    header = ("<!-- GENERATED by 01-mujoco/scripts/build_mjcf.py from assets/so101/so101_new_calib.urdf."
              " Do not edit by hand; edit the generator and re-run `just build-model`. -->\n")
    OUT.write_text(header + ET.tostring(mj, encoding="unicode") + "\n")
    print(f"wrote {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
