#!/usr/bin/env python3
"""Generate the Gazebo (gz-sim 8 / SDF 1.10) model + worlds for demo 03 from the shared sources.

  * models/so101/model.sdf  <- assets/so101/so101_new_calib.urdf (kinematics, inertia, visual meshes)
  * worlds/so101_pick_<scene>.sdf <- common/scene.yaml (table, cube, target marker, physics step)

Run:  python3 scripts/build_world.py            (model + all three scene worlds)
      python3 scripts/build_world.py --scene render-only

Design notes (physics vs. rendering):
  * VISUALS are the URDF STL meshes, unchanged (this is all the Ogre2 renderer sees).
  * COLLISIONS are NOT the meshes. Like 01-mujoco, only the jaws collide, through primitive boxes
    (an inner pad + a fingertip block per jaw), copied from 01-mujoco/model/so101.xml so both
    engines grasp with the same geometry -- except that the moving-jaw pad is turned by PAD_TWIST
    so the two pads are parallel while holding the cube (see PAD_TWIST). Mesh-mesh contact in DART (ODE/FCL detector) is slow and
    the fixed jaw's mesh would make contact patches jitter; boxes give clean box-box contacts.
  * Every revolute joint gets a gz-sim JointPositionController (see GAINS below).
"""
from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent.parent          # 03-gazebo/
ROOT = HERE.parent
URDF = ROOT / "assets/so101/so101_new_calib.urdf"
SCENE = ROOT / "common/scene.yaml"
TRAJ = ROOT / "common/trajectory.yaml"

WORLD_NAME = "so101_pick"
MODEL_NAME = "so101"
SCENES = ("matched", "physics-only", "render-only")

# ---------------------------------------------------------------------------------------------
# Joint control.
# JointPositionController is used with <use_velocity_commands>: the plugin turns the position
# error into a joint *velocity* command, and DART realises it as a SERVO actuator whose torque is
# clamped to the joint's <effort> limit. That is how a hobby servo (STS3215) behaves: stiff
# position hold, bounded torque. The plain force-PID mode with 01-mujoco's gains is kept as
# `--control pid` for comparison: in DART it stays stable but lags by up to ~7 deg on the arm and
# the gripper barely follows, and the grasp fails (README, "what we tried"). MuJoCo's position
# actuators get away with those gains thanks to armature (rotor inertia) and implicit damping.
#   effort : torque limit [N m] (URDF says 10 for every joint; we lower it so the gripper squeezes
#            the cube with a realistic force, same ballpark as the MuJoCo forcerange)
#   vmax   : max commanded joint speed [rad/s] (cmd_max/cmd_min in velocity mode)
#   damping: SDF joint damping [N m s/rad] (DART integrates it implicitly -> no stability cost)
GAINS = {
    #               effort  vmax  damping
    "shoulder_pan":  (6.0,  4.0,  0.5),
    "shoulder_lift": (6.0,  4.0,  0.5),
    "elbow_flex":    (6.0,  4.0,  0.5),
    "wrist_flex":    (4.0,  4.0,  0.3),
    "wrist_roll":    (3.0,  4.0,  0.2),
    "gripper":       (1.2,  3.0,  0.2),
}

# Alternative: classic force PID (`--control pid`), with the MuJoCo position-actuator gains of
# 01-mujoco (kp, kd) and the same torque clamp (effort). Kept so the difference can be shown live;
# see README for what it does in DART.
PID_GAINS = {
    #               kp     kd
    "shoulder_pan":  (120.0, 4.0),
    "shoulder_lift": (150.0, 5.0),
    "elbow_flex":    (150.0, 5.0),
    "wrist_flex":    (80.0,  2.5),
    "wrist_roll":    (50.0,  1.5),
    "gripper":       (30.0,  1.0),
}
CONTROL = "velocity"   # set by --control
# DART collision detector: "" keeps gz-physics' default (ode). With the parallel jaw pads below
# (PAD_TWIST) ode, bullet and fcl all hold the cube steadily; see README "what we tried".
DETECTOR = ""          # set by --detector

# Jaw collision boxes, in the URDF link frames (copied from 01-mujoco/model/so101.xml).
# (link, name, xyz, rpy, full size)
PADS = [
    ("gripper_link", "fixed_jaw_pad", (-0.0125, 0, -0.079), (0, 0, 0), (0.006, 0.015, 0.042)),
    ("gripper_link", "fixed_jaw_tip", (-0.016, 0, -0.098), (0, 0, 0), (0.014, 0.014, 0.008)),
    ("moving_jaw_so101_v1_link", "moving_jaw_pad", (-0.0077, -0.0556, 0.0188), (-math.pi / 2, 0, "TWIST"),
     (0.006, 0.015, 0.042)),
    ("moving_jaw_so101_v1_link", "moving_jaw_tip", (-0.0042, -0.0746, 0.0188), (-math.pi / 2, 0, 0),
     (0.014, 0.014, 0.008)),
]
# PAD_TWIST: the moving-jaw pad is rotated about the jaw joint axis so that its face is PARALLEL
# to the fixed-jaw pad at the holding angle (gripper ~0.2 rad), instead of at gripper = 0 as in
# 01-mujoco. With the original pads the faces meet at ~11 deg, DART's box-box contact collapses to
# ~1 point per jaw, nothing resists rotation about the squeeze axis (DART has no torsional
# friction; MuJoCo's condim=4 does) and the cube swings like a pendulum by up to ~50 deg during the
# carry. Parallel faces give a 4-point face contact per jaw: the swing drops to ~1 deg.
PAD_TWIST = -0.2
PAD_MU = 1.0   # jaw pad friction (DART takes the min of the pair, so the cube's 1.0 is the binding value)

MATERIALS = {"3d_printed": (1.0, 0.82, 0.12, 1.0), "sts3215": (0.1, 0.1, 0.1, 1.0)}


def f(v) -> str:
    return " ".join(f"{x:.9g}" for x in v)


def sub(parent, tag, text=None, **attrib):
    e = ET.SubElement(parent, tag, {k: str(v) for k, v in attrib.items()})
    if text is not None:
        e.text = str(text)
    return e


def material(parent, rgba):
    m = sub(parent, "material")
    sub(m, "ambient", f(rgba))
    sub(m, "diffuse", f(rgba))
    sub(m, "specular", "0.3 0.3 0.3 1")


def surface(parent, mu):
    s = sub(parent, "surface")
    fr = sub(s, "friction")
    ode = sub(fr, "ode")
    sub(ode, "mu", mu)
    sub(ode, "mu2", mu)
    b = sub(s, "bounce")
    sub(b, "restitution_coefficient", 0)


def trajectory_home() -> dict[str, float]:
    t = yaml.safe_load(TRAJ.read_text())
    return dict(t["keyframes"][0]["q"])


# ---------------------------------------------------------------------------------------------
def build_model() -> Path:
    urdf = ET.parse(URDF).getroot()
    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    parent_of = {j.find("child").get("link"): j for j in joints}
    home = trajectory_home()

    sdf = ET.Element("sdf", version="1.10")
    model = sub(sdf, "model", name=MODEL_NAME)
    sub(model, "pose", "0 0 0 0 0 0")

    def origin(e):
        o = e.find("origin")
        if o is None:
            return (0, 0, 0), (0, 0, 0)
        return (tuple(float(x) for x in o.get("xyz", "0 0 0").split()),
                tuple(float(x) for x in o.get("rpy", "0 0 0").split()))

    for name, l in links.items():
        link = sub(model, "link", name=name)
        if name in parent_of:  # link frame = parent link frame * joint origin (joint value 0)
            j = parent_of[name]
            xyz, rpy = origin(j)
            sub(link, "pose", f(xyz + rpy), relative_to=j.find("parent").get("link"))
        inert = l.find("inertial")
        if inert is not None:
            xyz, rpy = origin(inert)
            m = float(inert.find("mass").get("value"))
            I = inert.find("inertia").attrib
            if m < 1e-6:  # gripper_frame_link is a massless marker; DART needs >0 mass/inertia
                m, I = 1e-5, {k: "1e-10" if k in ("ixx", "iyy", "izz") else "0" for k in I}
            i = sub(link, "inertial")
            sub(i, "pose", f(xyz + rpy))
            sub(i, "mass", m)
            ie = sub(i, "inertia")
            for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                sub(ie, k, I[k])
        for n, v in enumerate(l.findall("visual")):
            xyz, rpy = origin(v)
            mesh = v.find("geometry/mesh").get("filename")       # "assets/xxx.stl"
            vis = sub(link, "visual", name=f"visual_{n}")
            sub(vis, "pose", f(xyz + rpy))
            g = sub(sub(vis, "geometry"), "mesh")
            sub(g, "uri", f"model://{MODEL_NAME}/meshes/{Path(mesh).name}")
            mat = v.find("material")
            material(vis, MATERIALS.get(mat.get("name") if mat is not None else "", (0.7, 0.7, 0.7, 1)))
        for lname, pname, xyz, rpy, size in PADS:
            if lname != name:
                continue
            col = sub(link, "collision", name=pname)
            rpy = tuple(PAD_TWIST if v == "TWIST" else v for v in rpy)
            sub(col, "pose", f(tuple(xyz) + rpy))
            sub(sub(sub(col, "geometry"), "box"), "size", f(size))
            surface(col, PAD_MU)

    # base_link welded to the world: the URDF base frame is the world origin (SPEC).
    wj = sub(model, "joint", name="world_fixed", type="fixed")
    sub(wj, "parent", "world")
    sub(wj, "child", "base_link")

    for j in joints:
        jt = j.get("type")
        jn = j.get("name")
        e = sub(model, "joint", name=jn, type="fixed" if jt == "fixed" else "revolute")
        sub(e, "parent", j.find("parent").get("link"))
        sub(e, "child", j.find("child").get("link"))
        if jt == "fixed":
            continue
        # joint frame == child link frame (pose 0), URDF axis is expressed in that same frame
        ax = sub(e, "axis")
        sub(ax, "xyz", j.find("axis").get("xyz"))
        lim = j.find("limit")
        effort, vmax, damping = GAINS[jn]
        le = sub(ax, "limit")
        sub(le, "lower", lim.get("lower"))
        sub(le, "upper", lim.get("upper"))
        sub(le, "effort", effort)
        sub(le, "velocity", vmax)
        dyn = sub(ax, "dynamics")
        sub(dyn, "damping", damping)
        sub(dyn, "friction", 0.0)

    # ---- plugins: one JointPositionController per joint + joint state publisher
    for jn, (effort, vmax, _d) in GAINS.items():
        p = sub(model, "plugin", filename="gz-sim-joint-position-controller-system",
                name="gz::sim::systems::JointPositionController")
        sub(p, "joint_name", jn)
        if CONTROL == "velocity":
            sub(p, "use_velocity_commands", "true")
            sub(p, "cmd_max", vmax)
            sub(p, "cmd_min", -vmax)
        else:
            kp, kd = PID_GAINS[jn]
            sub(p, "p_gain", kp)
            sub(p, "d_gain", kd)
            sub(p, "i_gain", 0)
            sub(p, "cmd_max", effort)
            sub(p, "cmd_min", -effort)
        sub(p, "initial_position", f"{home[jn]:.6f}")
        # topic: /model/so101/joint/<joint>/0/cmd_pos (gz.msgs.Double)
    p = sub(model, "plugin", filename="gz-sim-joint-state-publisher-system",
            name="gz::sim::systems::JointStatePublisher")
    # topic: /world/so101_pick/model/so101/joint_state (gz.msgs.Model), every physics step
    # Python system that puts the joints at the trajectory's home keyframe at iteration 0
    p = sub(model, "plugin", filename="gz-sim-python-system-loader-system",
            name="gz::sim::systems::PythonSystemLoader")
    sub(p, "module_name", "gz_initial_state")

    out = HERE / "models" / MODEL_NAME
    out.mkdir(parents=True, exist_ok=True)
    ET.indent(sdf)
    header = ("<?xml version=\"1.0\"?>\n<!-- GENERATED by 03-gazebo/scripts/build_world.py from "
              "assets/so101/so101_new_calib.urdf. Do not edit; edit the generator. -->\n")
    (out / "model.sdf").write_text(header + ET.tostring(sdf, encoding="unicode") + "\n")
    (out / "model.config").write_text(
        "<?xml version=\"1.0\"?>\n<model>\n  <name>so101</name>\n  <version>1.0</version>\n"
        "  <sdf version=\"1.10\">model.sdf</sdf>\n  <description>SO-101 arm (generated from the URDF; "
        "jaw-only box collisions)</description>\n</model>\n")
    return out / "model.sdf"


# ---------------------------------------------------------------------------------------------
def look_at(eye, target):
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return tuple(eye) + (0.0, pitch, yaw)


CAMERAS = {  # name: (eye, target, hfov, w, h)
    "overview": ((0.62, -0.42, 0.40), (0.14, 0.0, 0.06), 0.95, 1280, 720),
    "closeup": ((0.50, 0.0, 0.16), (0.20, 0.0, 0.03), 0.95, 1280, 720),
}
CAMERA_HZ = 10


def build_world(scene_mode: str) -> Path:
    sc = yaml.safe_load(SCENE.read_text())
    phys = sc["physics"]
    sdf = ET.Element("sdf", version="1.10")
    w = sub(sdf, "world", name=WORLD_NAME)

    ph = sub(w, "physics", name="dart_2ms", type="dart")
    sub(ph, "max_step_size", phys["timestep"])
    sub(ph, "real_time_factor", 1.0)
    sub(ph, "real_time_update_rate", round(1.0 / phys["timestep"]))
    if DETECTOR:
        dart = sub(ph, "dart")
        sub(dart, "collision_detector", DETECTOR)
    sub(w, "gravity", f(phys["gravity"]))

    for fn, nm, extra in [
        ("gz-sim-physics-system", "gz::sim::systems::Physics",
         {"engine": {"filename": "gz-physics-dartsim-plugin"}}),   # DART, explicitly
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands", {}),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster", {}),
        ("gz-sim-sensors-system", "gz::sim::systems::Sensors", {"render_engine": "ogre2"}),
    ]:
        p = sub(w, "plugin", filename=fn, name=nm)
        for k, v in extra.items():
            if isinstance(v, dict):
                e = sub(p, k)
                for k2, v2 in v.items():
                    sub(e, k2, v2)
            else:
                sub(p, k, v)

    # GUI layout for `gz sim` windowed mode (Ogre2 3D scene, camera aimed at the workspace)
    gui = sub(w, "gui", fullscreen="0")
    gp = sub(gui, "plugin", filename="MinimalScene", name="3D View")
    gz_gui = sub(gp, "gz-gui")
    sub(gz_gui, "title", "3D View")
    sub(gz_gui, "property", "false", type="bool", key="showTitleBar")
    sub(gz_gui, "property", "RasterImage", type="string", key="state")
    sub(gp, "engine", "ogre2")
    sub(gp, "scene", "scene")
    sub(gp, "ambient_light", "0.4 0.4 0.4")
    sub(gp, "background_color", "0.75 0.8 0.86")
    sub(gp, "camera_pose", f(look_at((0.45, -0.32, 0.26), (0.15, 0.0, 0.05))))
    cc = sub(gp, "camera_clip")
    sub(cc, "near", 0.01)
    sub(cc, "far", 50)
    for fn, nm in [("GzSceneManager", "Scene Manager"), ("InteractiveViewControl", "Interactive view control"),
                   ("CameraTracking", "Camera Tracking"), ("MarkerManager", "Marker manager"),
                   ("SelectEntities", "Select Entities"), ("EntityContextMenuPlugin", "Entity context menu"),
                   ("Screenshot", "Screenshot")]:   # Screenshot: service /gui/screenshot (gz.msgs.StringMsg)
        q = sub(gui, "plugin", filename=fn, name=nm)
        qg = sub(q, "gz-gui")
        sub(qg, "property", "false", key="showTitleBar", type="bool")
        sub(qg, "property", "5", key="width", type="double")
        sub(qg, "property", "5", key="height", type="double")
        sub(qg, "property", "floating", key="state", type="string")
        sub(qg, "property", "false", key="resizable", type="bool")
    wc = sub(gui, "plugin", filename="WorldControl", name="World control")
    wcg = sub(wc, "gz-gui")
    sub(wcg, "title", "World control")
    sub(wcg, "property", "false", type="bool", key="showTitleBar")
    sub(wcg, "property", "false", type="bool", key="resizable")
    sub(wcg, "property", "72", type="double", key="height")
    sub(wcg, "property", "floating", type="string", key="state")
    anc = sub(wcg, "anchors", target="3D View")
    sub(anc, "line", own="left", target="left")
    sub(anc, "line", own="bottom", target="bottom")
    sub(wc, "play_pause", "true")
    sub(wc, "step", "true")
    sub(wc, "start_paused", "true")   # the controller unpauses at trajectory t = 0
    ws = sub(gui, "plugin", filename="WorldStats", name="World stats")
    wsg = sub(ws, "gz-gui")
    sub(wsg, "title", "World stats")
    sub(wsg, "property", "false", type="bool", key="showTitleBar")
    sub(wsg, "property", "false", type="bool", key="resizable")
    sub(wsg, "property", "110", type="double", key="height")
    sub(wsg, "property", "290", type="double", key="width")
    sub(wsg, "property", "floating", type="string", key="state")
    anc = sub(wsg, "anchors", target="3D View")
    sub(anc, "line", own="right", target="right")
    sub(anc, "line", own="bottom", target="bottom")
    for k in ("sim_time", "real_time", "real_time_factor", "iterations"):
        sub(ws, k, "true")

    sc_el = sub(w, "scene")
    sub(sc_el, "ambient", "0.4 0.4 0.4 1")
    sub(sc_el, "background", "0.75 0.8 0.86 1")
    sub(sc_el, "shadows", "true")

    light = sub(w, "light", type="directional", name="sun")
    sub(light, "cast_shadows", "true")
    sub(light, "pose", "0.5 -0.5 2 0 0 0")
    sub(light, "diffuse", "0.9 0.9 0.9 1")
    sub(light, "specular", "0.3 0.3 0.3 1")
    sub(light, "direction", "-0.4 0.3 -1")
    fill = sub(w, "light", type="point", name="fill")
    sub(fill, "cast_shadows", "false")
    sub(fill, "pose", "0.4 0.5 0.6 0 0 0")
    sub(fill, "diffuse", "0.35 0.35 0.35 1")
    att = sub(fill, "attenuation")
    sub(att, "range", 5)
    sub(att, "constant", 0.6)
    sub(att, "linear", 0.1)
    sub(att, "quadratic", 0.0)

    # ---- table: static box whose top face is z = 0
    t = sc["table"]
    tm = sub(w, "model", name="table")
    sub(tm, "static", "true")
    sub(tm, "pose", f((t["center_xy"][0], t["center_xy"][1], t["top_z"] - t["thickness"] / 2, 0, 0, 0)))
    tl = sub(tm, "link", name="link")
    size = (t["size_xy"][0], t["size_xy"][1], t["thickness"])
    col = sub(tl, "collision", name="collision")
    sub(sub(sub(col, "geometry"), "box"), "size", f(size))
    surface(col, t["friction"])
    vis = sub(tl, "visual", name="visual")
    sub(sub(sub(vis, "geometry"), "box"), "size", f(size))
    material(vis, (0.55, 0.42, 0.30, 1))

    # ---- place-target marker (visual only, no collision)
    pt = sc["place_target"]
    mm = sub(w, "model", name="place_target")
    sub(mm, "static", "true")
    sub(mm, "pose", f((pt["p"][0], pt["p"][1], 0.0005, 0, 0, 0)))
    ml = sub(mm, "link", name="link")
    mv = sub(ml, "visual", name="visual")
    sub(sub(sub(mv, "geometry"), "box"), "size", f((0.036, 0.036, 0.001)))
    material(mv, pt["rgba"])
    sub(mv, "transparency", 1 - pt["rgba"][3])

    # ---- the cube: exists in Gazebo unless scene == render-only (then only the renderer has it)
    if scene_mode != "render-only":
        c = sc["cube"]
        cm = sub(w, "model", name=c["name"])
        q = c["start"]["q"]
        sub(cm, "pose", f(tuple(c["start"]["p"]) + quat_to_rpy(q)))
        cl = sub(cm, "link", name="link")
        i = sub(cl, "inertial")
        sub(i, "mass", c["mass"])
        ie = sub(i, "inertia")
        I = c["mass"] * c["size"] ** 2 / 6.0
        for k, v in (("ixx", I), ("ixy", 0), ("ixz", 0), ("iyy", I), ("iyz", 0), ("izz", I)):
            sub(ie, k, v)
        col = sub(cl, "collision", name="collision")
        sub(sub(sub(col, "geometry"), "box"), "size", f([c["size"]] * 3))
        surface(col, c["friction"])
        vis = sub(cl, "visual", name="visual")
        sub(sub(sub(vis, "geometry"), "box"), "size", f([c["size"]] * 3))
        material(vis, c["rgba"])
        # cube world pose every physics step on /model/cube/pose (pose/info is only ~60 Hz,
        # the SPEC log is 100 Hz)
        pp = sub(cm, "plugin", filename="gz-sim-pose-publisher-system",
                 name="gz::sim::systems::PosePublisher")
        sub(pp, "publish_link_pose", "false")
        sub(pp, "publish_model_pose", "true")
        sub(pp, "publish_nested_model_pose", "false")
        sub(pp, "use_pose_vector_msg", "false")
        sub(pp, "update_frequency", -1)

    # ---- the robot
    inc = sub(w, "include")
    sub(inc, "uri", f"model://{MODEL_NAME}")
    sub(inc, "name", MODEL_NAME)
    sub(inc, "pose", "0 0 0 0 0 0")

    # ---- offscreen cameras (Ogre2) for headless screenshots: topic /cam/<name>
    cams = sub(w, "model", name="cameras")
    sub(cams, "static", "true")
    for name, (eye, target, hfov, wd, ht) in CAMERAS.items():
        l = sub(cams, "link", name=name)
        sub(l, "pose", f(look_at(eye, target)))
        s = sub(l, "sensor", name=name, type="camera")
        sub(s, "topic", f"cam/{name}")
        sub(s, "update_rate", CAMERA_HZ)
        sub(s, "always_on", "true")
        cam = sub(s, "camera")
        sub(cam, "horizontal_fov", hfov)
        im = sub(cam, "image")
        sub(im, "width", wd)
        sub(im, "height", ht)
        sub(im, "format", "R8G8B8")
        clip = sub(cam, "clip")
        sub(clip, "near", 0.01)
        sub(clip, "far", 20)

    out = HERE / "worlds" / f"{WORLD_NAME}_{scene_mode}.sdf"
    ET.indent(sdf)
    header = (f"<?xml version=\"1.0\"?>\n<!-- GENERATED by 03-gazebo/scripts/build_world.py "
              f"(scene mode: {scene_mode}) from common/scene.yaml. Do not edit. -->\n")
    out.write_text(header + ET.tostring(sdf, encoding="unicode") + "\n")
    return out


def quat_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, yaw)


def main():
    global CONTROL, DETECTOR, PAD_TWIST
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scene", choices=SCENES + ("all",), default="all")
    ap.add_argument("--control", choices=["velocity", "pid"], default="velocity",
                    help="JointPositionController mode (default velocity = servo-like, see GAINS)")
    ap.add_argument("--pad-twist", type=float, default=PAD_TWIST,
                    help="moving-jaw pad rotation [rad]; 0 = same pads as 01-mujoco")
    ap.add_argument("--detector", choices=["", "ode", "bullet", "fcl", "dart"], default="",
                    help="DART collision detector ('' = gz-physics default, which is ode)")
    a = ap.parse_args()
    PAD_TWIST = a.pad_twist
    CONTROL = a.control
    DETECTOR = a.detector
    print("wrote", build_model().relative_to(ROOT))
    for s in SCENES if a.scene == "all" else (a.scene,):
        print("wrote", build_world(s).relative_to(ROOT))


if __name__ == "__main__":
    main()
