"""Demo 05: SO-101 pick-and-place — Isaac Sim 6 with PhysX (physics) and RTX (rendering).

Run with Isaac Sim's Python (see Justfile / scripts/isaac-python.sh):
  scripts/isaac-python.sh run.py --headless            # out/05-isaac/run.csv, RTX screenshots, frames, mp4
  scripts/isaac-python.sh run.py                       # windowed Isaac Sim, real time (live talk)
  scripts/isaac-python.sh run.py --loop                # windowed, repeats the task forever
  scripts/isaac-python.sh run.py --headless --still-t 8.1 --pt-spp 512   # + path-traced webcam still

Sim2real dressing (props, HDRI, oak desk, painted cube; sim2real.py, common/SPEC.md) is on by default
when assets/props/ exists; --dressing bare draws the plain scene. Neither changes run.csv.

The two halves are kept visibly separate in the main loop:
  * physics:   SimulationManager.step()   -> one PhysX step (2 ms), no rendering
  * rendering: RenderingManager.render()  -> one RTX frame of the current state, no physics
so the CSV (physics) is the same no matter how often (or whether) we render.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT_DEFAULT = Path(os.environ.get("OUTPUT_DIR", ROOT / "out/05-isaac"))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--headless", action="store_true", help="no window: offscreen RTX screenshots + frames")
ap.add_argument("--loop", action="store_true", help="windowed: repeat the task forever (live talk)")
ap.add_argument("--passes", type=int, default=0, help="with --loop: stop after N passes (0 = forever)")
ap.add_argument("--out", type=Path, default=OUT_DEFAULT, help="output dir (default out/05-isaac or $OUTPUT_DIR)")
ap.add_argument("--csv", type=Path, default=None, help="100 Hz log per SPEC (default <out>/run.csv)")
ap.add_argument("--frames", type=float, default=10.0, help="headless frame-sequence rate in fps (0 = off)")
ap.add_argument("--no-render", action="store_true", help="headless: physics only, no RTX frames at all")
ap.add_argument("--dt", type=float, default=None, help="physics step in s (default scene.yaml: 0.002)")
ap.add_argument("--settle", type=float, default=1.0, help="seconds to hold after the last keyframe")
ap.add_argument("--wall", action="store_true")
ap.add_argument("--no-cube", action="store_true", help="scene without the cube")
ap.add_argument("--show-colliders", action="store_true", help="render the jaw collision pads (red boxes)")
ap.add_argument("--dressing", choices=["auto", "sim2real", "bare"], default="auto",
                help="sim2real set dressing (props, HDRI, wood desk, painted cube; common/SPEC.md) or the bare "
                     "scene; auto = sim2real when assets/props/ exists")
ap.add_argument("--props-root", default=None,
                help="override scene.yaml dressing.assets_root (repo-relative or absolute; e.g. to test the fallback)")
ap.add_argument("--camera", choices=["overview", "closeup", "real", "gripper"], default="overview",
                help="windowed: viewport camera (real = the shared webcam viewpoint, gripper = the camera on the gripper)")
ap.add_argument("--frames-cam", choices=["overview", "closeup", "real", "gripper"], default="overview",
                help="headless: camera of the frame sequence / mp4")
ap.add_argument("--still-t", type=float, default=None,
                help="headless: at this sim time also write real_cam.png, overview.png, closeup.png")
ap.add_argument("--pt-spp", type=int, default=0,
                help="with --still-t: also path-trace real_cam_pt.png / overview_pt.png with this many "
                     "samples per pixel (RTX PathTracing, accumulated; 0 = off)")
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
args, _unknown = ap.parse_known_args()
CSV_PATH = args.csv or args.out / "run.csv"

# ------------------------------------------------------------------------------------------------
# SimulationApp must exist before any omni / isaacsim / pxr import.
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({
    "headless": args.headless,
    "width": args.width,
    "height": args.height,
    "renderer": "RaytracedLighting",      # RTX real-time; PathTracing is far too slow for this
    "anti_aliasing": 3,
    "extra_args": [
        # make sure PhysX (not Newton) is the physics engine of this demo
        "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
        "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
    ],
})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.usd  # noqa: E402
import yaml  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402

import sim2real  # noqa: E402  (needs pxr, so after SimulationApp)

TAG = "[05-isaac]"
SCENE = yaml.safe_load(open(ROOT / "common/scene.yaml"))
TRAJ = yaml.safe_load(open(ROOT / "common" / ("wall.yaml" if args.wall else "trajectory.yaml")))
BLOCKS = {} if args.no_cube else TRAJ.get("blocks", {"cube": SCENE["cube"]["start"]["p"]})
if args.dressing == "auto":
    _droot = args.props_root or (SCENE.get("dressing") or {}).get("assets_root", "assets/props")
    args.dressing = "sim2real" if (ROOT / _droot).is_dir() else "bare"
    if args.dressing == "bare":
        print(f"dressing: {_droot} missing (run 'just props'); using the bare scene")   # the one warning line
DRESSING_FALLBACK = args.dressing == "bare" and "--dressing" not in sys.argv
URDF = ROOT / "assets/so101/so101_new_calib.urdf"
ROBOT_USD = HERE / "model/so101/so101_new_calib/so101_new_calib.usda"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
CSV_HEADER = ("t,shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper,"
              "cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz")
DRESSING = None
GRIPPER_CAM = None   # USD path of the gripper camera (build_stage)
SHOTS = [(0.0, "00_home"), (4.3, "01_grasp_pose"), (5.8, "02_grasped"), (8.1, "03_carry"),
         (10.9, "04_placed"), (12.0, "05_released"), (14.99, "06_end")]
if args.wall:
    SHOTS = [(1.0, "00_wall"), (1.9, "01_impact"), (4.0, "02_settled")]

# ------------------------------------------------------------------------------------------------
# PHYSICS PARAMETERS (PhysX articulation joint drives).
# PhysX drive: torque = stiffness*(q_target - q) + damping*(0 - qdot), clipped to maxForce.
# Values are the same SI gains as 01-mujoco (kp, kv + passive damping, force limit, armature) so the
# two engines are compared with the same "servo". USD angular drives are authored per DEGREE, so
# run.py converts (x pi/180) when writing them. Gripper: low force limit (1.2 Nm, ~14 N at the jaw)
# so commanding it *through* the cube squeezes gently instead of crushing.
JOINT_PARAMS = {
    #                kp[Nm/rad] kd[Nm s/rad] maxF[Nm] armature[kg m^2]
    "shoulder_pan": (120.0, 4.5, 6.0, 0.03),
    "shoulder_lift": (150.0, 5.5, 6.0, 0.03),
    "elbow_flex": (150.0, 5.5, 6.0, 0.03),
    "wrist_flex": (80.0, 2.8, 4.0, 0.02),
    "wrist_roll": (50.0, 1.7, 3.0, 0.01),
    "gripper": (30.0, 1.2, 1.2, 0.01),
}
# Jaw collision pads: the URDF collision meshes are replaced by boxes (same as 01-mujoco). PhysX
# would use the convex hull of each STL, and the fixed jaw is part of one big printed part whose
# hull fills the gap between the jaws. Boxes in the gripper_link frame (centre, half-size) [m];
# the moving-jaw boxes are given at gripper = 0 and mapped into the jaw link frame.
PADS_FIXED = {"fixed_jaw_pad": ([-0.0125, 0, -0.079], [0.003, 0.0075, 0.021]),
              "fixed_jaw_tip": ([-0.016, 0, -0.098], [0.007, 0.007, 0.004])}
PADS_MOVING = {"moving_jaw_pad": ([0.0125, 0, -0.079], [0.003, 0.0075, 0.021]),
               "moving_jaw_tip": ([0.016, 0, -0.098], [0.007, 0.007, 0.004])}
CONTACT_OFFSET = 0.002   # m, PhysX starts generating contacts this far out (default is ~2 cm)
REST_OFFSET = 0.0        # m, bodies rest exactly touching


# ------------------------------------------------------------------------------------------------
class Trajectory:
    def __init__(self, data: dict):
        self.t = np.array([k["t"] for k in data["keyframes"]], dtype=float)
        self.q = np.array([[k["q"][j] for j in JOINTS] for k in data["keyframes"]], dtype=float)
        self.duration = float(self.t[-1])

    def __call__(self, t: float) -> np.ndarray:
        return np.array([np.interp(t, self.t, self.q[:, i]) for i in range(len(JOINTS))])


def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def gripper_joint_origin():
    j = next(j for j in ET.parse(URDF).getroot().findall("joint") if j.get("name") == "gripper")
    o = j.find("origin")
    return (np.array([float(v) for v in o.get("xyz").split()]),
            rpy_to_quat(*[float(v) for v in o.get("rpy").split()]))


def write_png(path: Path, rgb: np.ndarray):
    """Minimal PNG writer (Kit's Python has no PIL)."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[i].tobytes() for i in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


# ------------------------------------------------------------------------------------------------
def preview_material(stage, path, rgb, opacity=1.0, roughness=0.5, metallic=0.0):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    # scene.yaml colours are sRGB; the RTX renderer shades in linear space
    lin = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*lin))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    if opacity < 1.0:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def physics_material(stage, path, friction, restitution=0.0):
    prim = stage.DefinePrim(path, "Material")
    m = UsdPhysics.MaterialAPI.Apply(prim)
    m.CreateStaticFrictionAttr(friction)
    m.CreateDynamicFrictionAttr(friction)
    m.CreateRestitutionAttr(restitution)
    pm = PhysxSchema.PhysxMaterialAPI.Apply(prim)
    pm.CreateFrictionCombineModeAttr("average")
    pm.CreateRestitutionCombineModeAttr("min")
    return UsdShade.Material(prim)


def box(stage, path, center, half, quat=(1, 0, 0, 0), collide=True, visible=True):
    """A box as Xform(translate, orient) + Cube(size 1, scale) so PhysX gets the right bounds."""
    xf = UsdGeom.Xform.Define(stage, path)
    xa = UsdGeom.Xformable(xf)
    xa.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    xa.AddOrientOp().Set(Gf.Quatf(*map(float, quat)))
    cube = UsdGeom.Cube.Define(stage, path + "/geom")
    cube.CreateSizeAttr(1.0)
    UsdGeom.Xformable(cube).AddScaleOp().Set(Gf.Vec3f(*[2 * float(h) for h in half]))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        pc = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
        pc.CreateContactOffsetAttr(CONTACT_OFFSET)
        pc.CreateRestOffsetAttr(REST_OFFSET)
    if not visible:
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
    return cube


def bind(prim, mat, purpose=None):
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    if purpose:
        api.Bind(mat, UsdShade.Tokens.weakerThanDescendants, purpose)
    else:
        api.Bind(mat)


def look_at_camera(stage, path, eye, target, focal=24.0):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * args.height / args.width)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(cam).AddTransformOp().Set(view.GetInverse())
    return path


def build_stage(traj: Trajectory):
    omni.usd.get_context().new_stage()
    simulation_app.update()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # ---------------- physics scene: 500 Hz, TGS, CPU PhysX
    dt = args.dt or SCENE["physics"]["timestep"]
    g = np.array(SCENE["physics"]["gravity"], dtype=float)
    ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    ps.CreateGravityDirectionAttr(Gf.Vec3f(*(g / np.linalg.norm(g))))
    ps.CreateGravityMagnitudeAttr(float(np.linalg.norm(g)))
    px = PhysxSchema.PhysxSceneAPI.Apply(ps.GetPrim())
    px.CreateTimeStepsPerSecondAttr(int(round(1.0 / dt)))
    px.CreateSolverTypeAttr("TGS")
    px.CreateEnableGPUDynamicsAttr(False)
    px.CreateBroadphaseTypeAttr("MBP")
    px.CreateEnableStabilizationAttr(False)
    px.CreateEnableCCDAttr(False)

    # ---------------- lights (render side only)
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(250.0)
    dome.CreateColorAttr(Gf.Vec3f(0.85, 0.9, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(1200.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(40.0, 15.0, 30.0))
    key = UsdLux.SphereLight.Define(stage, "/World/Lights/Key")
    key.CreateIntensityAttr(6000.0)
    key.CreateRadiusAttr(0.15)
    UsdGeom.Xformable(key).AddTranslateOp().Set(Gf.Vec3d(0.6, -0.5, 0.9))

    # ---------------- table (static collider) + floor (visual only)
    tb = SCENE["table"]
    tmat = physics_material(stage, "/World/PhysicsMaterials/table", tb["friction"])
    tcol = box(stage, "/World/table", [*tb["center_xy"], tb["top_z"] - tb["thickness"] / 2],
               [tb["size_xy"][0] / 2, tb["size_xy"][1] / 2, tb["thickness"] / 2])
    bind(tcol.GetPrim(), tmat, "physics")
    bind(tcol.GetPrim(), preview_material(stage, "/World/Looks/table", (0.55, 0.42, 0.30), roughness=0.6))
    floor = box(stage, "/World/floor", [0.15, 0, -0.75], [3, 3, 0.01], collide=False)
    bind(floor.GetPrim(), preview_material(stage, "/World/Looks/floor", (0.22, 0.23, 0.25), roughness=0.9))
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):  # table legs, visual only
        leg = box(stage, f"/World/table_leg{i}", [tb["center_xy"][0] + sx * 0.36, sy * 0.36, -0.385],
                  [0.02, 0.02, 0.365], collide=False)
        bind(leg.GetPrim(), preview_material(stage, f"/World/Looks/leg{i}", (0.3, 0.3, 0.32), metallic=0.5))

    # place target marker (render only, no collision)
    pt = SCENE["place_target"]
    marker = box(stage, "/World/place_target", [pt["p"][0], pt["p"][1], 0.0005],
                 [0.018, 0.018, 0.0005], collide=False)
    bind(marker.GetPrim(), preview_material(stage, "/World/Looks/target", pt["rgba"][:3], opacity=pt["rgba"][3]))

    # ---------------- cube (dynamic rigid body)
    cb = SCENE["cube"]
    for name, position in BLOCKS.items():
        cube = UsdGeom.Cube.Define(stage, "/World/" + name)
        cube.CreateSizeAttr(cb["size"])
        xa = UsdGeom.Xformable(cube)
        xa.AddTranslateOp().Set(Gf.Vec3d(*position))
        xa.AddOrientOp().Set(Gf.Quatf(*map(float, cb["start"]["q"])))
        prim = cube.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(cb["mass"])
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        prb.CreateSolverPositionIterationCountAttr(32)
        prb.CreateSolverVelocityIterationCountAttr(4)
        prb.CreateSleepThresholdAttr(0.0)
        pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        pc.CreateContactOffsetAttr(CONTACT_OFFSET)
        pc.CreateRestOffsetAttr(REST_OFFSET)
        bind(prim, physics_material(stage, "/World/PhysicsMaterials/cube", cb["friction"], cb["restitution"]),
             "physics")
        bind(prim, preview_material(stage, "/World/Looks/cube", cb["rgba"][:3], roughness=0.35))

    # ---------------- robot: URDF-imported USD (physx variant), referenced as-is
    robot_prim = stage.DefinePrim("/World/so101", "Xform")
    robot_prim.GetReferences().AddReference(str(ROBOT_USD))
    vs = robot_prim.GetVariantSets().GetVariantSet("Physics")
    if vs and "physx" in vs.GetVariantNames():
        vs.SetVariantSelection("physx")
    simulation_app.update()

    links = {p.GetName(): p for p in Usd.PrimRange(robot_prim) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints = {p.GetName(): p for p in Usd.PrimRange(robot_prim) if p.IsA(UsdPhysics.RevoluteJoint)}
    assert set(JOINTS) <= set(joints), f"imported joints {sorted(joints)}"

    # (a) disable the imported STL convex-hull colliders (they live inside instanceable prims):
    #     deactivate the instance that carries them; the visual instances stay untouched.
    to_off = set()
    for p in Usd.PrimRange(robot_prim, Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            inst = p
            while inst and not inst.IsInstance():
                inst = inst.GetParent()
            if inst:
                to_off.add(inst.GetPath())
    for path in to_off:
        stage.GetPrimAtPath(path).SetActive(False)
    n_off = len(to_off)
    print(f"{TAG} disabled {n_off} imported mesh-collider instances")

    # (b) jaw pads (boxes, friction 1.0) on gripper_link and on the moving jaw
    padmat = physics_material(stage, "/World/PhysicsMaterials/pad", 1.0)
    padlook = preview_material(stage, "/World/Looks/pad", (0.1, 0.45, 0.95), opacity=0.6)
    gl = links["gripper_link"].GetPath().pathString
    jl = links["moving_jaw_so101_v1_link"].GetPath().pathString
    gpos, gquat = gripper_joint_origin()
    R = quat_to_mat(gquat)
    # quaternion of R^T = conjugate
    qT = np.array([gquat[0], -gquat[1], -gquat[2], -gquat[3]])
    for name, (c, h) in PADS_FIXED.items():
        g = box(stage, f"{gl}/{name}", c, h, visible=args.show_colliders)
        bind(g.GetPrim(), padmat, "physics")
        bind(g.GetPrim(), padlook)
    for name, (c, h) in PADS_MOVING.items():
        cj = R.T @ (np.array(c) - gpos)
        g = box(stage, f"{jl}/{name}", cj, h, quat=qT, visible=args.show_colliders)
        bind(g.GetPrim(), padmat, "physics")
        bind(g.GetPrim(), padlook)

    # (c) articulation solver settings
    root = next(p for p in Usd.PrimRange(robot_prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
    pa.CreateSolverPositionIterationCountAttr(32)
    pa.CreateSolverVelocityIterationCountAttr(4)
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSleepThresholdAttr(0.0)

    # (d) joint drives (position control) + initial joint state = first keyframe
    q0 = traj(0.0)
    for i, jn in enumerate(JOINTS):
        jp = joints[jn]
        kp, kd, fmax, arm = JOINT_PARAMS[jn]
        d = UsdPhysics.DriveAPI.Apply(jp, "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(kp * math.pi / 180.0)      # Nm/deg
        d.CreateDampingAttr(kd * math.pi / 180.0)        # Nm s/deg
        d.CreateMaxForceAttr(fmax)
        d.CreateTargetPositionAttr(math.degrees(q0[i]))
        d.CreateTargetVelocityAttr(0.0)
        pj = PhysxSchema.PhysxJointAPI.Apply(jp)
        pj.CreateArmatureAttr(arm)
        pj.CreateJointFrictionAttr(0.0)
        pj.CreateMaxJointVelocityAttr(600.0)              # deg/s
        js = PhysxSchema.JointStateAPI.Apply(jp, "angular")
        js.CreatePositionAttr(math.degrees(q0[i]))
        js.CreateVelocityAttr(0.0)

    # ---------------- sim2real dressing (render side; static prop colliders far outside the reach)
    global DRESSING, GRIPPER_CAM
    if args.dressing == "sim2real":
        DRESSING = sim2real.Dressing(SCENE, ROOT, show_colliders=args.show_colliders, assets_root=args.props_root)
        DRESSING.build(stage)

    # ---------------- cameras (render side only); "real" = shared webcam viewpoint, always present
    look_at_camera(stage, "/World/cam_overview", (0.78, -0.62, 0.52), (0.13, 0.0, 0.10))
    look_at_camera(stage, "/World/cam_closeup", (0.56, 0.0, 0.24), (0.17, 0.0, 0.03), focal=18.0)
    sim2real.define_real_camera(stage, SCENE)
    gc = sim2real.gripper_cam_spec(SCENE)
    GRIPPER_CAM = sim2real.define_gripper_camera(stage, SCENE, links[gc["link"]].GetPath().pathString)
    simulation_app.update()
    if DRESSING is not None:
        warn = DRESSING.warning()
        if warn:
            print(warn)
        if DRESSING.props:
            worst = DRESSING.check_props(stage)
            ncol = sum(r["collider"] for r in DRESSING.props)
            print(f"{TAG} dressing sim2real: {len(DRESSING.props)} props ({ncol} static box colliders), "
                  f"bbox vs scene.yaml half_extents: worst {worst*1000:.2f} mm, HDRI {'on' if DRESSING.has_hdri else 'off'}")
    elif not DRESSING_FALLBACK:
        print(f"{TAG} dressing: bare scene (--dressing bare)")
    return stage, dt, root.GetPath().pathString


# ------------------------------------------------------------------------------------------------
def main() -> int:
    traj = Trajectory(TRAJ)
    total = traj.duration + args.settle
    stage, dt, art_root = build_stage(traj)
    settings = carb.settings.get_settings()
    settings.set("/rtx/post/tonemap/op", 4)            # ACES
    settings.set("/rtx/post/tonemap/filmIso", 200.0)
    settings.set("/rtx/directLighting/sampledLighting/enabled", True)

    SimulationManager.set_physics_sim_device("cpu")
    if SimulationManager.get_active_physics_engine() != "physx":
        SimulationManager.switch_physics_engine("physx")
    # PhysX -> Fabric (not -> USD layer): writing every body pose into USD each 2 ms step fires USD
    # change notices to every listening extension and made the loop slower than real time.
    # The RTX renderer reads poses from Fabric, so it still sees the simulated state.
    SimulationManager.enable_fabric(True)
    engine = SimulationManager.get_active_physics_engine()

    robot = Articulation(art_root.rsplit("/Geometry", 1)[0] if "/Geometry" in art_root else art_root)
    blocks = {name: RigidPrim("/World/" + name) for name in BLOCKS}
    cube = blocks.get("cube")
    app_utils.play()
    simulation_app.update()
    dt_actual = SimulationManager.get_physics_dt()
    dof_idx = robot.get_dof_indices(JOINTS).numpy().tolist()
    print(f"{TAG} engine={engine} dt={dt_actual*1000:.2f} ms dofs={robot.dof_names} -> idx {dof_idx}")
    print(f"{TAG} {'headless' if args.headless else 'windowed'}, trajectory {traj.duration:.1f} s + "
          f"{args.settle:.1f} s settle")

    # ---------------- render side: cameras -> RTX render products
    renderer = None
    if args.headless and not args.no_render:
        import omni.replicator.core as rep
        anns = {}
        rc = sim2real.real_cam_spec(SCENE)
        cams = [("overview", "/World/cam_overview", (args.width, args.height)),
                ("closeup", "/World/cam_closeup", (args.width, args.height)),
                ("real", sim2real.REAL_CAM, (rc["width"], rc["height"]))]
        if args.frames_cam == "gripper":      # an extra render product costs time: only when asked for
            gc = sim2real.gripper_cam_spec(SCENE)
            cams.append(("gripper", GRIPPER_CAM, (gc["width"], gc["height"])))
        for name, cam, res in cams:
            rp = rep.create.render_product(cam, res)
            a = rep.AnnotatorRegistry.get_annotator("rgb")
            a.attach([rp])
            anns[name] = a
        renderer = anns
        args.out.mkdir(parents=True, exist_ok=True)
        if args.frames > 0:
            fd = args.out / "frames"
            if fd.exists():
                shutil.rmtree(fd)
            fd.mkdir(parents=True)
        for _ in range(20):           # warm up RTX (shader compile, light accumulation)
            RenderingManager.render()
    elif not args.headless:
        from omni.kit.viewport.utility import get_active_viewport
        vp = get_active_viewport()
        if vp is not None:
            vp.camera_path = {"real": sim2real.REAL_CAM, "gripper": GRIPPER_CAM}.get(args.camera, f"/World/cam_{args.camera}")

    def capture(names_paths):
        for _ in range(3):            # a couple of frames so the annotator holds this state
            RenderingManager.render()
        for name, path in names_paths:
            img = renderer[name].get_data()
            if img is None or getattr(img, "size", 0) == 0:
                print(f"{TAG} WARN empty frame for {path}")
                continue
            write_png(path, np.ascontiguousarray(np.asarray(img)[..., :3]))

    def path_traced_still():
        """Switch RTX to the path tracer for one accumulated still of the CURRENT physics state (physics
        is paused meanwhile: render() never steps PhysX), then switch back to real-time RTX."""
        spp_frame = 16
        settings.set("/rtx/pathtracing/spp", spp_frame)
        settings.set("/rtx/pathtracing/totalSpp", args.pt_spp)
        settings.set("/rtx/pathtracing/maxBounces", 6)
        settings.set("/rtx/pathtracing/optixDenoiser/enabled", True)
        settings.set("/rtx/rendermode", "PathTracing")
        t0 = time.perf_counter()
        for _ in range(int(math.ceil(args.pt_spp / spp_frame)) + 30):
            RenderingManager.render()
        capture([("real", args.out / "real_cam_pt.png"), ("overview", args.out / "overview_pt.png")])
        print(f"{TAG} path-traced stills ({args.pt_spp} spp): {time.perf_counter() - t0:.1f} s")
        settings.set("/rtx/rendermode", "RaytracedLighting")
        for _ in range(10):
            RenderingManager.render()

    def reset():
        q0 = traj(0.0)
        robot.set_dof_positions(q0.reshape(1, -1), dof_indices=dof_idx)
        robot.set_dof_velocities(np.zeros((1, len(JOINTS))), dof_indices=dof_idx)
        robot.set_dof_position_targets(q0.reshape(1, -1), dof_indices=dof_idx)
        for name, block in blocks.items():
            block.set_world_poses(positions=[BLOCKS[name]],
                                 orientations=[SCENE["cube"]["start"]["q"]])
            block.set_velocities(linear_velocities=[[0, 0, 0]], angular_velocities=[[0, 0, 0]])

    def measure():
        q = robot.get_dof_positions(dof_indices=dof_idx).numpy()[0]
        if cube is not None:
            p, o = cube.get_world_poses()
            p, o = p.numpy()[0], o.numpy()[0]
        else:
            p, o = np.full(3, np.nan), np.full(4, np.nan)
        return q, p, o

    steps_total = int(round(total / dt_actual))
    log_every = max(1, int(round(0.01 / dt_actual)))
    first = True
    result = None
    npass = 0
    try:
        while True:
            reset()
            csv_fh = None
            if first:
                CSV_PATH.parent.mkdir(parents=True, exist_ok=True)
                tmp = CSV_PATH.with_name(CSV_PATH.name + ".partial")
                csv_fh = open(tmp, "w")
                csv_fh.write(CSV_HEADER + "\n")
            shots = list(SHOTS) if (renderer and first) else []
            still_t = args.still_t if (renderer and first) else None
            fperiod = 1.0 / args.frames if (renderer and first and args.frames > 0) else None
            next_f = 0.0
            wall0 = time.perf_counter()
            zmax = -1.0
            aborted = False
            vp_shot = False
            for n in range(steps_total + 1):
                t = n * dt_actual
                # ---- log (physics state at time t)
                if n % log_every == 0:
                    q, p, o = measure()
                    zmax = max(zmax, float(p[2])) if cube is not None else zmax
                    if csv_fh:
                        csv_fh.write(",".join(f"{v:.6f}" for v in (t, *q, *p, *o)) + "\n")
                # ---- render (headless: screenshots / frame sequence at chosen sim times)
                if renderer is not None:
                    todo = []
                    while shots and t + 1e-9 >= shots[0][0]:
                        _, nm = shots.pop(0)
                        todo += [("overview", args.out / f"{nm}_overview.png"),
                                 ("closeup", args.out / f"{nm}_closeup.png"),
                                 ("real", args.out / f"{nm}_real.png")]
                    if fperiod and t + 1e-9 >= next_f:
                        todo.append((args.frames_cam, args.out / "frames" / f"frame_{int(round(t*1000)):06d}.png"))
                        next_f += fperiod
                    if todo:
                        capture(todo)
                    if still_t is not None and t + 1e-9 >= still_t:
                        still_t = None
                        capture([("real", args.out / "real_cam.png"), ("overview", args.out / "overview.png"),
                                 ("closeup", args.out / "closeup.png")])
                        if args.pt_spp > 0:
                            path_traced_still()
                elif not args.headless:
                    # windowed: real time. Render ~60 Hz of wall clock; physics catches up to wall time.
                    if n % 8 == 0:
                        ahead = t - (time.perf_counter() - wall0)
                        if ahead > 0:
                            time.sleep(ahead)
                        RenderingManager.render()
                        if first and not vp_shot and t >= (2.3 if args.wall else 8.1):   # evidence that the window renders
                            vp_shot = True
                            try:
                                from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                                args.out.mkdir(parents=True, exist_ok=True)
                                capture_viewport_to_file(get_active_viewport(),
                                                         str(args.out / ("wall_impact.png" if args.wall else "windowed_viewport_03_carry.png")))
                            except Exception as e:  # noqa: BLE001
                                print(f"{TAG} viewport capture failed: {e}")
                        if not simulation_app.is_running():
                            aborted = True
                            break
                if n == steps_total:
                    break
                # ---- physics: command targets for the next step, take one PhysX step
                robot.set_dof_position_targets(traj(t + dt_actual).reshape(1, -1), dof_indices=dof_idx)
                SimulationManager.step(update_fabric=True)
            if first:
                csv_fh.close()
                if not aborted:
                    tmp.replace(CSV_PATH)
                    q, p, o = measure()
                    if args.wall:
                        moved = [n for n, block in blocks.items() if np.linalg.norm(
                            block.get_world_poses()[0].numpy()[0] - BLOCKS[n]) > SCENE["cube"]["size"] / 2]
                        result = {"blocks_displaced": moved, "success": bool(moved)}
                    else:
                        result = report(p, o, zmax, engine, dt_actual)
                    (args.out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
                    print(f"{TAG} placement: {json.dumps(result)}")
                    print(f"{TAG} csv: {CSV_PATH}  (wall {time.perf_counter() - wall0:.1f} s)")
                first = False
            else:
                if not aborted and not args.wall:
                    q, p, o = measure()
                    err = float(np.hypot(p[0] - SCENE["place_target"]["p"][0], p[1] - SCENE["place_target"]["p"][1]))
                    print(f"{TAG} pass {npass + 1}: cube xy error {err*1000:.2f} mm")
            npass += 1
            if aborted or not args.loop or args.headless or (args.passes and npass >= args.passes):
                break
    except KeyboardInterrupt:
        print(f"{TAG} interrupted")
    finally:
        try:
            app_utils.stop()
        except Exception:  # noqa: BLE001
            pass

    if renderer is not None and args.frames > 0 and shutil.which("ffmpeg"):
        mp4 = args.out / ("so101_wall.mp4" if args.wall else "so101_pick.mp4")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.frames),
                        "-pattern_type", "glob", "-i", str(args.out / "frames" / "frame_*.png"),
                        "-pix_fmt", "yuv420p", "-vf", "scale=960:-2", str(mp4)], check=False)
        if mp4.exists():
            print(f"{TAG} video: {mp4}")
    return 0 if (result is None or result["success"]) else 1


def report(p, o, zmax, engine, dt):
    tgt = np.array(SCENE["place_target"]["p"])
    start = np.array(SCENE["cube"]["start"]["p"])
    if args.no_cube:
        return {"engine": engine, "no_cube": True, "success": True}
    w, x, y, z = (float(v) for v in o)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    yaw90 = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    tilt = math.degrees(math.acos(min(1.0, abs(1 - 2 * (x * x + y * y)))))
    err = float(np.linalg.norm(p[:2] - tgt[:2]))
    ver = (Path(os.environ.get("ISAAC_PATH", "")) / "VERSION")
    return {
        "engine": f"Isaac Sim {ver.read_text().split('+')[0].strip() if ver.exists() else '?'} / {engine}",
        "timestep_s": dt,
        "cube_final_p": [round(float(v), 5) for v in p],
        "cube_final_q": [round(float(v), 5) for v in o],
        "target_p": tgt.tolist(), "start_p": start.tolist(),
        "err_xy_m": round(err, 5),
        "dz_m": round(float(p[2] - tgt[2]), 5),
        "moved_m": round(float(np.linalg.norm(p[:2] - start[:2])), 5),
        "max_lift_z_m": round(zmax, 5),
        "yaw_mod90_deg": round(math.degrees(yaw90), 3),
        "tilt_deg": round(tilt, 3),
        "tolerance_m": SCENE["place_target"]["tolerance"],
        "success": bool(err <= SCENE["place_target"]["tolerance"] and zmax > tgt[2] + 0.02),
        "csv": str(CSV_PATH),
    }


if __name__ == "__main__":
    rc = 1
    try:
        if os.environ.get("PROFILE"):
            import cProfile
            import pstats
            prof = cProfile.Profile()
            rc = prof.runcall(main)
            pstats.Stats(prof).sort_stats("tottime").print_stats(20)
        else:
            rc = main()
    except Exception:  # noqa: BLE001
        import traceback
        traceback.print_exc()
    simulation_app.close(exit_code=rc)
    sys.exit(rc)
