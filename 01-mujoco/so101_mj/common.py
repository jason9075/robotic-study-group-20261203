"""Shared helpers for demo 01: paths, contract files, model building, trajectory interpolation."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import yaml

DEMO = Path(__file__).resolve().parent.parent  # 01-mujoco/
ROOT = DEMO.parent
MODEL_XML = DEMO / "model/so101.xml"
SCENE_YAML = ROOT / "common/scene.yaml"
TRAJ_YAML = ROOT / "common/trajectory.yaml"
OUT_DIR = ROOT / "out/01-mujoco"

# SPEC joint order (= CSV column order = actuator order in so101.xml)
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
# URDF link names, i.e. the keys of link-pose-v1 "links"
LINKS = ["base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link",
         "gripper_link", "gripper_frame_link", "moving_jaw_so101_v1_link"]


def load_yaml(path: Path) -> dict:
    with open(path) as fh:
        return yaml.safe_load(fh)


def look_at(target: np.ndarray, azimuth_deg: float, elevation_deg: float, dist: float):
    """Camera pos + xyaxes looking at `target` from azimuth/elevation (deg) at `dist` (m)."""
    az, el = np.radians(azimuth_deg), np.radians(elevation_deg)
    back = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    pos = target + dist * back
    fwd = -back
    x = np.cross(fwd, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(x, fwd)
    return pos.tolist(), [*x, *y]


def build_spec(scene: dict, with_cube: bool = True) -> mujoco.MjSpec:
    """so101.xml + table + cube (+ target marker, lights, cameras) from scene.yaml."""
    spec = mujoco.MjSpec.from_file(str(MODEL_XML))
    spec.modelname = "so101_pick_place"
    ph = scene["physics"]
    spec.option.timestep = ph["timestep"]
    spec.option.gravity = ph["gravity"]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    # elliptic cones + impratio give stiff, non-slipping frictional grasps
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0

    # visual niceties (renderer side only)
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    spec.visual.quality.shadowsize = 4096
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.diffuse = [0.5, 0.5, 0.5]

    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.82, 0.80, 0.76], rgb2=[0.74, 0.72, 0.68], width=512, height=512)
    spec.add_material(name="table", textures=["", "grid"], texrepeat=[8, 8], reflectance=0.0)
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.55, 0.65, 0.8], rgb2=[0.15, 0.17, 0.2], width=256, height=256)

    wb = spec.worldbody
    wb.add_light(name="key", pos=[0.4, -0.4, 1.2], dir=[-0.3, 0.3, -1.0], castshadow=True,
                 diffuse=[0.7, 0.7, 0.7])
    wb.add_light(name="fill", pos=[-0.4, 0.5, 1.0], dir=[0.3, -0.4, -1.0], castshadow=False,
                 diffuse=[0.3, 0.3, 0.3])

    t = scene["table"]
    hx, hy = t["size_xy"][0] / 2, t["size_xy"][1] / 2
    th = t["thickness"] / 2
    wb.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, th],
                pos=[t["center_xy"][0], t["center_xy"][1], t["top_z"] - th], material="table",
                friction=[t["friction"], 0.005, 0.0001])

    c = scene["cube"]
    for name, position in (scene.get("blocks", {c["name"]: c["start"]["p"]}) if with_cube else {}).items():
        cb = wb.add_body(name=name, pos=position, quat=c["start"]["q"])
        cb.add_freejoint(name=name)
        s = c["size"] / 2
        cb.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[s, s, s], mass=c["mass"],
                    rgba=c["rgba"], friction=[c["friction"], 0.02, 0.001], condim=4,
                    # restitution 0: critically damped contact (dampratio 1)
                    solref=[0.004, 1.0])

    pt = scene["place_target"]
    wb.add_geom(name="place_target", type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[c["size"] / 2 + 0.003, c["size"] / 2 + 0.003, 0.0005],
                pos=[pt["p"][0], pt["p"][1], 0.0005], quat=pt["q"], rgba=pt["rgba"],
                contype=0, conaffinity=0, group=1)

    # cameras used for offscreen screenshots (also selectable in the viewer with [ / ])
    for name, target, az, el, dist in (("overview", [0.14, 0.0, 0.09], 28, 24, 0.52),
                                       ("closeup", [0.21, 0.0, 0.04], 15, 24, 0.42),
                                       ("side", [0.17, 0.0, 0.08], -90, 8, 0.60),
                                       ("top", [0.17, 0.0, 0.0], -90, 89, 0.70)):
        pos, xyaxes = look_at(np.array(target), az, el, dist)
        wb.add_camera(name=name, pos=pos, xyaxes=xyaxes)
    return spec


def build_model(scene: dict | None = None, with_cube: bool = True) -> tuple[mujoco.MjModel, dict]:
    scene = scene or load_yaml(SCENE_YAML)
    return build_spec(scene, with_cube).compile(), scene


@dataclass
class Trajectory:
    t: np.ndarray        # (K,)
    q: np.ndarray        # (K, 6) in JOINTS order
    labels: list[str]

    @classmethod
    def load(cls, path: Path = TRAJ_YAML) -> "Trajectory":
        doc = load_yaml(path)
        ts, qs, labels = [], [], []
        for kf in doc["keyframes"]:
            ts.append(float(kf["t"]))
            qs.append([float(kf["q"][j]) for j in JOINTS])
            labels.append(kf.get("label", ""))
        t = np.array(ts)
        assert np.all(np.diff(t) > 0), "keyframe times must be strictly increasing"
        return cls(t, np.array(qs), labels)

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def __call__(self, time: float) -> np.ndarray:
        """Linear interpolation per SPEC; clamps outside [t0, tN]."""
        return np.array([np.interp(time, self.t, self.q[:, i]) for i in range(len(JOINTS))])
