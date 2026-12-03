"""Sim2real dressing for demo 05 (common/SPEC.md, section "Dressing (sim2real)").

Imported by run.py AFTER SimulationApp exists (it imports pxr). Everything here is render-side
except the optional static box colliders of props marked `collision: static_box`: Isaac owns both
engines, so the props may exist in PhysX too. They sit outside the arm's swept workspace (keep-out
check: `just props-layout`), so no contact can ever happen and run.csv stays bit-identical.

What `build()` adds to the stage (all optional, each item skipped when its file is missing):
  * HDRI dome light (image-based lighting) + one directional key light   -> replaces the bare lights
  * a larger oak-veneer desk top (OmniPBR, world-space UVs in metres)    -> hides the physics table box
  * painted-wood look for the cube (OmniPBR_ClearCoat, cubic UVs)        -> look only, same rigid body
  * 8 props referenced from assets/props/<id>/model.usd (converted from model.glb by
    scripts/convert_props.py), posed from scene.yaml, + static box colliders where requested
  * green tape around the place target instead of the translucent debug marker
The "real" camera (`real_cam_spec` / `define_real_camera`) needs no assets and is always available.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

TAG = "[05-isaac]"
REAL_CAM = "/World/real_cam"
GRIPPER_CAM_NAME = "gripper_cam"  # child of the gripper link prim (see define_gripper_camera)
HAPERTURE_MM = 20.955          # USD camera horizontal aperture; focal length is derived from the HFOV
# Light calibration (RTX units per scene.yaml unit) at the fixed exposure run.py sets (ACES, film ISO
# 200 -- a webcam whose auto exposure has settled). Tuned by eye on real_cam.png / real_cam_pt.png so
# the HDRI workshop background is exposed like a photo and the key light gives visible but soft
# contact shadows: hdri.intensity 1.0 -> dome 800, key_light 2000 lux -> distant-light 2000.
DOME_SCALE = 800.0
KEY_SCALE = 1.0


def srgb_to_linear(rgb):
    return [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]


# ------------------------------------------------------------------------------------------------
# camera "real" (shared webcam viewpoint)
def real_cam_spec(scene: dict) -> dict:
    cam = scene.get("dressing", {}).get("camera", {})
    w, h = cam.get("resolution", [1280, 720])
    hfov = math.radians(cam.get("hfov_deg", 70.0))
    focal = (HAPERTURE_MM / 2.0) / math.tan(hfov / 2.0)
    return {"width": int(w), "height": int(h), "focal_mm": focal, "haperture_mm": HAPERTURE_MM,
            "vaperture_mm": HAPERTURE_MM * h / w, "fx_px": (w / 2.0) / math.tan(hfov / 2.0),
            "position": cam.get("position", [1.05, -0.38, 0.55]),
            "look_at": cam.get("look_at", [0.1, 0.0, 0.06]),
            "near": cam.get("near", 0.05), "far": cam.get("far", 20.0)}


def define_real_camera(stage, scene: dict) -> str:
    """Pinhole camera "real_cam": 1280x720, HFOV 70 deg (fx = fy = 914 px), look-at with +Z up."""
    s = real_cam_spec(scene)
    cam = UsdGeom.Camera.Define(stage, REAL_CAM)
    cam.CreateFocalLengthAttr(s["focal_mm"])
    cam.CreateHorizontalApertureAttr(s["haperture_mm"])
    cam.CreateVerticalApertureAttr(s["vaperture_mm"])
    cam.CreateClippingRangeAttr(Gf.Vec2f(s["near"], s["far"]))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*s["position"]), Gf.Vec3d(*s["look_at"]), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(cam).AddTransformOp().Set(view.GetInverse())
    return REAL_CAM


# camera "gripper" (rides on a URDF link)
def gripper_cam_spec(scene: dict) -> dict:
    cam = scene.get("dressing", {}).get("gripper_camera", {})
    w, h = cam.get("resolution", [640, 480])
    hfov = math.radians(cam.get("hfov_deg", 86.0))
    return {"link": cam.get("link", "gripper_link"), "width": int(w), "height": int(h),
            "focal_mm": (HAPERTURE_MM / 2.0) / math.tan(hfov / 2.0), "haperture_mm": HAPERTURE_MM,
            "vaperture_mm": HAPERTURE_MM * h / w,
            "position": cam.get("position", [-0.008, 0.055, 0.0]),
            "forward": cam.get("forward", [0.0, -0.35, -1.0]), "up": cam.get("up", [0.0, 1.0, 0.0]),
            "near": cam.get("near", 0.01), "far": cam.get("far", 20.0)}


def define_gripper_camera(stage, scene: dict, link_path: str) -> str:
    """Pinhole camera "gripper" as a child of the link prim (= URDF link frame), so it moves with the
    rigid body. A USD camera looks along its -Z with +Y up."""
    s = gripper_cam_spec(scene)
    path = f"{link_path}/{GRIPPER_CAM_NAME}"
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(s["focal_mm"])
    cam.CreateHorizontalApertureAttr(s["haperture_mm"])
    cam.CreateVerticalApertureAttr(s["vaperture_mm"])
    cam.CreateClippingRangeAttr(Gf.Vec2f(s["near"], s["far"]))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    f = np.array(s["forward"], float)
    f /= np.linalg.norm(f)
    u = np.array(s["up"], float)
    u -= f * (u @ f)
    u /= np.linalg.norm(u)
    x = np.cross(f, u)                      # camera +X (image right) = forward x up
    m = Gf.Matrix4d(*x, 0.0, *u, 0.0, *(-f), 0.0, *s["position"], 1.0)   # rows: X, Y, Z, translation
    UsdGeom.Xformable(cam).AddTransformOp().Set(m)
    return path


# ------------------------------------------------------------------------------------------------
# materials
def omni_pbr(stage, path, mdl="OmniPBR.mdl", **inputs):
    """An MDL material (OmniPBR family from Kit's core MDL library). Values: float, bool, tuple
    (float2 or color3), or Path (texture asset; *normal* maps are tagged raw, colour maps sRGB)."""
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset(Sdf.AssetPath(mdl), "mdl")
    sh.SetSourceAssetSubIdentifier(Path(mdl).stem, "mdl")
    for k, v in inputs.items():
        if isinstance(v, Path):
            inp = sh.CreateInput(k, Sdf.ValueTypeNames.Asset)
            inp.Set(Sdf.AssetPath(str(v)))
            raw = "normal" in k or "roughness" in k or "ORM" in k
            inp.GetAttr().SetColorSpace("raw" if raw else "sRGB")
        elif isinstance(v, bool):
            sh.CreateInput(k, Sdf.ValueTypeNames.Bool).Set(v)
        elif isinstance(v, (tuple, list)) and len(v) == 3:
            sh.CreateInput(k, Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*v))
        elif isinstance(v, (tuple, list)) and len(v) == 2:
            sh.CreateInput(k, Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*v))
        else:
            sh.CreateInput(k, Sdf.ValueTypeNames.Float).Set(float(v))
    for out in (mat.CreateSurfaceOutput("mdl"), mat.CreateVolumeOutput("mdl"), mat.CreateDisplacementOutput("mdl")):
        out.ConnectToSource(sh.ConnectableAPI(), "out")
    return mat


def bind_look(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)


def visual_box(stage, path, center, half):
    xf = UsdGeom.Xform.Define(stage, path)
    UsdGeom.Xformable(xf).AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    cube = UsdGeom.Cube.Define(stage, path + "/geom")
    cube.CreateSizeAttr(1.0)
    UsdGeom.Xformable(cube).AddScaleOp().Set(Gf.Vec3f(*[2 * float(h) for h in half]))
    return cube


# ------------------------------------------------------------------------------------------------
class Dressing:
    """Builds the sim2real dressing and remembers what was skipped (one warning line at the end)."""

    def __init__(self, scene: dict, root: Path, show_colliders: bool = False, assets_root: str | None = None):
        self.scene = scene
        self.d = scene.get("dressing") or {}
        self.root = Path(assets_root or self.d.get("assets_root", "assets/props"))
        self.root_rel = str(self.root)
        self.root = self.root if self.root.is_absolute() else root / self.root
        self.show_colliders = show_colliders
        self.missing: list[str] = []
        self.props: list[dict] = []     # placed props, with the measured bbox check
        self.has_hdri = False

    def file(self, rel: str) -> Path | None:
        p = self.root / rel
        if p.exists():
            return p
        self.missing.append(rel)
        return None

    def warning(self) -> str | None:
        if not self.root.is_dir():
            return f"dressing: {self.root_rel} missing (run 'just props'); using the bare scene"
        if self.missing:
            more = f" (+{len(self.missing) - 3} more)" if len(self.missing) > 3 else ""
            return (f"dressing: {len(self.missing)} asset file(s) missing: {', '.join(self.missing[:3])}{more} "
                    f"(run 'just props' and 'just isaac props-usd'); drawing the rest")
        return None

    # ---------------------------------------------------------------------------------------------
    def build(self, stage) -> None:
        if not self.d:
            self.missing.append("scene.yaml dressing section")
            return
        if not self.root.is_dir():
            return
        self.lights(stage)
        self.desk(stage)
        self.cube_look(stage)
        self.target_tape(stage)
        self.place_props(stage)

    # ---------------- HDRI dome + key light. A missing HDRI keeps the bare lights (fallback rule).
    def lights(self, stage) -> None:
        h = self.d.get("hdri", {})
        hdr = self.file(h.get("file", "hdri/missing.hdr"))
        if hdr is None:
            return
        self.has_hdri = True
        stage.RemovePrim("/World/Lights")
        dome = UsdLux.DomeLight.Define(stage, "/World/Lights/HDRI")
        dome.CreateTextureFileAttr(Sdf.AssetPath(str(hdr)))
        dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        # scene.yaml intensity is a linear multiplier on the HDR radiance; DOME_SCALE maps it to RTX
        # dome-light units at this demo's fixed exposure (ISO 200, ACES), see KEY_SCALE.
        dome.CreateIntensityAttr(float(h.get("intensity", 1.0)) * DOME_SCALE)
        dome.CreateExposureAttr(0.0)
        UsdGeom.Xformable(dome).AddRotateZOp().Set(float(h.get("yaw_deg", 0.0)))
        if not h.get("show_background", True):
            dome.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
        k = self.d.get("key_light", {})
        key = UsdLux.DistantLight.Define(stage, "/World/Lights/Key")
        key.CreateIntensityAttr(float(k.get("illuminance_lux", 2000)) * KEY_SCALE)
        key.CreateColorAttr(Gf.Vec3f(*srgb_to_linear(k.get("color_srgb", [1, 1, 1]))))
        key.CreateAngleAttr(2.0)     # soft but visible contact shadows (ceiling lamp, not the sun)
        dvec = Gf.Vec3d(*k.get("direction", [-0.4, 0.3, -1.0])).GetNormalized()
        # a UsdLux distant light shines along its local -Z: rotate -Z onto `direction`
        rot = Gf.Rotation(Gf.Vec3d(0, 0, -1), dvec)
        UsdGeom.Xformable(key).AddOrientOp().Set(Gf.Quatf(rot.GetQuat()))

    # ---------------- desk top (visual) instead of the bare physics table box
    def desk(self, stage) -> None:
        tv = self.d.get("table_visual", {})
        if not tv:
            return
        tex = tv.get("texture", {})
        tdir = f"{tex.get('dir', 'textures/missing')}/{tex.get('id', 'missing')}"
        diff, nor, rough = (self.file(f"{tdir}_{s}_1k.jpg") for s in ("diff", "nor_gl", "rough"))
        cx, cy = tv["center_xy"]
        sx, sy = tv["size_xy"]
        th, height = tv["thickness"], tv.get("height", 0.75)
        inputs = dict(diffuse_color_constant=tuple(srgb_to_linear(tv["base_color_srgb"])),
                      reflection_roughness_constant=float(tv["roughness"]), metallic_constant=0.0,
                      project_uvw=True, world_or_object=True,
                      texture_scale=(tex.get("tile_size_m", 1.83),) * 2)
        if diff:
            inputs["diffuse_texture"] = diff
        if nor:
            inputs.update(normalmap_texture=nor, bump_factor=1.0)
        if rough:
            inputs.update(reflectionroughness_texture=rough, reflection_roughness_texture_influence=1.0)
        oak = omni_pbr(stage, "/World/Looks/desk_oak", **inputs)
        top = visual_box(stage, "/World/Desk/top", [cx, cy, -th / 2], [sx / 2, sy / 2, th / 2])
        bind_look(top.GetPrim(), oak)
        steel = omni_pbr(stage, "/World/Looks/desk_steel", diffuse_color_constant=(0.05, 0.05, 0.055),
                         reflection_roughness_constant=0.35, metallic_constant=1.0)
        lh = (height - th) / 2
        for i, (ux, uy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
            leg = visual_box(stage, f"/World/Desk/leg{i}", [cx + ux * (sx / 2 - 0.05), cy + uy * (sy / 2 - 0.05),
                                                            -th - lh], [0.02, 0.02, lh])
            bind_look(leg.GetPrim(), steel)
        # the bare scene's grey floor slab would cut across the HDRI's own (much larger) workshop floor
        if self.has_hdri and stage.GetPrimAtPath("/World/floor"):
            UsdGeom.Imageable(stage.GetPrimAtPath("/World/floor")).MakeInvisible()
        # hide the bare scene's table look and legs; the physics table collider is untouched
        tgeom = stage.GetPrimAtPath("/World/table/geom")
        if tgeom:
            UsdGeom.Imageable(tgeom).CreatePurposeAttr(UsdGeom.Tokens.guide)
        for i in range(4):
            p = stage.GetPrimAtPath(f"/World/table_leg{i}")
            if p:
                UsdGeom.Imageable(p).MakeInvisible()

    # ---------------- painted wooden cube (look only)
    def cube_look(self, stage) -> None:
        cm = self.d.get("cube_material", {})
        prim = stage.GetPrimAtPath("/World/cube")
        if not cm or not prim:
            return
        tex = cm.get("texture", {})
        tdir = f"{tex.get('dir', 'textures/missing')}/{tex.get('id', 'missing')}"
        use = tex.get("use", ["nor_gl", "rough"])
        nor = self.file(f"{tdir}_nor_gl_1k.jpg") if "nor_gl" in use else None
        rough = self.file(f"{tdir}_rough_1k.jpg") if "rough" in use else None
        size = float(self.scene["cube"]["size"])
        inputs = dict(diffuse_color_constant=tuple(srgb_to_linear(cm["base_color_srgb"])),
                      reflection_roughness_constant=float(cm["roughness"]),
                      metallic_constant=float(cm.get("metallic", 0.0)),
                      # object-space cubic projection: one texture tile per 3 cm face
                      project_uvw=True, world_or_object=False, texture_scale=(size, size))
        if nor:
            inputs.update(normalmap_texture=nor, bump_factor=float(tex.get("normal_strength", 0.5)))
        if rough:
            inputs.update(reflectionroughness_texture=rough, reflection_roughness_texture_influence=0.5)
        cc = float(cm.get("clearcoat", 0.0))
        if cc > 0:
            inputs.update(enable_clearcoat=True, clearcoat_weight=cc, clearcoat_reflection_roughness=0.25)
        mat = omni_pbr(stage, "/World/Looks/cube_painted_wood", mdl="OmniPBR_ClearCoat.mdl", **inputs)
        # weaker binding than the per-purpose "physics" material already on the cube; replaces the look
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)

    # ---------------- place target: green floor-marking tape instead of the translucent debug square
    def target_tape(self, stage) -> None:
        pt = self.scene["place_target"]
        marker = stage.GetPrimAtPath("/World/place_target")
        if marker:
            UsdGeom.Imageable(marker).MakeInvisible()
        tape = omni_pbr(stage, "/World/Looks/tape_green", diffuse_color_constant=tuple(srgb_to_linear([0.12, 0.55, 0.22])),
                        reflection_roughness_constant=0.6)
        x, y = pt["p"][0], pt["p"][1]
        a, w, t = 0.026, 0.006, 0.0002      # outline half-size, tape width, tape thickness [m]
        for i, (c, h) in enumerate([([x + a, y, t / 2], [w / 2, a + w / 2, t / 2]),
                                    ([x - a, y, t / 2], [w / 2, a + w / 2, t / 2]),
                                    ([x, y + a, t / 2], [a - w / 2, w / 2, t / 2]),
                                    ([x, y - a, t / 2], [a - w / 2, w / 2, t / 2])]):
            bind_look(visual_box(stage, f"/World/TargetTape/strip{i}", c, h).GetPrim(), tape)

    # ---------------- props
    def place_props(self, stage) -> None:
        for pr in self.d.get("props", []):
            usd_rel = str(Path(pr["asset"]).with_suffix(".usd"))
            usd = self.root / usd_rel
            if not usd.exists():
                self.missing.append(usd_rel)
                continue
            layer = Usd.Stage.Open(str(usd), Usd.Stage.LoadNone)
            mpu = UsdGeom.GetStageMetersPerUnit(layer)
            up = UsdGeom.GetStageUpAxis(layer)
            base = f"/World/Props/{pr['name']}"
            xf = UsdGeom.Xform.Define(stage, base)
            xa = UsdGeom.Xformable(xf)
            xa.AddTranslateOp().Set(Gf.Vec3d(*map(float, pr["p"])))
            xa.AddOrientOp().Set(Gf.Quatf(*map(float, pr["q"])))
            # world = p + R(q) * scale * Rx(+90 deg) * v_gltf  (SPEC order); mpu converts the layer unit
            vis = UsdGeom.Xform.Define(stage, base + "/visual")
            va = UsdGeom.Xformable(vis)
            va.AddScaleOp().Set(Gf.Vec3f(float(pr.get("scale", 1.0)) * mpu))
            if up == UsdGeom.Tokens.y:
                va.AddRotateXOp().Set(90.0)
            # reference on a CHILD prim: the converted layer's root carries its own xform ops (Poly Haven
            # recentring); a reference on /visual itself would be overridden by our xformOpOrder
            stage.DefinePrim(base + "/visual/asset", "Xform").GetReferences().AddReference(str(usd))
            rec = {"name": pr["name"], "collider": False}
            if pr.get("collision") == "static_box":
                he = [float(v) for v in pr["half_extents"]]
                cxf = UsdGeom.Xform.Define(stage, base + "/collider")
                UsdGeom.Xformable(cxf).AddTranslateOp().Set(Gf.Vec3d(0, 0, he[2]))
                cube = UsdGeom.Cube.Define(stage, base + "/collider/box")
                cube.CreateSizeAttr(1.0)
                UsdGeom.Xformable(cube).AddScaleOp().Set(Gf.Vec3f(*[2 * h for h in he]))
                UsdPhysics.CollisionAPI.Apply(cube.GetPrim())         # static: no RigidBodyAPI
                PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim()).CreateContactOffsetAttr(0.002)
                if not self.show_colliders:
                    cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
                rec["collider"] = True
            rec["prim"] = base
            rec["half_extents"] = pr["half_extents"]
            self.props.append(rec)

    def check_props(self, stage) -> float:
        """Measured bounding box of every placed visual vs the scene.yaml half_extents (prop frame).
        Returns the worst deviation in metres (should be ~0: proves units, axes and origin)."""
        worst = 0.0
        for rec in self.props:
            # exact: every mesh point mapped into the prop frame (BBoxCache bounds of a yawed hierarchy
            # are loose aligned boxes, which would hide or fake errors)
            base = stage.GetPrimAtPath(rec["prim"])
            to_prop = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
            lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
            for m in Usd.PrimRange(stage.GetPrimAtPath(rec["prim"] + "/visual"), Usd.TraverseInstanceProxies()):
                if not m.IsA(UsdGeom.Mesh):
                    continue
                pts = np.asarray(UsdGeom.Mesh(m).GetPointsAttr().Get(), dtype=float)
                if pts.size == 0:
                    continue
                M = np.array(UsdGeom.Xformable(m).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * to_prop)
                q = pts @ M[:3, :3] + M[3, :3]          # USD matrices are row-vector convention
                lo, hi = np.minimum(lo, q.min(0)), np.maximum(hi, q.max(0))
            he = np.array(rec["half_extents"], dtype=float)
            want_min, want_max = np.array([-he[0], -he[1], 0.0]), np.array([he[0], he[1], 2 * he[2]])
            dev = float(max(np.abs(lo - want_min).max(), np.abs(hi - want_max).max()))
            rec["bbox_dev_m"] = dev
            worst = max(worst, dev)
        return worst
