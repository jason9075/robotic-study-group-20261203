"""sim2real dressing for the ArmStage level. Runs INSIDE Unreal Editor (headless), called by
tools/ue_import_assets.py after the bare level is built. Input: SimArm/Robot/dressing_plan.json from
tools/prep_dressing.py (absolute paths of the asset files that exist + what is missing).

What it adds (every actor tagged "dressing"; the bare actors it replaces get the tag "bare"):
  - props: the YCB / Poly Haven glbs imported with Interchange glTF -> /Game/Dressing/Props/<id>/,
    placed from common/scene.yaml with SimArm::ToUnreal. Purely visual: no collision, and Gazebo
    never knows them (asset correspondence, "deliberately ignore": nothing the arm can reach).
  - a PBR oak desk (world-metre UVs) + legs instead of the bare table box and template floor (a plain
    floor only without HDRI: the HDRI's own floor, shot ~1.5 m up, reads right from the 1.3 m webcam)
  - the HDRI as a specified-cubemap sky light (image-based lighting) + an unlit backdrop sphere,
    one directional key light, a manual-exposure post-process volume, instead of the template sky
  - green masking tape: a square outline around the place target (same size/colour rule as 02 Bevy)
    instead of the solid translucent debug square (that one gets the tag "bare")
  - M_PaintedCube (red paint over fine wood grain, clear coat); the renderer cube carries the tag
    "dressmat:<path>" and ArmRenderBridge swaps it in at runtime when -Dressing=sim2real
At runtime ArmRenderBridge removes one set or the other (-Dressing=sim2real|bare).

Glb axes: Interchange imports glTF g as UE = 100 * (g.x, g.z, g.y); the SPEC world frame is
w = (g.x, -g.z, g.y), and ToUnreal(w) = 100 * (w.x, -w.y, w.z) = 100 * (g.x, g.z, g.y). So an
imported prop's local space IS ToUnreal(prop frame), and the actor transform is ToUnreal(p, q) with
the yaml scale. The bounds check below catches any other importer convention.
"""

import json
import math
import os
from pathlib import Path

import unreal as ue

DRESS_FOLDER = "/Game/Dressing"
PROPS_FOLDER = f"{DRESS_FOLDER}/Props"
TEX_FOLDER = f"{DRESS_FOLDER}/Textures"
MAT_FOLDER = f"{DRESS_FOLDER}/Materials"
CUBE_MESH = "/Engine/BasicShapes/Cube.Cube"
SPHERE_MESH = "/Engine/BasicShapes/Sphere.Sphere"  # radius 50 cm
PROP_BOUNDS_TOL_CM = 0.3

asset_lib = ue.EditorAssetLibrary
asset_tools = ue.AssetToolsHelpers.get_asset_tools()
MEL = ue.MaterialEditingLibrary


def log(msg):
    ue.log(f"[simarm-dressing] {msg}")


def srgb_to_linear(c):
    return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c]


def to_ue_quat(q):
    """scene.yaml [w, x, y, z] (right-handed) -> UE quaternion (w, -x, y, -z), as SimArm::ToUnreal."""
    w, x, y, z = q
    return ue.Quat(-x, y, -z, w)


def import_file(path, dest):
    task = ue.AssetImportTask()
    task.set_editor_property("filename", str(path))
    task.set_editor_property("destination_path", dest)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    try:
        task.set_editor_property("async_", False)
    except Exception:
        pass
    asset_tools.import_asset_tasks([task])
    return [asset_lib.load_asset(a) for a in asset_lib.list_assets(dest, recursive=True, include_folder=False)]


# ---------------------------------------------------------------- textures + materials
def import_texture(path, dest, kind):
    """kind: color (sRGB) | normal (DirectX normal map) | mask (linear grey, e.g. roughness)."""
    if not path:
        return None
    stem = Path(path).stem  # several maps share one folder: pick the one just imported by name
    textures = [a for a in import_file(path, dest) if isinstance(a, ue.Texture2D) and a.get_name() == stem]
    if not textures:
        return None
    tex = textures[0]
    if kind == "normal":
        tex.set_editor_property("compression_settings", ue.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
        tex.set_editor_property("flip_green_channel", False)  # nor_dx is already DirectX (Unreal) convention
    elif kind == "mask":
        tex.set_editor_property("compression_settings", ue.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
    else:
        tex.set_editor_property("compression_settings", ue.TextureCompressionSettings.TC_DEFAULT)
        tex.set_editor_property("srgb", True)
    asset_lib.save_loaded_asset(tex)
    return tex


def _expr(mat, cls, x, y, **props):
    e = MEL.create_material_expression(mat, cls, x, y)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def _const(mat, value, x, y):
    return _expr(mat, ue.MaterialExpressionConstant, x, y, r=float(value))


def make_pbr_material(name, *, base_color_lin, roughness, metallic=0.0, diff=None, normal=None, rough=None,
                      normal_strength=1.0, rough_weight=1.0, world_uv_tile_cm=None, clearcoat=0.0,
                      clearcoat_roughness=0.1):
    """A small PBR material. Textures that are None fall back to the plain numbers (SPEC fallback).
    world_uv_tile_cm: UV = world XY / tile (one texture tile per tile_cm), else the mesh's UV0."""
    mat = asset_tools.create_asset(name, MAT_FOLDER, ue.Material, ue.MaterialFactoryNew())
    mat.set_editor_property("shading_model",
                            ue.MaterialShadingModel.MSM_CLEAR_COAT if clearcoat > 0 else ue.MaterialShadingModel.MSM_DEFAULT_LIT)
    # Everything goes through MakeMaterialAttributes: its ClearCoat pins are reachable from Python,
    # the material's own clear-coat inputs (MP_CustomData0/1) are hidden from the scripting API.
    mat.set_editor_property("use_material_attributes", True)
    attrs = _expr(mat, ue.MaterialExpressionMakeMaterialAttributes, 0, 0)
    MEL.connect_material_property(attrs, "", ue.MaterialProperty.MP_MATERIAL_ATTRIBUTES)

    def out(expr, pin, output=""):
        spaced = "".join(" " + ch if ch.isupper() and i else ch for i, ch in enumerate(pin))  # "Clear Coat"
        if not any(MEL.connect_material_expressions(expr, output, attrs, p) for p in dict.fromkeys((pin, spaced))):
            raise RuntimeError(f"{name}: could not connect to MakeMaterialAttributes.{pin}")

    uv = None
    if world_uv_tile_cm and (diff or normal or rough):
        wp = _expr(mat, ue.MaterialExpressionWorldPosition, -900, 0)
        mask = _expr(mat, ue.MaterialExpressionComponentMask, -750, 0, r=True, g=True, b=False, a=False)
        MEL.connect_material_expressions(wp, "", mask, "")
        uv = _expr(mat, ue.MaterialExpressionDivide, -600, 0, const_b=float(world_uv_tile_cm))
        MEL.connect_material_expressions(mask, "", uv, "A")

    def sample(tex, sampler, y):
        s = _expr(mat, ue.MaterialExpressionTextureSample, -450, y, texture=tex, sampler_type=sampler)
        if uv is not None:
            MEL.connect_material_expressions(uv, "", s, "UVs")
        return s

    if diff:
        out(sample(diff, ue.MaterialSamplerType.SAMPLERTYPE_COLOR, -300), "BaseColor", "RGB")
    else:
        c = _expr(mat, ue.MaterialExpressionConstant3Vector, -300, -300, constant=ue.LinearColor(*base_color_lin, 1.0))
        out(c, "BaseColor")

    if rough:
        s = sample(rough, ue.MaterialSamplerType.SAMPLERTYPE_MASKS, 0)
        lerp = _expr(mat, ue.MaterialExpressionLinearInterpolate, -150, 0, const_a=float(roughness),
                     const_alpha=float(rough_weight))
        MEL.connect_material_expressions(s, "R", lerp, "B")
        out(lerp, "Roughness")
    else:
        out(_const(mat, roughness, -150, 0), "Roughness")

    out(_const(mat, metallic, -150, 150), "Metallic")

    if normal:
        s = sample(normal, ue.MaterialSamplerType.SAMPLERTYPE_NORMAL, 300)
        flat = _expr(mat, ue.MaterialExpressionConstant3Vector, -300, 450, constant=ue.LinearColor(0, 0, 1, 1))
        lerp = _expr(mat, ue.MaterialExpressionLinearInterpolate, -150, 300, const_alpha=float(normal_strength))
        MEL.connect_material_expressions(flat, "", lerp, "A")
        MEL.connect_material_expressions(s, "RGB", lerp, "B")
        out(lerp, "Normal")

    if clearcoat > 0:
        out(_const(mat, clearcoat, -150, 600), "ClearCoat")
        out(_const(mat, clearcoat_roughness, -150, 700), "ClearCoatRoughness")
    MEL.recompile_material(mat)
    asset_lib.save_loaded_asset(mat)
    return mat


def hdri_lookup_angle(yaw_deg):
    """Cubemap lookup rotation about Z (degrees, UE components) that reproduces the SPEC HDRI mapping.

    SPEC / Bevy / Isaac: world direction w -> u = 0.5 + atan2(w.y, -w.x) / 2pi, environment turned by
    yaw_deg about world Z. UE's long-lat cubemap import (TextureCompressorModule) gives
    u = 0.5 + atan2(s.x, -s.y) / 2pi for a UE direction s, and UE mirrors Y (s = (w.x, -w.y, w.z)).
    Solving for the lookup direction gives s' = R(90 + yaw) s: a pure rotation (the mirrors cancel).
    Both the sky light's SourceCubemapAngle and the backdrop material rotate the lookup by +angle.
    """
    return 90.0 + yaw_deg


def make_backdrop_material(cube_tex, scale, yaw_deg):
    """Unlit, two-sided: emissive = HDRI(view direction, rotated by yaw about Z) * scale."""
    mat = asset_tools.create_asset("M_HDRIBackdrop", MAT_FOLDER, ue.Material, ue.MaterialFactoryNew())
    mat.set_editor_property("shading_model", ue.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    cam = _expr(mat, ue.MaterialExpressionCameraVectorWS, -900, 0)
    view_dir = _expr(mat, ue.MaterialExpressionMultiply, -750, 0, const_b=-1.0)  # camera -> pixel
    MEL.connect_material_expressions(cam, "", view_dir, "A")
    # Rotate the lookup direction by hdri_lookup_angle(yaw) about Z, the same rotation the sky light's
    # SourceCubemapAngle applies, so background and lighting line up with 02 (Bevy) and 05 (Isaac).
    # Built from stock nodes (dot products with the rows of R, then append), no Custom HLSL node.
    a = math.radians(hdri_lookup_angle(yaw_deg))
    c, s_ = math.cos(a), math.sin(a)
    rows = []
    for i, row in enumerate(((c, -s_, 0.0), (s_, c, 0.0), (0.0, 0.0, 1.0))):
        k = _expr(mat, ue.MaterialExpressionConstant3Vector, -750, 150 + 100 * i,
                  constant=ue.LinearColor(row[0], row[1], row[2], 0.0))
        d = _expr(mat, ue.MaterialExpressionDotProduct, -620, 100 * i)
        MEL.connect_material_expressions(view_dir, "", d, "A")
        MEL.connect_material_expressions(k, "", d, "B")
        rows.append(d)
    xy = _expr(mat, ue.MaterialExpressionAppendVector, -540, 0)
    MEL.connect_material_expressions(rows[0], "", xy, "A")
    MEL.connect_material_expressions(rows[1], "", xy, "B")
    coords = _expr(mat, ue.MaterialExpressionAppendVector, -500, 50)
    MEL.connect_material_expressions(xy, "", coords, "A")
    MEL.connect_material_expressions(rows[2], "", coords, "B")
    s = _expr(mat, ue.MaterialExpressionTextureSample, -450, 0, texture=cube_tex,
              sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)  # HDR float, not sRGB
    MEL.connect_material_expressions(coords, "", s, "UVs")
    mul = _expr(mat, ue.MaterialExpressionMultiply, -250, 0, const_b=float(scale))
    MEL.connect_material_expressions(s, "RGB", mul, "A")
    MEL.connect_material_property(mul, "", ue.MaterialProperty.MP_EMISSIVE_COLOR)
    MEL.recompile_material(mat)
    asset_lib.save_loaded_asset(mat)
    return mat


# ---------------------------------------------------------------- props
def import_prop(prop, report_entry):
    dest = f"{PROPS_FOLDER}/{prop['id']}"
    assets = import_file(prop["glb"], dest)
    meshes = [a for a in assets if isinstance(a, ue.StaticMesh)]
    report_entry["meshes"] = [m.get_path_name() for m in meshes]
    if not meshes:
        raise RuntimeError(f"no StaticMesh imported from {prop['glb']}")
    sms = ue.get_editor_subsystem(ue.StaticMeshEditorSubsystem)
    if not prop.get("has_normals", True):
        # YCB scans ship without normals: glTF import would make them flat (faceted); recompute smooth.
        for m in meshes:
            bs = sms.get_lod_build_settings(m, 0)
            bs.set_editor_property("recompute_normals", True)
            bs.set_editor_property("recompute_tangents", True)
            sms.set_lod_build_settings(m, 0, bs)
    lo = [1e9] * 3
    hi = [-1e9] * 3
    for m in meshes:
        box = m.get_bounding_box()
        lo = [min(a, b) for a, b in zip(lo, [box.min.x, box.min.y, box.min.z])]
        hi = [max(a, b) for a, b in zip(hi, [box.max.x, box.max.y, box.max.z])]
        asset_lib.save_loaded_asset(m)
    size = [h - l for h, l in zip(hi, lo)]
    centre_xy = [(hi[0] + lo[0]) / 2, (hi[1] + lo[1]) / 2]
    report_entry.update({"local_min_cm": lo, "local_max_cm": hi})
    if prop.get("bbox_size_zup"):
        exp = [100.0 * s for s in prop["bbox_size_zup"]]
        err = max([abs(a - b) for a, b in zip(size, exp)] + [abs(lo[2])] + [abs(c) for c in centre_xy])
        report_entry["bounds_err_cm"] = err
        if err > PROP_BOUNDS_TOL_CM:
            raise RuntimeError(f"{prop['name']}: imported bounds {size} cm (min z {lo[2]:.3f}, centre {centre_xy}) "
                               f"differ from meta.json {exp} cm by {err:.3f} cm (axis/unit convention?)")
    return meshes


def spawn_prop(prop, meshes, to_ue):
    eas = ue.get_editor_subsystem(ue.EditorActorSubsystem)
    rot = to_ue_quat(prop["q"]).rotator()
    actors = []
    for i, mesh in enumerate(meshes):
        a = eas.spawn_actor_from_class(ue.StaticMeshActor, to_ue(prop["p"]), rot)
        a.set_actor_label(f"Prop_{prop['name']}" + (f"_{i}" if len(meshes) > 1 else ""))
        comp = a.static_mesh_component
        comp.set_mobility(ue.ComponentMobility.STATIC)
        comp.set_static_mesh(mesh)
        comp.set_collision_enabled(ue.CollisionEnabled.NO_COLLISION)  # visual only, by design
        s = float(prop.get("scale", 1.0))
        a.set_actor_scale3d(ue.Vector(s, s, s))
        a.tags = [ue.Name("dressing"), ue.Name(f"prop:{prop['name']}")]
        actors.append(a)
    return actors


# ---------------------------------------------------------------- level
def build(plan, h):
    """plan: dressing_plan.json; h: helpers from ue_import_assets (to_ue, spawn_box, report, cube actor,
    bare actors by role). Returns the summary written to Robot/dressing_level.json."""
    summary = {"present": False, "props": [], "props_failed": [], "hdri": False, "desk_textured": False,
               "cube_textured": False, "missing": list(plan.get("missing", []))}
    if not plan.get("present"):
        log("dressing: assets/props missing (run 'just props'); level stays bare")
        return summary
    eas = ue.get_editor_subsystem(ue.EditorActorSubsystem)
    to_ue, spawn_box, rep = h["to_ue"], h["spawn_box"], h["report"]
    summary["present"] = True

    def tag(actor, t):
        actor.tags = list(actor.tags) + [ue.Name(t)]

    # --- desk, legs, floor (replace the bare table + template floor)
    tv = plan["table_visual"]
    maps = tv["maps"]
    tdir = f"{TEX_FOLDER}/{tv['texture']['id']}"
    desk_mat = make_pbr_material(
        "M_DeskOak", base_color_lin=srgb_to_linear(tv["base_color_srgb"]), roughness=tv["roughness"],
        diff=import_texture(maps.get("diff"), tdir, "color"),
        normal=import_texture(maps.get("nor_dx"), tdir, "normal"),
        rough=import_texture(maps.get("rough"), tdir, "mask"),
        normal_strength=0.6, rough_weight=1.0, world_uv_tile_cm=100.0 * tv["texture"]["tile_size_m"],
        clearcoat=0.2, clearcoat_roughness=0.3)
    summary["desk_textured"] = all(maps.get(k) for k in ("diff", "nor_dx", "rough"))
    leg_mat = make_pbr_material("M_DeskLeg", base_color_lin=srgb_to_linear([0.16, 0.16, 0.17]), roughness=0.35, metallic=1.0)
    floor_mat = make_pbr_material("M_Floor", base_color_lin=srgb_to_linear([0.50, 0.49, 0.46]), roughness=0.75)
    cx, cy = tv["center_xy"]
    sx, sy = tv["size_xy"]
    th, height = tv["thickness"], tv["height"]
    tag(spawn_box("Desk", (cx, cy, -th / 2), (sx, sy, th), desk_mat), "dressing")
    for ix in (-1, 1):
        for iy in (-1, 1):
            tag(spawn_box(f"DeskLeg_{ix}_{iy}", (cx + ix * (sx / 2 - 0.05), cy + iy * (sy / 2 - 0.05), -(height + th) / 2),
                          (0.05, 0.05, height - th), leg_mat), "dressing")
    tag(spawn_box("DeskApron", (cx - sx / 2 + 0.04, cy, -th - 0.04), (0.02, sy - 0.12, 0.08), leg_mat), "dressing")
    if not plan.get("hdri"):  # with the HDRI its own floor is the backdrop (shot ~1.5 m up, like the 1.3 m webcam)
        tag(spawn_box("RoomFloor", (cx, cy, -height - 0.01), (12.0, 12.0, 0.02), floor_mat), "dressing")
    for a in h["bare_table"]:
        tag(a, "bare")

    # --- place target: a square outline of green masking tape instead of the solid debug square.
    # Same rule as 02 Bevy (main.rs): outline centre-line half-size (cube + 16 mm) / 2, 6 mm tape,
    # colour = place_target.rgba * 0.8 + 0.1 (sRGB). Thin boxes lying on the desk top (z = 0).
    pt = h["place_target"]
    rgba = pt.get("rgba", [0.1, 0.8, 0.2, 1.0])
    tape_mat = make_pbr_material("M_TargetTape", base_color_lin=srgb_to_linear([c * 0.8 + 0.1 for c in rgba[:3]]),
                                 roughness=0.85)
    x, y = pt["p"][0], pt["p"][1]
    half, w, tt = (h["cube_size"] + 0.016) / 2.0, 0.006, 0.0003
    for i, (dx, dy, lx, ly) in enumerate([(0.0, half, 2 * half + w, w), (0.0, -half, 2 * half + w, w),
                                          (half, 0.0, w, 2 * half - w), (-half, 0.0, w, 2 * half - w)]):
        tag(spawn_box(f"TargetTape_{i}", (x + dx, y + dy, tt / 2), (lx, ly, tt), tape_mat), "dressing")
    tag(h["target_actor"], "bare")

    # --- painted wooden cube material (the renderer cube gets it at runtime in sim2real)
    cm = plan["cube_material"]
    cmaps = cm["maps"]
    cdir = f"{TEX_FOLDER}/{cm['texture']['id']}"
    cube_mat = make_pbr_material(
        "M_PaintedCube", base_color_lin=srgb_to_linear(cm["base_color_srgb"]), roughness=cm["roughness"],
        metallic=cm.get("metallic", 0.0),
        normal=import_texture(cmaps.get("nor_dx"), cdir, "normal"),
        rough=import_texture(cmaps.get("rough"), cdir, "mask"),
        normal_strength=cm["texture"].get("normal_strength", 0.5), rough_weight=0.35,
        clearcoat=cm.get("clearcoat", 0.0), clearcoat_roughness=0.15)
    summary["cube_textured"] = all(cmaps.get(k) for k in ("nor_dx", "rough"))
    tag(h["cube_actor"], "dressmat:" + cube_mat.get_path_name())

    # --- props
    rep["props"] = {}
    for prop in plan.get("props", []):
        entry = rep["props"].setdefault(prop["name"], {"asset": prop["glb"]})
        try:
            meshes = import_prop(prop, entry)
            spawn_prop(prop, meshes, to_ue)
            summary["props"].append(prop["name"])
            log(f"prop {prop['name']}: {len(meshes)} mesh(es), bounds err {entry.get('bounds_err_cm', -1):.3f} cm")
        except Exception as exc:  # one bad prop must not break the level (SPEC fallback)
            entry["error"] = str(exc)
            summary["props_failed"].append(prop["name"])
            rep["errors"].append(f"warning: prop {prop['name']} skipped: {exc}")

    # --- lighting: key light always; HDRI sky + backdrop if the .hdr exists (else keep the template sky)
    key = plan["key_light"]
    d = key["direction"]
    key_actor = eas.spawn_actor_from_class(ue.DirectionalLight, ue.Vector(0, 0, 300),
                                           ue.MathLibrary.make_rot_from_x(ue.Vector(d[0], -d[1], d[2])))
    key_actor.set_actor_label("KeyLight")
    key_actor.root_component.set_mobility(ue.ComponentMobility.MOVABLE)
    lc = key_actor.light_component
    lc.set_intensity(float(key["illuminance_lux"]))
    lc.set_light_color(ue.LinearColor(*key["color_srgb"], 1.0), True)
    lc.set_editor_property("light_source_angle", 3.0)  # ceiling fixture, not the sun: softer shadow edges
    lc.set_editor_property("atmosphere_sun_light", False)
    tag(key_actor, "dressing")

    hd = plan.get("hdri")
    if hd:
        cubes = [a for a in import_file(hd["path"], f"{DRESS_FOLDER}/HDRI") if isinstance(a, ue.TextureCube)]
        if not cubes:
            rep["errors"].append(f"warning: {hd['path']} did not import as a TextureCube; keeping the template sky")
        else:
            cube_tex = cubes[0]
            scale = float(hd["unreal_scale"])
            sky = eas.spawn_actor_from_class(ue.SkyLight, ue.Vector(0, 0, 200), ue.Rotator(0, 0, 0))
            sky.set_actor_label("SkyLight_HDRI")
            sky.root_component.set_mobility(ue.ComponentMobility.MOVABLE)
            sc = sky.light_component
            sc.set_editor_property("real_time_capture", False)
            sc.set_editor_property("source_type", ue.SkyLightSourceType.SLS_SPECIFIED_CUBEMAP)
            sc.set_editor_property("cubemap", cube_tex)
            sc.set_editor_property("source_cubemap_angle", hdri_lookup_angle(float(hd.get("yaw_deg", 0.0))))
            sc.set_editor_property("lower_hemisphere_is_black", False)
            sc.set_editor_property("intensity", scale)
            tag(sky, "dressing")
            if hd.get("show_background", True):
                bd = eas.spawn_actor_from_class(ue.StaticMeshActor, ue.Vector(0, 0, 0), ue.Rotator(0, 0, 0))
                bd.set_actor_label("HDRIBackdrop")
                comp = bd.static_mesh_component
                comp.set_mobility(ue.ComponentMobility.STATIC)
                comp.set_static_mesh(asset_lib.load_asset(SPHERE_MESH))
                comp.set_material(0, make_backdrop_material(cube_tex, scale, float(hd.get("yaw_deg", 0.0))))
                comp.set_collision_enabled(ue.CollisionEnabled.NO_COLLISION)
                for prop_name, value in (("cast_shadow", False), ("affect_distance_field_lighting", False),
                                         ("affect_dynamic_indirect_lighting", False), ("visible_in_ray_tracing", False)):
                    try:
                        comp.set_editor_property(prop_name, value)
                    except Exception as exc:
                        rep["errors"].append(f"warning: backdrop {prop_name}: {exc}")
                bd.set_actor_scale3d(ue.Vector(1000.0, 1000.0, 1000.0))  # 500 m radius, far outside Lumen's scene
                tag(bd, "dressing")
            for a in h["bare_sky"]:
                tag(a, "bare")
            summary["hdri"] = True
            summary["hdri_scale"] = scale

    # --- webcam-like post process. Exposure is MANUAL at the EV100 an incident light meter reads on the
    # desk (prep_dressing.py: key + HDRI fill); a webcam with locked exposure, and frame-to-frame
    # comparable shots. (Histogram auto exposure ran ~4 stops over in -RenderOffscreen shots.)
    # SIMARM_MANUAL_EV=<ev100> at import time overrides it for experiments.
    ev = float(os.environ.get("SIMARM_MANUAL_EV") or plan.get("exposure_ev100", 10.0))
    summary["exposure_ev100"] = ev
    ppv = eas.spawn_actor_from_class(ue.PostProcessVolume, ue.Vector(0, 0, 0), ue.Rotator(0, 0, 0))
    ppv.set_actor_label("PPV_Sim2Real")
    ppv.set_editor_property("unbound", True)
    ppv.set_editor_property("priority", 10.0)
    s = ppv.get_editor_property("settings")
    # Manual mode without the physical camera: scene value x 2^bias, so bias = -EV100.
    exposure = (("auto_exposure_method", ue.AutoExposureMethod.AEM_MANUAL),
                ("auto_exposure_apply_physical_camera_exposure", False),
                ("auto_exposure_bias", -ev))
    for name, value in exposure + (
                        ("bloom_intensity", 0.15), ("vignette_intensity", 0.25),
                        ("lumen_scene_detail", 4.0), ("lumen_final_gather_quality", 2.0),
                        ("lumen_reflection_quality", 2.0)):
        try:
            s.set_editor_property(f"override_{name}", True)
            s.set_editor_property(name, value)
        except Exception as exc:
            rep["errors"].append(f"warning: post process {name}: {exc}")
    ppv.set_editor_property("settings", s)
    tag(ppv, "dressing")
    return summary
