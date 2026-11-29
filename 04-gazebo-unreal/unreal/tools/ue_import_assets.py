"""Step 2 of the mesh pipeline: runs INSIDE Unreal Editor, headless (-nullrhi), via scripts/import_assets.sh.

    1. import SimArm/Robot/meshes/*.glb (from tools/stl_to_gltf.py) -> /Game/SO101/Meshes/<stem>
    2. check every imported mesh's bounds against expected_bounds.json (catches axis/unit mistakes)
    3. build the level /Game/SimArm/Maps/ArmStage from Template_Default:
         table (top at z = 0) + legs + floor, Lumen post-process volume, sun/sky from the template,
         two cameras (tags overview / closeup), the red cube tagged linkpose:cube at the start pose,
         a green place-target marker, and one ArmRenderBridge actor; plus the camera "real" (the
         shared webcam viewpoint, scene.yaml dressing.camera; needs no assets)
    4. sim2real dressing (tools/ue_dressing.py, from Robot/dressing_plan.json): props, oak desk,
         HDRI sky, key light, painted cube material. Skipped, level stays bare, if assets/props is
         missing. Writes Robot/dressing_level.json (what the level got) for ArmRenderBridge.
    5. write a JSON report to $SIMARM_IMPORT_REPORT, then quit

Unreal does not simulate anything in this level: no physics bodies, all collision off.
"""

import json
import math
import os
import sys
import traceback
from pathlib import Path

import unreal as ue

sys.path.insert(0, os.environ.get("SIMARM_TOOLS_DIR") or str(Path(__file__).resolve().parent))
import ue_dressing  # noqa: E402  (same folder; needs the path above inside the editor)

PROJECT_DIR = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir()))
ROBOT_DIR = Path(os.environ.get("SIMARM_ROBOT_DIR") or PROJECT_DIR / "Robot")
REPORT = os.environ.get("SIMARM_IMPORT_REPORT") or str(PROJECT_DIR / "Saved/import_report.json")
MESH_FOLDER = "/Game/SO101/Meshes"
IMPORT_FOLDER = "/Game/SO101/Import"
MAT_FOLDER = "/Game/SimArm/Materials"
MAP_PATH = "/Game/SimArm/Maps/ArmStage"
TEMPLATE = "/Engine/Maps/Templates/Template_Default"
BASE_MAT = "/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"
CUBE_MESH = "/Engine/BasicShapes/Cube.Cube"  # 100 cm cube, pivot at centre
BOUNDS_TOL_CM = 0.05

report = {"ok": False, "meshes": {}, "level": None, "errors": []}
asset_lib = ue.EditorAssetLibrary
asset_tools = ue.AssetToolsHelpers.get_asset_tools()


def log(msg):
    ue.log(f"[simarm-import] {msg}")


def to_ue(p):
    """Same mapping as SimArm::ToUnreal (C++): metres RH Z-up -> cm LH Z-up (mirror Y)."""
    return ue.Vector(100.0 * p[0], -100.0 * p[1], 100.0 * p[2])


def wipe(folder):
    if asset_lib.does_directory_exist(folder):
        asset_lib.delete_directory(folder)


# ---------------------------------------------------------------- 1 + 2: meshes
def import_meshes():
    expected = json.loads((ROBOT_DIR / "expected_bounds.json").read_text())
    for glb in sorted((ROBOT_DIR / "meshes").glob("*.glb")):
        stem = glb.stem
        dest = f"{IMPORT_FOLDER}/{stem}"
        task = ue.AssetImportTask()
        task.set_editor_property("filename", str(glb))
        task.set_editor_property("destination_path", dest)
        task.set_editor_property("automated", True)
        task.set_editor_property("replace_existing", True)
        task.set_editor_property("save", False)
        try:
            task.set_editor_property("async_", False)
        except Exception:
            pass
        asset_tools.import_asset_tasks([task])

        meshes = [a for a in asset_lib.list_assets(dest, recursive=True, include_folder=False)
                  if isinstance(asset_lib.load_asset(a), ue.StaticMesh)]
        entry = {"imported": meshes}
        report["meshes"][stem] = entry
        if len(meshes) != 1:
            entry["error"] = f"expected 1 StaticMesh under {dest}, got {len(meshes)}"
            report["errors"].append(f"{stem}: {entry['error']}")
            continue
        target = f"{MESH_FOLDER}/{stem}"
        if not asset_lib.rename_asset(meshes[0], target):
            entry["error"] = f"rename to {target} failed"
            report["errors"].append(f"{stem}: {entry['error']}")
            continue
        mesh = asset_lib.load_asset(target)
        box = mesh.get_bounding_box()
        got_min = [box.min.x, box.min.y, box.min.z]
        got_max = [box.max.x, box.max.y, box.max.z]
        exp = expected[stem]
        err = max(abs(a - b) for a, b in zip(got_min + got_max, exp["min_cm"] + exp["max_cm"]))
        entry.update({"asset": target, "min_cm": got_min, "max_cm": got_max, "bounds_err_cm": err,
                      "triangles_expected": exp["triangles"]})
        if err > BOUNDS_TOL_CM:
            entry["error"] = f"bounds differ from expected by {err:.3f} cm (axis/unit convention mismatch?)"
            report["errors"].append(f"{stem}: {entry['error']}")
        log(f"{stem}: bounds err {err:.4f} cm")


# ---------------------------------------------------------------- 3: level
def make_mi(name, rgba):
    mi = asset_tools.create_asset(name, MAT_FOLDER, ue.MaterialInstanceConstant, ue.MaterialInstanceConstantFactoryNew())
    ue.MaterialEditingLibrary.set_material_instance_parent(mi, asset_lib.load_asset(BASE_MAT))
    ue.MaterialEditingLibrary.set_material_instance_vector_parameter_value(mi, "Color", ue.LinearColor(*rgba))
    asset_lib.save_loaded_asset(mi)
    return mi


def spawn_box(label, center_m, size_m, mi, tags=(), movable=False):
    """Static box from the engine 100 cm cube; centre/size in physics metres."""
    eas = ue.get_editor_subsystem(ue.EditorActorSubsystem)
    actor = eas.spawn_actor_from_class(ue.StaticMeshActor, to_ue(center_m), ue.Rotator(0, 0, 0))
    actor.set_actor_label(label)
    comp = actor.static_mesh_component
    comp.set_mobility(ue.ComponentMobility.MOVABLE if movable else ue.ComponentMobility.STATIC)
    comp.set_static_mesh(asset_lib.load_asset(CUBE_MESH))
    comp.set_material(0, mi)
    comp.set_collision_enabled(ue.CollisionEnabled.NO_COLLISION)
    actor.set_actor_scale3d(ue.Vector(*size_m))  # 100 cm mesh * scale = size_m metres
    actor.tags = [ue.Name(t) for t in tags]
    return actor


def spawn_camera(tag, eye_m, target_m, fov):
    eas = ue.get_editor_subsystem(ue.EditorActorSubsystem)
    eye, target = to_ue(eye_m), to_ue(target_m)
    rot = ue.MathLibrary.find_look_at_rotation(eye, target)
    cam = eas.spawn_actor_from_class(ue.CameraActor, eye, rot)
    cam.set_actor_label(f"Cam_{tag}")
    cam.tags = [ue.Name(tag)]
    cc = cam.camera_component
    cc.set_editor_property("field_of_view", fov)
    cc.set_editor_property("constrain_aspect_ratio", False)
    return cam


def build_level():
    scene = json.loads((ROBOT_DIR / "scene.json").read_text())
    les = ue.get_editor_subsystem(ue.LevelEditorSubsystem)
    if not les.new_level_from_template(MAP_PATH, TEMPLATE):
        raise RuntimeError(f"new_level_from_template({MAP_PATH}) failed")
    eas = ue.get_editor_subsystem(ue.EditorActorSubsystem)

    # The template floor sits at z = 0, which is our table top: move it to the floor under the table.
    table_h = 0.75
    bare_table, bare_sky = [], []  # replaced by the dressing (tag "bare") when it is present
    for actor in eas.get_all_level_actors():
        label = actor.get_actor_label()
        if isinstance(actor, (ue.DirectionalLight, ue.SkyLight, ue.SkyAtmosphere, ue.ExponentialHeightFog,
                              ue.VolumetricCloud)) or "skysphere" in label.lower():
            bare_sky.append(actor)
        if isinstance(actor, ue.StaticMeshActor) and "floor" in label.lower():
            bare_table.append(actor)
            actor.set_actor_location(ue.Vector(0, 0, -100.0 * table_h), False, False)
            actor.static_mesh_component.set_collision_enabled(ue.CollisionEnabled.NO_COLLISION)
        if isinstance(actor, (ue.DirectionalLight, ue.SkyLight)):
            # fully dynamic lighting (Lumen); no baked lightmaps exist in this project
            actor.root_component.set_mobility(ue.ComponentMobility.MOVABLE)
        if isinstance(actor, ue.SkyLight):
            actor.light_component.set_editor_property("real_time_capture", True)

    mi_table = make_mi("MI_Table", (0.42, 0.30, 0.20, 1.0))
    mi_leg = make_mi("MI_TableLeg", (0.12, 0.12, 0.12, 1.0))
    mi_cube = make_mi("MI_Cube", tuple(scene["cube"]["rgba"]))
    tgt_rgba = scene["place_target"].get("rgba", [0.1, 0.8, 0.2, 1.0])
    mi_target = make_mi("MI_Target", (tgt_rgba[0], tgt_rgba[1], tgt_rgba[2], 1.0))

    t = scene["table"]
    cx, cy = t["center_xy"]
    sx, sy = t["size_xy"]
    th = t["thickness"]
    bare_table.append(spawn_box("Table", (cx, cy, t["top_z"] - th / 2), (sx, sy, th), mi_table))
    for ix in (-1, 1):
        for iy in (-1, 1):
            bare_table.append(spawn_box(f"TableLeg_{ix}_{iy}", (cx + ix * (sx / 2 - 0.04), cy + iy * (sy / 2 - 0.04),
                                                                 -(table_h + th) / 2), (0.04, 0.04, table_h - th), mi_leg))

    c = scene["cube"]
    size = c["size"]
    cube_actor = spawn_box("Cube", c["start"]["p"], (size, size, size), mi_cube, tags=[f"linkpose:{c['name']}"], movable=True)
    pt = scene["place_target"]["p"]
    target_actor = spawn_box("PlaceTarget", (pt[0], pt[1], 0.0004), (0.04, 0.04, 0.0008), mi_target, tags=["place_target"])

    spawn_camera("overview", (0.62, 0.42, 0.38), (0.15, 0.0, 0.08), 50.0)
    spawn_camera("closeup", (0.48, 0.0, 0.17), (0.20, 0.0, 0.03), 55.0)
    # The shared "real" webcam (SPEC "Dressing"): pinhole, HFOV 70 deg at 1280x720. A CameraComponent
    # FOV is horizontal (aspect ratio axis constraint: maintain X), so it maps 1:1. Always present.
    cam = (scene.get("dressing") or {}).get("camera") or {
        "position": [1.05, -0.38, 0.55], "look_at": [0.1, 0.0, 0.06], "hfov_deg": 70.0}
    spawn_camera("real", cam["position"], cam["look_at"], float(cam["hfov_deg"]))

    ppv = eas.spawn_actor_from_class(ue.PostProcessVolume, ue.Vector(0, 0, 0), ue.Rotator(0, 0, 0))
    ppv.set_actor_label("PPV_Lumen")
    ppv.set_editor_property("unbound", True)
    s = ppv.get_editor_property("settings")
    s.set_editor_property("override_dynamic_global_illumination_method", True)
    s.set_editor_property("dynamic_global_illumination_method", ue.DynamicGlobalIlluminationMethod.LUMEN)
    s.set_editor_property("override_reflection_method", True)
    s.set_editor_property("reflection_method", ue.ReflectionMethod.LUMEN)
    s.set_editor_property("override_motion_blur_amount", True)
    s.set_editor_property("motion_blur_amount", 0.0)
    ppv.set_editor_property("settings", s)

    plan_path = ROBOT_DIR / "dressing_plan.json"
    plan = json.loads(plan_path.read_text()) if plan_path.is_file() else {"present": False,
                                                                         "missing": [str(plan_path)]}
    dressing = ue_dressing.build(plan, {"to_ue": to_ue, "spawn_box": spawn_box, "report": report,
                                        "cube_actor": cube_actor, "bare_table": bare_table, "bare_sky": bare_sky,
                                        "target_actor": target_actor, "place_target": scene["place_target"],
                                        "cube_size": size})
    (ROBOT_DIR / "dressing_level.json").write_text(json.dumps(dressing, indent=2) + "\n")
    report["dressing"] = dressing

    bridge = eas.spawn_actor_from_class(ue.ArmRenderBridge, ue.Vector(0, 0, 0), ue.Rotator(0, 0, 0))
    bridge.set_actor_label("ArmRenderBridge")

    world = ue.get_editor_subsystem(ue.UnrealEditorSubsystem).get_editor_world()
    try:
        world.get_world_settings().set_editor_property("default_game_mode", ue.SimArmGameMode)
    except Exception as exc:  # GlobalDefaultGameMode in DefaultEngine.ini covers this too
        report["errors"].append(f"warning: could not set world game mode override: {exc}")

    if not les.save_current_level():
        raise RuntimeError("save_current_level failed")
    labels = sorted(a.get_actor_label() for a in eas.get_all_level_actors())
    report["level"] = {"path": MAP_PATH, "actors": labels}
    log(f"level {MAP_PATH}: {len(labels)} actors")


def main():
    try:
        for folder in (MESH_FOLDER, IMPORT_FOLDER, MAT_FOLDER, ue_dressing.DRESS_FOLDER, "/Game/SimArm/Maps"):
            wipe(folder)
        import_meshes()
        build_level()
        asset_lib.save_directory("/Game", only_if_is_dirty=True, recursive=True)
        report["ok"] = not [e for e in report["errors"] if not e.startswith("warning")]
    except Exception:
        report["errors"].append(traceback.format_exc())
    finally:
        Path(REPORT).parent.mkdir(parents=True, exist_ok=True)
        Path(REPORT).write_text(json.dumps(report, indent=2))
        log(f"report -> {REPORT} ok={report['ok']}")
        ue.SystemLibrary.quit_editor()


main()
