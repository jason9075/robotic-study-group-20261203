# Demo 04 (Unreal side): Unreal Engine 5.8 handles rendering only

This folder is the **Unreal half** of demo 04, "Gazebo computes physics, Unreal draws the picture".
Unreal here **runs no physics at all**: the scene has no physics bodies and all collision is turned off. It does exactly one thing:
receive `link-pose-v1` packets over UDP, place each URDF link where the packet says, and render it with Lumen lighting.

```
 Physics (Gazebo / DART, or any link-pose-v1 sender)        Rendering (Unreal 5.8, this folder)
 ┌──────────────────────────────────┐  UDP 127.0.0.1:15700  ┌──────────────────────────────────────────┐
 │ Joint PD control, gravity,       │ ────────────────────▶ │ AArmRenderBridge (every frame)           │
 │ contact, grasping                │  JSON link-pose-v1    │  1. drain the socket, keep only the      │
 │ Computes each link's world pose  │  one packet = one     │     latest packet                        │
 │ every frame (right-handed, Z up, │  complete state       │  2. SimArm::ToUnreal() converts frames   │
 │ meters, [w,x,y,z])               │                       │  3. one SceneComponent per link, with    │
 └──────────────────────────────────┘                       │     the URDF <visual> StaticMeshes under │
                                                            │  4. objects: draw only those with an     │
                                                            │     actor of the same name in the scene  │
                                                            └──────────────────────────────────────────┘
```

## Which part is physics and which is rendering

| | Who is responsible | Where |
|---|---|---|
| How joints move, whether the cube gets picked up, whether it drops | Physics side (Gazebo, see `../`; during development, packets recorded from MuJoCo stand in for it) | Not in this folder |
| What the arm looks like (meshes, colors), lighting, cameras, on-screen text | Unreal | `SimArm/` |
| The interface between the two | `link-pose-v1` (`common/SPEC.md`) + the same URDF | `Source/SimArm/LinkPose.{h,cpp}` |

The rendering side only needs **URDF + meshes** and no physics model at all: the URDF tells it which meshes hang on each link,
each mesh's visual origin relative to the link, and colors; the packets tell it where each link is right now.

## Coordinate conversion (for the slides)

The physics side is right-handed, Z up, meters, quaternions `[w, x, y, z]`; Unreal is left-handed, Z up, centimeters.
The two differ by a **Y-axis mirror** `M = diag(1, -1, 1)` plus a unit conversion. Exactly one function in the whole project does this:
`SimArm::ToUnreal()` in `Source/SimArm/LinkPose.h`.

```
position     p_ue = 100 · M · p              = (100x, −100y, 100z)
rotation     R_ue = M · R · M
quaternion   q_ue = (w, −x, y, −z)           // FQuat(−x, y, −z, w)
```

Why the quaternion looks like this: a rotation by θ about axis a becomes, after mirroring, a rotation by **−θ** about `M·a = (ax, −ay, az)` (mirroring flips the direction of rotation),
so `(cos θ/2, sin θ/2 · a)` → `(w, −x, y, −z)`.
Because `R ↦ M R M` preserves multiplication, "convert then compose" and "compose then convert" give the same result,
so URDF visual origins and mesh vertices all go through the same function, and the component hierarchy comes out right automatically.
`just probe` verifies this numerically with 1000 random poses (error ~1e-13 cm).

## Three scene modes (`-SceneMode=`)

Physics and rendering each own a scene; which side the cube exists on determines what you see:

| Mode | Physics side | Unreal side | What you see |
|---|---|---|---|
| `matched` | Has cube | Has cube, position driven by the packets | Normal grasp |
| `render-only` | No cube | Places its own static cube at the `scene.yaml` start position, ignores the cube in the packets | The gripper closes through the cube and picks nothing up: "visible but not touchable" |
| `physics-only` | Has cube | No cube in the scene (deleted at startup); the packet's `cube` finds no actor → not drawn | The gripper is blocked by something invisible / lifts an invisible object: "touchable but not visible" |

Object matching rule: the name `cube` in the packet's `objects` is applied only to the actor tagged `linkpose:cube`.
This is deliberate: the rendering side only draws what exists in its own scene.

## How to run

```bash
cd 04-gazebo-unreal/unreal
just setup            # = just build + just assets + just probe (all CPU only, no window)
just run              # window mode (live demo), default matched, listening on udp:15700
just run render-only  # or physics-only; a second argument closeup switches to the close-up camera
just run matched real 15700 bare   # camera real (shared webcam viewpoint); dressing sim2real (default) | bare
just replay           # in another terminal: without Gazebo, use packets recorded from MuJoCo as the physics side
just shots matched    # windowless: -RenderOffscreen + screenshots by sim_time to out/04-gazebo-unreal/unreal_matched/
```

| Step | Command | What it does |
|---|---|---|
| Build | `just build` | `Build.sh SimArmEditor Linux Development`, log in `out/04-gazebo-unreal/build_editor.log` |
| Mesh pipeline | `just assets` | (1) `tools/stl_to_gltf.py`: STL → glTF (including a URDF copy, scene.json, expected bounds); `tools/prep_dressing.py`: `scene.yaml` `dressing:` + `assets/props/` → `Robot/dressing_plan.json` (which files exist, HDRI calibration, exposure) (2) `tools/ue_import_assets.py`: imports them as StaticMeshes in a `-nullrhi` editor, checks each one's bounds, builds the `ArmStage` level; `tools/ue_dressing.py` adds the sim2real dressing (see below) |
| Logic checks | `just probe` / `just probe-live` | `-run=LinkPoseProbe` commandlet: coordinate conversion, URDF, loading 17 meshes, recording of 901 packets, live UDP "latest packet wins" |
| Rendering | `just run` / `just shots` | `UnrealEditor -game`, windowed or `-RenderOffscreen` |

What `just assets` generates (`SimArm/Content/`, `SimArm/Robot/`) and Binaries/Intermediate are not in git;
rerunning it brings them back.

### Axes in the mesh pipeline

When the STL (Z up, meters) is written to glTF it is stored as `(x, z, −y)` (glTF requires Y up); Unreal's glTF importer
(Interchange `ConvertVec3`) then converts it to `100·(x, z, y)_gltf = 100·(x, −y, z)`, which is exactly what `ToUnreal` does to vertices.
The import script compares each mesh's actual bounding box with the expected value; all 13 meshes have an error of 0.0000 cm.

## Launch arguments (`scripts/run_renderer.sh` passes them for you)

`-SceneMode=matched|render-only|physics-only`, `-PosePort=15700`, `-Camera=overview|closeup|real`,
`-Dressing=sim2real|bare` (default sim2real), `-NoOverlay` (no HUD text),
`-ShotDir=DIR -ShotSimTimes=0.5,3,…` (screenshot when sim_time passes each value), `-ShotAfter=seconds`, `-QuitAfter=seconds`,
`-QuitAfterShots`, `-StatusFile=PATH` (default `ShotDir/unreal_status.json`: how many packets were received, which links, which objects were drawn / not drawn).

The overlay in the top-left corner shows `source / seq / sim_time`, the packet rate, how long ago the last packet arrived, the scene mode
and the dressing (with the reminder that the props are Unreal-only). `unreal_status.json` also records `camera`, `dressing`,
`dressing_props`, `dressing_hdri` and `dressing_note`.

## sim2real dressing (`tools/prep_dressing.py`, `tools/ue_dressing.py`)

Contract: `common/SPEC.md`, "Dressing (sim2real)"; assets from `just props` (repo root) in `assets/props/` (git-ignored).
Run `flock /tmp/study-group-gpu.lock just assets` again after `just props` to pick them up.

| piece | how Unreal does it |
|---|---|
| props (8) | `model.glb` → Interchange glTF → `/Game/Dressing/Props/<id>/` (baked mesh transforms, one StaticMeshActor per mesh). Interchange maps glTF `g` to `100·(g.x, g.z, g.y)`, which equals `ToUnreal` of the SPEC prop frame `(g.x, −g.z, g.y)`, so the actor transform is just `ToUnreal(p, q)` × `scale`. Bounds checked against `meta.json` (all 8: error < 0.001 cm, base at z = 0, centred). YCB scans have no normals; their build settings recompute smooth normals instead of glTF's flat ones. No collision. |
| desk | engine cube 1.40 × 1.10 × 0.03 m, `M_DeskOak`: oak_veneer_01 diff + `nor_dx` (DirectX normal = Unreal's convention) + rough, UV = world XY / 183 cm, light clear coat; metal legs. The bare `Table`, legs and template floor are tagged `bare`. |
| cube | `M_PaintedCube`: sRGB (0.78, 0.09, 0.07) → linear, roughness 0.45 blended with the wood roughness map, wood `nor_dx` at strength 0.5, clear coat 0.3 (ClearCoat shading model; built through `MakeMaterialAttributes` because the clear-coat material pins are hidden from Python). The renderer cube carries `dressmat:<path>`; the bridge swaps the material in at runtime, so size and pose handling are unchanged. |
| HDRI | `.hdr` imports as a long-lat `TextureCube`. Sky light: specified cubemap, `source_cubemap_angle = 90 + yaw_deg`. Backdrop: 500 m unlit two-sided sphere sampling the same cube by view direction rotated by the same angle, no shadow / distance-field / GI contribution. The extra 90° (`hdri_lookup_angle` in `tools/ue_dressing.py`) reconciles UE's long-lat import convention and its mirrored Y axis with the SPEC mapping used by Bevy and Isaac, so all three show the same part of the room behind the desk. Both scaled by `unreal_scale`, chosen so that the HDRI's irradiance on the desk is 0.5 × the key light's (Poly Haven HDRIs are not absolutely calibrated). The template sun, sky atmosphere, clouds, fog and real-time sky light are tagged `bare`. |
| light + exposure | directional key light along `key_light.direction` (2000 lux, sRGB tint, 3° source angle). Manual exposure at EV100 = log2(desk lux / 2.5) ≈ 10.1 (incident-meter reading), mild bloom / vignette, higher Lumen scene detail for the 3 cm cube. |
| camera `real` | `CameraActor` tagged `real` at `dressing.camera.position`, look-at with Z up, FOV 70° (a CameraComponent FOV is horizontal), 1280 × 720. Always built, assets or not. |

At runtime `AArmRenderBridge::ApplyDressing()` keeps one set: `sim2real` destroys the `bare` actors and swaps the cube
material; `bare` (or a level without dressing) destroys the `dressing` actors. `Robot/dressing_level.json` records what
the import got; if nothing was imported, a sim2real request prints the single fallback line and runs bare.

## Files

- `SimArm/SimArm.uproject` (EngineAssociation 5.8)
- `SimArm/Source/SimArm/LinkPose.{h,cpp}`: `ToUnreal()`, URDF parsing, packet parsing, UDP receiving
- `SimArm/Source/SimArm/ArmRenderBridge.{h,cpp}`: applies packets every frame, scene modes, screenshots, status file
- `SimArm/Source/SimArm/SimArmGameMode.{h,cpp}`: no pawn, overlay HUD
- `SimArm/Source/SimArm/LinkPoseProbeCommandlet.{h,cpp}`: CPU-only checks
- `tools/stl_to_gltf.py`, `tools/ue_import_assets.py`: mesh pipeline
- `tools/prep_dressing.py`, `tools/ue_dressing.py`: sim2real dressing (plan, then props / desk / HDRI / materials in the level)
- `scripts/*.sh`: engine path (`UE_ROOT`, default `~/Downloads/UnrealEngine`), build, import, launch

Reference design: `GazeboRenderBridge` in `~/projects/uav-world` (the drone version; its protocol cannot carry the arm's links, so a minimal link-pose-v1 version was built here instead).

## Fixes after real-hardware verification (2026-11-29)

The first real GPU run uncovered two bugs, both fixed:
- `-ShotSimTimes=2.6,5.7,...` only picked up the first value: `FParse::Value` stops at a comma by default; changed to `bShouldStopOnSeparator=false`.
- `-QuitAfter` fired too early: it used to accumulate `DeltaSeconds`, and the first frame's delta includes the whole load / shader warm-up stall; it now uses wall-clock time measured from the first Tick.

Rendering, Lumen, screenshots (`FScreenshotRequest` writes PNGs correctly under `-RenderOffscreen`), and window mode have all been tested; results are in `../README.md`.
