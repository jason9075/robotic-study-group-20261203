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
just replay           # in another terminal: without Gazebo, use packets recorded from MuJoCo as the physics side
just shots matched    # windowless: -RenderOffscreen + screenshots by sim_time to out/04-gazebo-unreal/unreal_matched/
```

| Step | Command | What it does |
|---|---|---|
| Build | `just build` | `Build.sh SimArmEditor Linux Development`, log in `out/04-gazebo-unreal/build_editor.log` |
| Mesh pipeline | `just assets` | (1) `tools/stl_to_gltf.py`: STL → glTF (including a URDF copy, scene.json, expected bounds) (2) `tools/ue_import_assets.py`: imports them as StaticMeshes in a `-nullrhi` editor, checks each one's bounds, builds the `ArmStage` level |
| Logic checks | `just probe` / `just probe-live` | `-run=LinkPoseProbe` commandlet: coordinate conversion, URDF, loading 17 meshes, recording of 901 packets, live UDP "latest packet wins" |
| Rendering | `just run` / `just shots` | `UnrealEditor -game`, windowed or `-RenderOffscreen` |

What `just assets` generates (`SimArm/Content/`, `SimArm/Robot/`) and Binaries/Intermediate are not in git;
rerunning it brings them back.

### Axes in the mesh pipeline

When the STL (Z up, meters) is written to glTF it is stored as `(x, z, −y)` (glTF requires Y up); Unreal's glTF importer
(Interchange `ConvertVec3`) then converts it to `100·(x, z, y)_gltf = 100·(x, −y, z)`, which is exactly what `ToUnreal` does to vertices.
The import script compares each mesh's actual bounding box with the expected value; all 13 meshes have an error of 0.0000 cm.

## Launch arguments (`scripts/run_renderer.sh` passes them for you)

`-SceneMode=matched|render-only|physics-only`, `-PosePort=15700`, `-Camera=overview|closeup`,
`-ShotDir=DIR -ShotSimTimes=0.5,3,…` (screenshot when sim_time passes each value), `-ShotAfter=seconds`, `-QuitAfter=seconds`,
`-QuitAfterShots`, `-StatusFile=PATH` (default `ShotDir/unreal_status.json`: how many packets were received, which links, which objects were drawn / not drawn).

The overlay in the top-left corner shows `source / seq / sim_time`, the packet rate, how long ago the last packet arrived, and the scene mode.

## Files

- `SimArm/SimArm.uproject` (EngineAssociation 5.8)
- `SimArm/Source/SimArm/LinkPose.{h,cpp}`: `ToUnreal()`, URDF parsing, packet parsing, UDP receiving
- `SimArm/Source/SimArm/ArmRenderBridge.{h,cpp}`: applies packets every frame, scene modes, screenshots, status file
- `SimArm/Source/SimArm/SimArmGameMode.{h,cpp}`: no pawn, overlay HUD
- `SimArm/Source/SimArm/LinkPoseProbeCommandlet.{h,cpp}`: CPU-only checks
- `tools/stl_to_gltf.py`, `tools/ue_import_assets.py`: mesh pipeline
- `scripts/*.sh`: engine path (`UE_ROOT`, default `~/Downloads/UnrealEngine`), build, import, launch

Reference design: `GazeboRenderBridge` in `~/projects/uav-world` (the drone version; its protocol cannot carry the arm's links, so a minimal link-pose-v1 version was built here instead).

## Fixes after real-hardware verification (2026-11-29)

The first real GPU run uncovered two bugs, both fixed:
- `-ShotSimTimes=2.6,5.7,...` only picked up the first value: `FParse::Value` stops at a comma by default; changed to `bShouldStopOnSeparator=false`.
- `-QuitAfter` fired too early: it used to accumulate `DeltaSeconds`, and the first frame's delta includes the whole load / shader warm-up stall; it now uses wall-clock time measured from the first Tick.

Rendering, Lumen, screenshots (`FScreenshotRequest` writes PNGs correctly under `-RenderOffscreen`), and window mode have all been tested; results are in `../README.md`.
