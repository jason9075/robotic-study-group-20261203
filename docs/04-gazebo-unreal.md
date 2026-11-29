# Demo 04: Gazebo (DART) physics + Unreal Engine 5.8 rendering

**Status (2026-11-29):** The Unreal side is built and checked headless. `SimArmEditor` compiles,
the mesh import and `ArmStage` level build succeed (13 meshes, bounds error < 1e-4 cm), and the
CPU-only probe passes 18/18 checks, including live UDP against the MuJoCo recording
(`out/04-gazebo-unreal/{build_editor.log,import_report.json,probe_report.json}`).
**Not yet verified at runtime:** the renderer has not been shown drawing a frame, windowed or
offscreen (`out/04-gazebo-unreal/unreal_physics-only/` is empty, and no screenshots exist yet).
Gazebo -> Unreal has not been run end to end, and none of the three scene modes has been seen in
Unreal. The top-level `04-gazebo-unreal/Justfile` that the root `just unreal ...` delegates to does
not exist yet. Another agent is still finishing this demo, so this page describes the code as it
stands now.

---

## 1. Overview

Demo 04 is the second "renderer swap" in the talk. Physics is Gazebo Harmonic with DART, using the
same world, controller and SO-101 model as demo 03. Rendering is Unreal Engine 5.8 with Lumen GI and
reflections. The only link between the two is the `link-pose-v1` UDP stream defined in
`common/SPEC.md`.

Unreal does **no physics for the arm or the cube**. It has no physics bodies, and collision is off on
every mesh it spawns or touches (`ArmRenderBridge.cpp:204`, `:288`; `tools/ue_import_assets.py`
`spawn_box`). It parses the URDF itself only to learn which meshes belong to which link and where
they sit (`<visual>` origins and colours). It never sees the physics model. Gazebo's GUI is not used
in this demo: Gazebo runs as a headless server (`just -f 03-gazebo/Justfile serve`).

## 2. Architecture

```
 PHYSICS (03-gazebo, headless)                         RENDERING (04-gazebo-unreal/unreal/SimArm)
 ┌──────────────────────────────────────┐              ┌───────────────────────────────────────────────┐
 │ gz sim server, world so101_pick_<mode>│              │ UnrealEditor -game  /Game/SimArm/Maps/ArmStage │
 │  DART 2 ms step, JointPositionCtrl    │              │                                               │
 │  SceneBroadcaster -> /world/so101_pick│              │ AArmRenderBridge::Tick  (TG_PrePhysics)        │
 │                     /pose/info ~60 Hz │              │  1 FLinkPoseReceiver::Drain()                  │
 │            │                          │              │      read every queued datagram,               │
 │            ▼                          │  UDP JSON    │      keep only the newest   (LinkPose.cpp:290) │
 │ pose_publisher.py (PosePublisher)     │ link-pose-v1 │  2 FLinkPosePacket::Parse, schema check        │
 │  scene/info -> id -> link name map    │ ───────────▶ │  3 ApplyPacket            (ArmRenderBridge:335)│
 │  link pose = model pose ∘ link pose   │ 127.0.0.1:   │     links[name] -> Link_<name> SceneComponent  │
 │  objects = non-static models (cube)   │   15700      │        SetWorldTransform(ToUnreal(p, q))       │
 │  one datagram per pose/info message   │              │        └ Vis_<link>_<i>_<mesh> StaticMesh      │
 └──────────────────────────────────────┘              │          (relative = ToUnreal(visual origin))  │
   started by controller.py --publish                  │     objects[name] -> actor tagged linkpose:name│
                                                       │  4 overlay HUD, sim_time-keyed screenshots,    │
                                                       │    unreal_status.json                          │
                                                       │ view: fixed CameraActor (tag overview|closeup) │
                                                       │ windowed, or -RenderOffscreen for shots        │
                                                       └───────────────────────────────────────────────┘
```

- **Sender:** `03-gazebo/scripts/pose_publisher.py`. It subscribes to `gz.msgs.Pose_V` on
  `/world/so101_pick/pose/info` and resolves entity ids to link and model names through the
  `/world/so101_pick/scene/info` service, refreshing the map when entities change. It composes each
  link's model-relative pose with the model pose, so every link pose is in world. It sends `links`
  (all SO-101 URDF links) and `objects` (dynamic models only; `table`, `place_target`, `cameras` and
  `ground_plane` are skipped; `cube` gets `size`). `source` is `"gazebo-dart"`. It runs in-process
  with the controller (`controller.py --publish HOST:PORT`, `controller.py:312`) or standalone.
- **Receiver:** `SimArm/Source/SimArm/LinkPose.{h,cpp}` holds the actor-independent code (socket,
  parser, URDF, `ToUnreal`). The same code runs inside the probe commandlet.
  `ArmRenderBridge.{h,cpp}` is the per-frame actor. The socket is non-blocking and reusable, bound
  to `0.0.0.0:<PosePort>` with a 1 MB receive buffer (`LinkPose.cpp:263`).
- **Newest packet wins:** each datagram is a complete state, so the renderer never replays a
  backlog. Packets with an unknown schema are logged loudly (every 120th) and ignored. Link names
  that are not in the URDF are logged once and ignored.
- **Before the first packet**, `ApplyZeroPose()` puts the arm at all-joints-zero, computed from the
  URDF joint origins (`FUrdfModel::ZeroPoseRH`, `LinkPose.cpp:204`).
- **Capture:** this demo has no `SceneCaptureComponent2D`. The player controller views a fixed
  `CameraActor` (no pawn, `SimArmGameMode.cpp:12`). Screenshots go through `FScreenshotRequest`
  with the HUD included. They fire when the packet `sim_time` crosses a requested value
  (`ArmRenderBridge.cpp:426`), so frames from different engines can be compared at the same physics
  time. For headless use, launch with `-RenderOffscreen`.

## 3. Asset pipeline

The two steps are run by `scripts/import_assets.sh` (`just assets`), both headless and CPU only:

1. **STL -> glTF** with `tools/stl_to_gltf.py` (plain Python run with `uv`, numpy + pyyaml). It reads
   `assets/so101/so101_new_calib.urdf`, `assets/so101/assets/*.stl` and `common/scene.yaml`, and
   writes to `SimArm/Robot/`, which git ignores:
   - `meshes/<stem>.glb`: one binary glTF per STL, in metres. Vertices are welded at 0.1 µm, and
     normals are smoothed with a 35° crease angle.
   - `so101.urdf`: a verbatim copy that the renderer parses at runtime.
   - `scene.json`: `scene.yaml` converted to JSON, because Unreal C++ has a JSON parser but no YAML
     parser.
   - `expected_bounds.json`: the AABB in Unreal cm that each mesh **must** have after import.

   No FBX step is involved. The pipeline is glTF only.
2. **glTF -> StaticMesh + level** with `tools/ue_import_assets.py`. This is Unreal Python run inside
   `UnrealEditor-Cmd ... -ExecutePythonScript=... -nullrhi -unattended`. It is a Python script, not a
   commandlet. It:
   - imports each `.glb` through Interchange into `/Game/SO101/Meshes/<stem>`;
   - checks each imported bounding box against `expected_bounds.json` (tolerance 0.05 cm), which
     catches any axis or unit mistake;
   - builds the `ArmStage` level (see §5);
   - writes `out/04-gazebo-unreal/import_report.json`. The shell script trusts only this report,
     because `quit_editor()` often exits non-zero.

**Axis handling across the pipeline** (`stl_to_gltf.py` docstring): an STL vertex `(x, y, z)`
(right-handed, Z up) is written to glTF as `(x, z, −y)`, since glTF is Y up. Unreal's glTF importer
(Interchange `ConvertVec3`) maps that to `100·(g.x, g.z, g.y) = 100·(x, −y, z)`. That result is
exactly what `ToUnreal` does to a point. So an imported mesh's local space is the mirrored URDF mesh
frame, and nothing else needs correcting.

**URDF visual origins -> component offsets:** `FUrdfModel::LoadFromFile` (`LinkPose.cpp:114`,
using the XmlParser module) reads each `<visual>`'s `origin xyz/rpy`, mesh stem and material colour.
The rpy goes through `QuatFromUrdfRpy` (`LinkPose.cpp:16`, `Rz·Ry·Rx`, right-handed). `BuildArm()`
(`ArmRenderBridge.cpp:167`) creates one movable `USceneComponent` per link with absolute
location and rotation. Under it, it creates one `UStaticMeshComponent` per visual, whose relative
transform is `ToUnreal(origin_xyz, origin_rot)` (`:207`). Materials are dynamic instances of
`/Engine/BasicShapes/BasicShapeMaterial` with the URDF colour. The URDF has 8 links and 17 visuals,
which share 13 distinct meshes.

## 4. Coordinate conversion (talk slide)

| | physics side (SPEC, Gazebo, MuJoCo, URDF) | Unreal |
|---|---|---|
| handedness | right-handed | **left-handed** |
| up | +Z | +Z |
| unit | metres | **centimetres** |
| quaternion | `[w, x, y, z]` on the wire | `FQuat(X, Y, Z, W)` |

There is one function for this, `SimArm::ToUnreal`, in
`04-gazebo-unreal/unreal/SimArm/Source/SimArm/LinkPose.h:38-43`:

```cpp
inline FTransform ToUnreal(const FVector& PositionMetres, const FQuat& RotationRH)
{
    const FVector P(100.0 * PositionMetres.X, -100.0 * PositionMetres.Y, 100.0 * PositionMetres.Z);
    const FQuat Q(-RotationRH.X, RotationRH.Y, -RotationRH.Z, RotationRH.W);
    return FTransform(Q.GetNormalized(), P, FVector::OneVector);
}
```

The wire order `[w,x,y,z]` becomes a still right-handed `FQuat` through
`QuatFromWxyz(w,x,y,z) = FQuat(x,y,z,w)` (`LinkPose.h:46`). No conversion happens at that step.

**What it does:** the two frames differ by a mirror of the Y axis, `M = diag(1, −1, 1)`, plus ×100:

```
position     p_ue = 100 · M · p      = (100x, −100y, 100z)
rotation     R_ue = M · R · M
quaternion   q_ue = (w, −x, y, −z)   → FQuat(−x, y, −z, w)
```

**Why the quaternion looks like that:** a rotation by angle θ about axis **a** has the quaternion
`(cos θ/2, sin θ/2 · a)`. After the mirror, the axis becomes `M·a = (ax, −ay, az)`. A mirror also
flips the sense of rotation, so the angle becomes −θ. Substituting gives
`(cos θ/2, −sin θ/2 · (ax, −ay, az)) = (w, −x, y, −z)`. Flipping only the Y component of the
position is not enough. If you also flip only y in the quaternion, every rotation comes out turning
the wrong way.

**Why one function is enough:** `R ↦ M R M` preserves products, so
`ToUnreal(A·B) = ToUnreal(A)·ToUnreal(B)`. You get the same answer whether you convert first and
compose second, or the other way round. That is why packet link poses, URDF visual origins (as
component-relative transforms) and mesh vertices (through the glTF axis choice in §3) can all go
through the same mapping, and the component hierarchy still comes out right. No `-Y`/`-yaw` patches
are scattered through the code.

**Checked by** `-run=LinkPoseProbe -SelfTest` (`LinkPoseProbeCommandlet.cpp:52-95`):
`(0.2, 0.1, 0.015) m → (20, −10, 1.5) cm`; a right-handed yaw of +90° turns +X to physics +Y, which
is Unreal −Y; pitch +90° turns +Z to +X in both frames; the composition identity holds over 1000
random pairs (worst error 8.4e-14); and a mesh vertex taken through link∘visual lands on the
mirrored physics point (7.95e-14 cm). The import script's `to_ue()` in `ue_import_assets.py` is the
Python twin of `ToUnreal`. It is used for level placement (positions only).

## 5. Unreal project configuration

**Project:** `SimArm/SimArm.uproject`, with `EngineAssociation 5.8` and one runtime module
`SimArm`. Engine lookup goes `UE_ROOT` -> `~/Downloads/UnrealEngine` -> `/opt/UnrealEngine`
(`scripts/engine_env.sh`).

- **Plugins:** `PythonScriptPlugin` and `EditorScriptingUtilities` (for the import script) and
  `Interchange` (glTF import).
- **Module deps** (`SimArm.Build.cs`): Core, CoreUObject, Engine, `Json` (packets and
  `scene.json`), `Networking` + `Sockets` (UDP), `XmlParser` (URDF).
- **Targets:** `SimArm.Target.cs` (Game) and `SimArmEditor.Target.cs`. The scripts run the editor
  binary with `-game`. No packaged build exists.

**`Config/DefaultEngine.ini`:**
- `GameDefaultMap` and `EditorStartupMap` = `/Game/SimArm/Maps/ArmStage`;
  `GlobalDefaultGameMode=/Script/SimArm.SimArmGameMode`.
- Lumen for GI and reflections: `r.DynamicGlobalIlluminationMethod=1`, `r.ReflectionMethod=1`,
  software ray tracing on distance fields (`r.GenerateMeshDistanceFields=True`,
  `r.Lumen.HardwareRayTracing=False`).
- Lighting is fully dynamic (`r.AllowStaticLighting=False`), so there are no lightmaps and no
  "lighting needs rebuild" warning. Virtual shadow maps are on, AA is TSR (`r.AntiAliasingMethod=4`),
  and motion blur is off.
- Linux RHI: Vulkan SM6 only.

`DefaultGame.ini` only sets the project name and description. `DefaultInput.ini` is the template's
default.

**Level `ArmStage`** is generated by `ue_import_assets.py` from `Template_Default`. Its 19 actors
(per `import_report.json`) are:
- `Table` (top at z = 0, 0.8 × 0.8 × 0.02 m, centred at (0.15, 0)), four `TableLeg_*`, and the
  template `Floor` moved down 0.75 m;
- `Cube`: a 3 cm engine cube that is movable, tagged **`linkpose:cube`**, red, at the `scene.yaml`
  start pose;
- `PlaceTarget`: a thin green marker tagged `place_target`;
- `Cam_overview` (eye (0.62, 0.42, 0.38) m, FOV 50) and `Cam_closeup` (eye (0.48, 0, 0.17) m,
  FOV 55), tagged `overview` and `closeup`;
- `PPV_Lumen`: an unbound post-process volume that forces Lumen GI and reflections and sets motion
  blur to 0;
- the template's `DirectionalLight` and `SkyLight` (both set to Movable, sky light real-time
  capture), plus `SkyAtmosphere`, `ExponentialHeightFog`, `VolumetricCloud` and `SM_SkySphere`;
- one `ArmRenderBridge` (`SimArmGameMode::StartPlay` spawns one if it is missing) and `PlayerStart`.

All collision is off. No actor simulates physics.

**Game mode / overlay** (`SimArmGameMode.{h,cpp}`): `DefaultPawnClass = nullptr`, and the HUD is
`ASimArmHUD`. The bridge forces the view target to the camera whose tag matches `-Camera` for the
first 30 frames. The top-left overlay shows
`Unreal 5.8 = renderer only | physics = external, via link-pose-v1 UDP`, then
`source / seq / sim_time`, `udp:<port> <rate> pkt/s, last packet N s ago`, and the scene mode with
a one-line explanation. Errors (startup, missing meshes) appear in red.

**Launch arguments** (parsed in `AArmRenderBridge::ParseCommandLine`; `scripts/run_renderer.sh`
builds them):

| arg | meaning |
|---|---|
| `-SceneMode=matched\|render-only\|physics-only` | see §6. Unknown values log an error and fall back to `matched` |
| `-PosePort=15700` | UDP listen port |
| `-Camera=overview\|closeup` | which tagged `CameraActor` to view through |
| `-ShotDir=DIR` `-ShotSimTimes=0.5,3,…` | write `unreal_<mode>_tNN.NN.png` when packet `sim_time` crosses each value |
| `-ShotAfter=SEC` | one shot after SEC wall seconds |
| `-QuitAfter=SEC`, `-QuitAfterShots` | exit after a timeout, or 1.5 s after the last shot |
| `-StatusFile=PATH` | JSON status (default `ShotDir/unreal_status.json`): packets read and applied, links seen or unknown, objects drawn or not drawn, screenshots |

`run_renderer.sh` also adds `-ResX/-ResY` (default 1280x720) and `-windowed`, or, with
`--offscreen`, `-RenderOffscreen -unattended -ForceRes`. It refuses to start until `just build` and
`just assets` have produced the binary and the map.

## 6. Scene modes and the asset-correspondence problem

Physics and rendering each own a scene. `link-pose-v1` carries **poses only**: no geometry, and no
"this object exists" contract. Each side therefore decides on its own which objects exist. A
renderer draws a packet object only if its own level has an actor tagged `linkpose:<name>`
(`ArmRenderBridge.cpp:233` binds, `:352` applies).

| mode | Gazebo world (`03-gazebo/worlds/so101_pick_<mode>.sdf`) | Unreal (`BindSceneObjects`) | expected visible effect |
|---|---|---|---|
| `matched` | cube model with collision, visual and inertia | `Cube` bound to packet `cube` and moves with it | normal pick and place |
| `render-only` | **no cube** (`build_world.py:396`) | `Cube` kept but not bound, pinned static at the `scene.yaml` start pose | the jaws close **through** the cube and nothing is lifted: "visible but not touchable" |
| `physics-only` | cube exists (same world as `matched`) | `Cube` actor is **destroyed** at BeginPlay. Packet `cube` has no actor, so it is logged once as "not drawn" | the gripper stops on empty air and carries an invisible object: "touchable but not visible" |

Notes:
- In Gazebo, `matched` and `physics-only` are the same world (`launch_world.py` docstring). Only
  the renderer differs.
- Gazebo's arm has primitive collision boxes **only on the jaws** (`build_world.py` design notes,
  copied from 01-mujoco). The visual meshes never collide. This is a correspondence gap even in
  `matched`: what you see (STL meshes) is not what collides (boxes).
- The mode is not on the wire. Each side has to be launched with the same mode, and nothing
  enforces it. A mismatch produces mixed effects. For example, Gazebo `matched` with Unreal
  `render-only` shows a static visible cube while an invisible one gets carried away.

**Strategies for keeping two scenes consistent:**
1. **Duplicate the collision into physics** (what `matched` does): every object the renderer draws
   is also authored in the physics world from the same source (`common/scene.yaml` feeds both
   `build_world.py` and `ue_import_assets.py`). This is simple and keeps physics authoritative, but
   every renderer-side asset needs a hand-made or derived collision proxy, and the two copies drift
   unless they are generated from one source.
2. **Renderer-owned collision, queried by physics:** the renderer keeps query-only collision for
   its own detailed scene and answers questions about it. uav-world does this: `ground_query`
   (points and swept segments against `UAVScene` query collision) and `render-event-v1` collision
   events (GROUND / OBSTACLE / TARGET_CONTACT, with ACK and retry). It suits large scenery that
   physics never models, such as terrain and trees. The cost is that the renderer becomes
   collision-authoritative, so a protocol drift silently changes results. That is why uav-world
   refuses unknown schemas outright.
3. **Ignore it:** accept the mismatch for objects that never interact with the robot, such as
   decoration and background. `render-only` shows what that costs once an ignored object does
   interact.

Demo 04 implements strategy 1 (`matched`) and shows what goes wrong without it in the other two
modes. It does not implement strategy 2.

## 7. Comparison with the uav-world bridge

Reference: `~/projects/uav-world/unreal/UavWorld/Source/UavWorld/GazeboRenderBridge.{h,cpp}` (about
4.3k lines) and `~/projects/uav-world/docs/comm_protocol.md` (`render-protocol-v1`).

**Reused (the pattern, not the code):**
- An external process owns physics and truth poses. Unreal only applies poses.
- One self-contained JSON UDP datagram per snapshot. Each tick, the receiver drains the socket and
  keeps only the newest packet (compare uav `GazeboRenderBridge.cpp:1643` with SimArm
  `LinkPose.cpp:290`).
- A schema string in every packet, and loud handling of unknown schemas.
- The axis convention: uav maps ENU to Unreal as `(X=E, Y=−N, Z=U)` in cm, which is the same Y
  mirror as `ToUnreal`.
- One bridge actor per level, configured from command-line arguments (`PosePort=` and so on).

**Why `render-protocol-v1` could not carry the arm:**
- **It describes one camera body.** `cam` is a single `{p, f, u}` (position, forward, up) plus
  camera and airframe metadata. It has no notion of an articulated robot with N named links.
- **Its ground vehicles are flattened to a heading.** `veh` entries carry only `{p, f}`. Unreal
  takes the heading alone (`Heading.Z = 0`, uav `GazeboRenderBridge.cpp:2735-2769`) and snaps the
  vehicle to the landscape. Arm links need full 3D orientation; a wrist pitched 90° must not be
  flattened.
- Rotations travel as forward/up vectors so each renderer can build its own rotation. That works for
  a camera but is lossy and verbose for 8 links. `link-pose-v1` sends a quaternion per link and does
  the handedness flip once in `ToUnreal`.
- Most of the surface is UAV-specific: takeoff anchors and `pose_frame`, JPEG/JSON publication slots
  through `SceneCaptureComponent2D`, video recording, collision events, crash orbit. None of it
  applies here.

So demo 04 defines a deliberately minimal `link-pose-v1` (`links` + `objects`, keyed by URDF and
scene names) in `common/SPEC.md`, shared with demo 02's Bevy renderer. Both renderers need only the
URDF and the meshes.

## 8. How to run

Unreal recipes, run from the repo root with `just -f 04-gazebo-unreal/unreal/Justfile <recipe>` or
from inside that folder:

| recipe | what it does | GPU |
|---|---|---|
| `build` | `Build.sh SimArmEditor Linux Development`, log in `out/04-gazebo-unreal/build_editor.log` | no |
| `assets` | `stl_to_gltf.py` + headless import, bounds check, level build | no (`-nullrhi`) |
| `probe` | `-run=LinkPoseProbe -SelfTest -Recording=common/recordings/so101_pick.jsonl` | no |
| `probe-live [port=15791]` | replays the recording at 4× and lets the probe drain it like the renderer | no |
| `setup` | `build` + `assets` + `probe` | no |
| `run [mode] [camera] [port]` | windowed renderer for the live talk | yes |
| `shots [mode]` / `shots-all` | offscreen renderer + recording replay, PNGs in `out/04-gazebo-unreal/unreal_<mode>/` | yes |
| `replay [port]` | stand-in physics: loops the MuJoCo recording to UDP | no |
| `clean` | removes Binaries, Intermediate, Saved, DDC, Content, Robot | no |

Full Gazebo -> Unreal run (two terminals, **same mode in both**):

```bash
# terminal 1: physics (headless gz server + controller looping the trajectory + pose_publisher)
just -f 03-gazebo/Justfile serve render-only 127.0.0.1:15700
# terminal 2: renderer
just -f 04-gazebo-unreal/unreal/Justfile run render-only            # or: run matched closeup
```

The pieces can also be started separately: `just -f 03-gazebo/Justfile world <mode>`, then
`... control`, then `... publish-poses 127.0.0.1:15700`. `run-publish <mode>` also opens Gazebo's
own Ogre2 GUI next to Unreal, which is useful for showing both renderers side by side.

To get offscreen shots with real Gazebo instead of the recording, pass the sender command to the
script: `scripts/offscreen_shots.sh physics-only <gazebo publisher command...>`. It must send to
`127.0.0.1:$SIMARM_PORT` (default 15700).

GPU rule (root `Justfile`): never run Unreal and Isaac Sim at the same time (12 GB VRAM).

## 9. Status and known issues

**Built and verified headless** (CPU only, see `out/04-gazebo-unreal/`):
- `SimArmEditor` compiles (`build_editor.log`: "Result: Succeeded").
- Import: 13/13 meshes, worst bounds error about 5e-5 cm, level with 19 actors, no errors
  (`import_report.json`).
- Probe: 18/18 PASS (`probe_report.json`). It covers the conversion math, URDF (8 links, 17
  visuals), all meshes loading, the level contents (one bridge, one `linkpose:cube`, both
  cameras), 901 recorded packets with exact URDF link names, and live UDP (720 datagrams drained,
  179 applied, all 8 links covered).
- The Gazebo side (`pose_publisher.py`, the three scene worlds, `controller.py --publish`) is part
  of demo 03.

**Not yet verified at runtime:**
- No Unreal frame has been rendered yet, windowed or `-RenderOffscreen`, so Lumen output, camera
  framing, overlay, screenshot timing and the status file have not been checked.
  `out/04-gazebo-unreal/unreal_physics-only/` exists but is empty.
- Gazebo -> Unreal end to end has not been run. So far only the MuJoCo recording (`source: mujoco`)
  has reached the receiver.
- None of the three scene modes has been seen in Unreal. Their behaviour is inferred from the code
  in `BindSceneObjects`.

**Known gaps and issues:**
- The root `Justfile` delegates `just unreal <args>` to `cd 04-gazebo-unreal && just`, but there is
  no `04-gazebo-unreal/Justfile`. Only `04-gazebo-unreal/unreal/Justfile` exists. `just verify-all`
  also calls `just unreal verify`, and no `verify` recipe exists.
- The root `just compare` looks for `out/04-gazebo-unreal/matched/run.csv`, which nothing in 04 writes
  yet. The physics log would come from the Gazebo controller (`--csv`).
- The scene mode is not on the wire, so a mode mismatch between the two sides goes undetected (§6).
- In `render-only` the renderer's cube is static. If physics ever moves the arm into it, nothing
  happens on either side, which is intended.
- The README claims mesh bounds errors of "0.0000 cm". The report shows errors up to about 5e-5 cm,
  well inside the 0.05 cm tolerance.
- The SO-101 collision in Gazebo is jaw boxes only, so even `matched` does not have full
  visual-collision correspondence for the arm links.
