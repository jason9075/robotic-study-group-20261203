# Demo 04: Gazebo (DART) physics + Unreal Engine 5.8 rendering

**Status (2026-11-29, final):** built and verified end to end. This page describes the code as
committed in `331f54b` ("04-gazebo-unreal: Gazebo -> link-pose-v1 -> Unreal orchestration, three
scene modes verified") and `9e8d1fe` (root `just unreal` / `just compare` integration), with the
Gazebo side from `e8d3a97` (demo 03). Verified results are in `out/04-gazebo-unreal/`:
- Headless checks: `SimArmEditor` compiles, the mesh import and `ArmStage` level build succeed
  (13 meshes, bounds error < 1e-4 cm), and the CPU-only probe passes 18/18
  (`build_editor.log`, `import_report.json`, `probe_report.json`).
- Real Gazebo -> Unreal runs for all three scene modes, rendered offscreen with Lumen on an
  RTX 3080 Ti (`<mode>_t*.png`, `<mode>_closeup_t*.png`, `modes_grid.png`), each with the Gazebo
  physics log (`<mode>/run.csv`) and the renderer's own status (`<mode>/unreal_*/unreal_status.json`).
- A windowed live run on DISPLAY :0 (`render-only/live/`).
- Bonus: the same Unreal renderer driven by MuJoCo instead of Gazebo (`same_renderer_two_physics.png`).

---

## 1. Overview

Demo 04 is the second "renderer swap" in the talk. Physics is Gazebo Harmonic with DART, using the
same world, controller and SO-101 model as demo 03 (unchanged). Rendering is Unreal Engine 5.8 with
Lumen GI and reflections. The only link between the two is the `link-pose-v1` UDP stream defined in
`common/SPEC.md`.

Unreal does **no physics for the arm or the cube**. It has no physics bodies, and collision is off on
every mesh it spawns or touches (`ArmRenderBridge.cpp:205`, `:289`; `tools/ue_import_assets.py`
`spawn_box`). It parses the URDF itself only to learn which meshes belong to which link and where
they sit (`<visual>` origins and colours). It never sees the physics model. Gazebo's GUI is not used
in this demo: `04-gazebo-unreal/scripts/run_demo.sh` starts Gazebo as a headless server through
demo 03's `controller.py --launch headless --publish ...`, on its own transport partition
`GZ_PARTITION=so101_04`.

## 2. Architecture

```
 PHYSICS (03-gazebo code, headless)                    RENDERING (04-gazebo-unreal/unreal/SimArm)
 ┌──────────────────────────────────────┐              ┌───────────────────────────────────────────────┐
 │ gz sim server, world so101_pick_<mode>│              │ UnrealEditor -game  /Game/SimArm/Maps/ArmStage │
 │  DART 2 ms step, JointPositionCtrl    │              │                                               │
 │  SceneBroadcaster -> /world/so101_pick│              │ AArmRenderBridge::Tick  (TG_PrePhysics)        │
 │                     /pose/info ~55 Hz │              │  1 FLinkPoseReceiver::Drain()                  │
 │            │                          │              │      read every queued datagram,               │
 │            ▼                          │  UDP JSON    │      keep only the newest   (LinkPose.cpp:290) │
 │ pose_publisher.py (PosePublisher)     │ link-pose-v1 │  2 FLinkPosePacket::Parse, schema check        │
 │  scene/info -> id -> link name map    │ ───────────▶ │  3 ApplyPacket            (ArmRenderBridge:343)│
 │  link pose = model pose ∘ link pose   │ 127.0.0.1:   │     links[name] -> Link_<name> SceneComponent  │
 │  objects = non-static models (cube)   │ 15700 live / │        SetWorldTransform(ToUnreal(p, q))       │
 │  one datagram per pose/info message   │ 15704 verify │        └ Vis_<link>_<i>_<mesh> StaticMesh      │
 └──────────────────────────────────────┘              │          (relative = ToUnreal(visual origin))  │
   started by controller.py --publish                  │     objects[name] -> actor tagged linkpose:name│
   (GZ_PARTITION=so101_04)                             │  4 overlay HUD, sim_time-keyed screenshots,    │
                                                       │    unreal_status.json                          │
            both launched, in this order, by           │ view: fixed CameraActor (tag overview|closeup) │
            04-gazebo-unreal/scripts/run_demo.sh       │ windowed, or -RenderOffscreen for shots        │
                                                       └───────────────────────────────────────────────┘
```

- **Orchestration:** `scripts/run_demo.sh live|verify <mode> <camera>` starts Unreal first and waits
  until its log shows `ArmRenderBridge: mode=` (cold start about 25 s), then starts Gazebo. The same
  `<mode>` goes to both sides (`--scene` for the controller, `--mode` for the renderer). `live` loops
  the trajectory with a window and stops everything when the window is closed. `verify` renders
  offscreen, waits `WARMUP` (8 s) for shader warm-up, runs **one** 15 s Gazebo pass (RTF about 0.98)
  that writes `<mode>/run.csv`, and Unreal quits after its last shot. Cleanup sends SIGINT, then
  kills any `gz sim` left on partition `so101_04` only.
- **Sender:** `03-gazebo/scripts/pose_publisher.py`. It subscribes to `gz.msgs.Pose_V` on
  `/world/so101_pick/pose/info` and resolves entity ids to link and model names through the
  `/world/so101_pick/scene/info` service, refreshing the map when entities change. It composes each
  link's model-relative pose with the model pose, so every link pose is in world. It sends `links`
  (all SO-101 URDF links) and `objects` (dynamic models only; `table`, `place_target`, `cameras` and
  `ground_plane` are skipped; `cube` gets `size`). `source` is `"gazebo-dart"`. It runs in-process
  with the controller (`controller.py --publish HOST:PORT`, `controller.py:322-327`) or standalone.
- **Receiver:** `SimArm/Source/SimArm/LinkPose.{h,cpp}` holds the actor-independent code (socket,
  parser, URDF, `ToUnreal`). The same code runs inside the probe commandlet.
  `ArmRenderBridge.{h,cpp}` is the per-frame actor. The socket is non-blocking and reusable, bound
  to `<PosePort>` with a 1 MB receive buffer (`LinkPose.cpp:266-271`).
- **Newest packet wins:** each datagram is a complete state, so the renderer never replays a
  backlog. Packets with an unknown schema are logged loudly (every 120th) and ignored. Link names
  that are not in the URDF are logged once and ignored. In the matched verify run Unreal read 1078
  datagrams and applied 874 (`matched/unreal_overview/unreal_status.json`); the rest were superseded
  within the same frame.
- **Before the first packet**, `ApplyZeroPose()` (`ArmRenderBridge.cpp:223`) puts the arm at
  all-joints-zero, computed from the URDF joint origins (`FUrdfModel::ZeroPoseRH`, `LinkPose.cpp:204`).
- **Capture:** this demo has no `SceneCaptureComponent2D`. The player controller views a fixed
  `CameraActor` (no pawn, `SimArmGameMode.cpp:12`). Screenshots go through `FScreenshotRequest`
  with the HUD included. They fire when the packet `sim_time` crosses a requested value
  (`ArmRenderBridge.cpp:437-446`), so frames from different engines can be compared at the same
  physics time. A shot therefore lands up to one packet after the requested time (the 8.2 s shots
  show `sim_time: 8.210 s`). For headless use, launch with `-RenderOffscreen`; `FScreenshotRequest`
  writes PNGs correctly in that mode.

## 3. Asset pipeline

The two steps are run by `unreal/scripts/import_assets.sh` (`just -f unreal/Justfile assets`), both
headless and CPU only:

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
   - adds the sim2real dressing (`tools/ue_dressing.py`, from `Robot/dressing_plan.json` written by
     `tools/prep_dressing.py`; §6 "sim2real dressing"), skipped if `assets/props/` is missing;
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
(`ArmRenderBridge.cpp:168`) creates one movable `USceneComponent` per link with absolute
location and rotation. Under it, it creates one `UStaticMeshComponent` per visual, whose relative
transform is `ToUnreal(origin_xyz, origin_rot)` (`:208`). Materials are dynamic instances of
`/Engine/BasicShapes/BasicShapeMaterial` with the URDF colour. The URDF has 8 links and 17 visuals,
which share 13 distinct meshes (`unreal_status.json`: `visuals_built 17`, `meshes_missing 0`).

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

**Checked by** `-run=LinkPoseProbe -SelfTest` (`SelfTest`, `LinkPoseProbeCommandlet.cpp:50`):
`(0.2, 0.1, 0.015) m → (20, −10, 1.5) cm`; a right-handed yaw of +90° turns +X to physics +Y, which
is Unreal −Y; pitch +90° turns +Z to +X in both frames; the composition identity holds over 1000
random pairs (worst error 8.4e-14); and a mesh vertex taken through link∘visual lands on the
mirrored physics point (7.95e-14 cm). The import script's `to_ue()` in `ue_import_assets.py` is the
Python twin of `ToUnreal`. It is used for level placement (positions only).

## 5. Unreal project configuration

**Project:** `SimArm/SimArm.uproject`, with `EngineAssociation 5.8` and one runtime module
`SimArm`. Engine lookup goes `UE_ROOT` -> `~/Downloads/UnrealEngine` -> `/opt/UnrealEngine`
(`unreal/scripts/engine_env.sh`).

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
- `PlaceTarget`: a thin green marker tagged `place_target` (the bare look; with the dressing it is
  tagged `bare` and replaced by four `TargetTape_*` strips, a green masking-tape outline around the
  target sized and coloured like 02 Bevy's: centre-line half-size (cube + 16 mm) / 2, 6 mm wide);
- `Cam_overview` (eye (0.62, 0.42, 0.38) m, FOV 50) and `Cam_closeup` (eye (0.48, 0, 0.17) m,
  FOV 55), tagged `overview` and `closeup`. The overview camera looks from the +y side, Gazebo's
  Ogre2 overview from −y, so the Unreal shots look left-right swapped compared with
  `out/03-gazebo/*.png`. That is camera placement, not a mirroring bug (the probe checks the
  conversion);
- `PPV_Lumen`: an unbound post-process volume that forces Lumen GI and reflections and sets motion
  blur to 0;
- the template's `DirectionalLight` and `SkyLight` (both set to Movable, sky light real-time
  capture), plus `SkyAtmosphere`, `ExponentialHeightFog`, `VolumetricCloud` and `SM_SkySphere`;
- one `ArmRenderBridge` (`SimArmGameMode::StartPlay` spawns one if it is missing) and `PlayerStart`.

All collision is off. No actor simulates physics.

**Game mode / overlay** (`SimArmGameMode.{h,cpp}`): `DefaultPawnClass = nullptr`, and the HUD is
`ASimArmHUD`. The bridge forces the view target to the camera whose tag matches `-Camera` for the
first 30 frames. The top-left overlay (visible in every screenshot) shows
`Unreal 5.8 = renderer only | physics = external, via link-pose-v1 UDP`, then
`source / seq / sim_time`, `udp:<port> <rate> pkt/s, last packet N s ago` (56 pkt/s with Gazebo,
60 with MuJoCo), and the scene mode with a one-line explanation (for example
`render-only - cube only in Unreal (visible, not touchable)`). Errors (startup, missing meshes)
appear in red.

**Launch arguments** (parsed in `AArmRenderBridge::ParseCommandLine`, `ArmRenderBridge.cpp:75`;
`unreal/scripts/run_renderer.sh` builds them):

| arg | meaning |
|---|---|
| `-SceneMode=matched\|render-only\|physics-only` | see §6. Unknown values log an error and fall back to `matched` |
| `-PosePort=15700` | UDP listen port |
| `-Camera=overview\|closeup` | which tagged `CameraActor` to view through |
| `-ShotDir=DIR` `-ShotSimTimes=2.6,5.7,…` | write `unreal_<mode>_tNN.NN.png` when packet `sim_time` crosses each value |
| `-ShotAfter=SEC` | one shot after SEC wall seconds |
| `-QuitAfter=SEC`, `-QuitAfterShots` | exit after a timeout, or 1.5 s after the last shot |
| `-StatusFile=PATH` | JSON status (default `ShotDir/unreal_status.json`): packets read and applied, links seen or unknown, objects drawn or not drawn, screenshots |

Two bugs surfaced on the first real GPU run and were fixed in `331f54b`: `-ShotSimTimes` kept only
the first value because `FParse::Value` stops at a comma by default (now
`bShouldStopOnSeparator=false`, `ArmRenderBridge.cpp:96`), and `-QuitAfter` fired early because it
summed `DeltaSeconds`, whose first value includes the whole map-load and shader warm-up hitch (now
wall clock since the first tick, `:298-305`).

`run_renderer.sh` also adds `-ResX/-ResY` (default 1280x720) and `-windowed`, or, with
`--offscreen`, `-RenderOffscreen -unattended -ForceRes`. It refuses to start until `just build` and
`just assets` have produced the binary and the map.

## 6. Scene modes and the asset-correspondence problem

Physics and rendering each own a scene. `link-pose-v1` carries **poses only**: no geometry, and no
"this object exists" contract. Each side therefore decides on its own which objects exist. A
renderer draws a packet object only if its own level has an actor tagged `linkpose:<name>`
(`BindSceneObjects`, `ArmRenderBridge.cpp:234`, binds; `ApplyPacket`, `:360-377`, applies or logs
"not drawn").

| mode | Gazebo world (`03-gazebo/worlds/so101_pick_<mode>.sdf`) | Unreal (`BindSceneObjects`) | visible effect (Unreal) |
|---|---|---|---|
| `matched` | cube model with collision, visual and inertia | `Cube` bound to packet `cube` and moves with it | normal pick and place |
| `render-only` | **no cube** (`build_world.py:401`) | `Cube` kept but not bound, pinned static at the `scene.yaml` start pose (`:284`) | the jaws close **through** the cube and nothing is lifted: "visible but not touchable" |
| `physics-only` | cube exists (same world as `matched`) | `Cube` actor is **destroyed** at BeginPlay (`:278`). Packet `cube` has no actor, so it is logged once as "not drawn" | the gripper stops half open on empty air and carries an invisible object: "touchable but not visible" |

**Evidence, per mode** (`just verify-all`; numbers from `<mode>/run.csv` via
`scripts/summarize.py` → `out/04-gazebo-unreal/summary.json`, and from
`<mode>/unreal_overview/unreal_status.json`):

| mode | Gazebo `run.csv` (1501 rows each) | Unreal status | shots |
|---|---|---|---|
| `matched` | gripper held at 0.193-0.205 rad (blocked by the cube), cube z 0.0702 m at 8.2 s, max 0.0703 m, placed 0.35 mm from target: `placed: true` | `objects_drawn: ["cube"]`, `last_source: gazebo-dart`, 874 packets applied | `matched_t08.20.png`: cube in the jaws during the carry |
| `render-only` | gripper at −0.150 rad, the commanded value, through the whole hold; cube columns all `nan` (`gazebo_has_cube: false`) | `objects_drawn: []`, `objects_not_drawn: []` (no cube in the packets) | `render-only_closeup_t05.70.png`: jaws inside the cube; `render-only_t08.20.png`: cube left on the table |
| `physics-only` | **byte-identical** to `matched/run.csv` (`cmp`): gripper 0.193-0.205 rad, cube lifted to 0.0703 m, placed 0.35 mm | `objects_drawn: []`, `objects_not_drawn: ["cube"]` | `physics-only_t08.20.png`: half-open jaws carrying nothing |

`modes_grid.png` puts the three modes side by side (closeup at 5.7 s, overview at 8.2 s). Every mode
also has overview shots at 2.6, 5.7, 11.8 and 14.9 s.

The talking point is in the CSVs. The `physics-only` log is identical to `matched`: physics neither
knows nor cares what the renderer drew, so the invisible cube shows up in no physics log. The
reverse holds for `render-only`: Unreal's cube appears in no log at all, and the physics CSV only
shows a gripper closing all the way. This class of bug is caught only by looking at the picture
**and** the log together.

Notes:
- In Gazebo, `matched` and `physics-only` are the same world (`launch_world.py` docstring). Only
  the renderer differs.
- Gazebo's arm has primitive collision boxes **only on the jaws** (`build_world.py` design notes,
  copied from 01-mujoco, with the moving pad twisted 0.2 rad). The visual meshes never collide. This
  is a correspondence gap even in `matched`: what you see (STL meshes) is not what collides (boxes).
- The mode is not on the wire. `run_demo.sh` passes the same mode to both sides, but nothing checks
  it when the halves are started separately. A mismatch produces mixed effects. For example, Gazebo
  `matched` with Unreal `render-only` shows a static visible cube while an invisible one gets
  carried away.

**Strategies for keeping two scenes consistent:**
1. **Duplicate the collision into physics** (what `matched` does): every object the renderer draws
   is also authored in the physics world from the same source (`common/scene.yaml` feeds both
   `build_world.py` and `ue_import_assets.py`). This is simple and keeps physics authoritative and
   replayable, but every renderer-side asset needs a hand-made or derived collision proxy, and the
   two copies drift unless they are generated from one source. Isaac Sim / USD folds the two copies
   into one file: the same prim carries both the visual and the collision.
2. **Renderer-owned collision, queried by physics:** the renderer keeps query-only collision for
   its own detailed scene and answers questions about it. uav-world does this: `ground_query`
   (points and swept segments against `UAVScene` query collision) and `render-event-v1` collision
   events (GROUND / OBSTACLE / TARGET_CONTACT, with ACK and retry). It suits large scenery that
   physics never models, such as terrain and trees. The cost is that the renderer becomes
   collision-authoritative and must be online, so the physics run can no longer be replayed on its
   own, and a protocol drift silently changes results. That is why uav-world refuses unknown schemas
   outright.
3. **Ignore it:** accept the mismatch for objects that never interact with the robot, such as
   decoration and background (render-only), or invisible debug triggers (physics-only). The point
   is to decide deliberately. `render-only` shows what that costs once an ignored object does
   interact.

Demo 04 implements strategy 1 (`matched`) and shows what goes wrong without it in the other two
modes. It does not implement strategy 2. It makes the strategy-3 decision visible:
`unreal_status.json` lists every packet object without a matching actor under `objects_not_drawn`.

### sim2real dressing: strategy 3, on purpose

`dressing=sim2real` (default once the assets are imported; `dressing=bare` for the plain stage) adds
render-side set dressing from `common/scene.yaml` `dressing:` (`common/SPEC.md`, "Dressing (sim2real)"):
8 tabletop props (YCB scans, CC BY 4.0; Poly Haven models, CC0), an oak PBR desk, the
`university_workshop` HDRI as sky light and backdrop, a 2000 lux key light, a red-painted wooden cube
material, and the shared webcam camera `real`. The props exist **only in Unreal**: the Gazebo world
is generated from the same `scene.yaml` but `build_world.py` ignores `dressing:`, so they are never in
the packets and never collide. This is strategy 3 decided deliberately, and the HUD says so
(`dressing: sim2real - 8 props + HDRI, Unreal-only (Gazebo never sees them)` /
`asset correspondence: purely visual, out of reach -> deliberately ignored by physics`).
The condition that makes "ignore" safe is reach: every footprint lies beyond 0.45 m from the base or
behind x = -0.12 m (`dressing.keepout`, checked by `just props-layout` against the swept arm meshes
of the recorded trajectory; closest prop 11.7 cm away). `render-only` is the counter-example where
the ignored object is within reach. 05 (Isaac) owns both engines and may give the same props static
colliders; 04 cannot without strategy 1.

Implementation (details in `unreal/README.md`): `tools/prep_dressing.py` resolves which asset files
exist into `Robot/dressing_plan.json` and calibrates the HDRI (scaled so its desk irradiance is half
the key light's) and the manual exposure (EV100 = log2(desk lux / 2.5) ≈ 10.1);
`tools/ue_dressing.py` imports and places everything, tagging it `dressing` and the bare actors it
replaces `bare`; `AArmRenderBridge::ApplyDressing()` keeps one set at runtime. Without
`assets/props/` the level stays bare and the renderer prints one fallback line.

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

**Demo recipes** (`04-gazebo-unreal/Justfile`): `just -f 04-gazebo-unreal/Justfile <recipe>`, or
`just unreal <recipe>` from the repo root. The root recipe treats an empty argument list, a mode
(`matched|render-only|physics-only`, also `scene=<mode>`), a camera (`overview|closeup|real`), a
dressing (`sim2real|bare`, also `dressing=<d>`) or `hud=on|off` as `run`, and passes any other word
through as a 04 recipe. `run` and `verify` take these words in any order.

| recipe | what it does | GPU |
|---|---|---|
| `setup` | `03-gazebo setup` + `unreal/Justfile setup` (build, import, probe; about 6 min) | no |
| `run [scene] [camera] [dressing] [hud=off]` | **live talk**: Unreal window first, then headless Gazebo + controller (loops) + pose publisher. Close the window to stop | yes |
| `verify [scene] [camera] [dressing] [hud=off]` | Unreal offscreen + one Gazebo run → `<mode>_[<camera>_][bare_]tXX.XX.png`, `<mode>/run.csv` (not for closeup), `<mode>/summary.json` | yes |
| `sim2real-shots [t=8.2]` | four `verify` runs → `sim2real/{render-only_real,overview,bare_real,matched_real}.png` + `bare_vs_sim2real.png` (ffmpeg hstack); the last (dressed matched, camera real) leaves `matched/run.csv` | yes |
| `verify-all` | the three modes × overview (5 shots + run.csv) and closeup (5.7 s, 8.2 s), then `summarize.py`; about 5 min | yes |
| `summary` | `scripts/summarize.py` → `out/04-gazebo-unreal/summary.json` | no |
| `mujoco [scene]` | **bonus**: the same Unreal renderer, windowed, driven by `01-mujoco/run.py --publish 127.0.0.1:15700 --loop --no-render` (`--no-cube` for render-only) | yes |
| `mujoco-shots` | bonus, offscreen: MuJoCo → Unreal on port 15705 → `mujoco_bonus/`, copies `mujoco_matched_t08.20.png` | yes |
| `stop` | kills a leftover Unreal SimArm and any `gz sim` on `GZ_PARTITION=so101_04` | no |

```bash
just unreal                       # live: matched, overview camera
just unreal render-only closeup   # or: just unreal scene=render-only
just unreal real                  # shared webcam viewpoint, dressed; add bare for the plain stage
just unreal verify physics-only   # headless check of one mode
just unreal verify-all            # all three modes (also part of the root `just verify-all`)
just unreal mujoco                # bonus: same renderer, MuJoCo physics
```

`run_demo.sh` environment knobs: `SHOTS` (default `2.6,5.7,8.2,11.8,14.9`), `PORT` (15700 live,
15704 verify), `GZ_PARTITION` (default `so101_04`), `WARMUP`, `SIMARM_TIMEOUT`, and for an
unattended test of the windowed path `SHOT_AFTER` / `QUIT_AFTER`.

**Unreal-only recipes** (`04-gazebo-unreal/unreal/Justfile`, run with
`just -f 04-gazebo-unreal/unreal/Justfile <recipe>`):

| recipe | what it does | GPU |
|---|---|---|
| `build` | `Build.sh SimArmEditor Linux Development`, log in `out/04-gazebo-unreal/build_editor.log` | no |
| `assets` | `stl_to_gltf.py` + `prep_dressing.py` + headless import, bounds check, level build incl. sim2real dressing | no (`-nullrhi`, but take the GPU lock) |
| `probe` | `-run=LinkPoseProbe -SelfTest -Recording=common/recordings/so101_pick.jsonl` | no |
| `probe-live [port=15791]` | replays the recording at 4× and lets the probe drain it like the renderer | no |
| `setup` | `build` + `assets` + `probe` | no |
| `run [mode] [camera] [port] [dressing]` | windowed renderer only, waiting for packets from any sender | yes |
| `shots [mode]` / `shots-all` | offscreen renderer + recording replay, PNGs in `out/04-gazebo-unreal/unreal_<mode>/` | yes |
| `replay [port]` | stand-in physics: loops the MuJoCo recording to UDP | no |
| `clean` | removes Binaries, Intermediate, Saved, DDC, Content, Robot | no |

The halves can still be started by hand (use the **same mode in both**):
`just -f 03-gazebo/Justfile serve render-only 127.0.0.1:15700` in one terminal and
`just -f 04-gazebo-unreal/unreal/Justfile run render-only` in another. `serve` uses demo 03's
partition `so101`. `just -f 03-gazebo/Justfile run-publish <mode>` also opens Gazebo's own Ogre2 GUI
next to Unreal, which is useful for showing both renderers side by side.

GPU rule (root `Justfile`): never run Unreal and Isaac Sim at the same time (12 GB VRAM).

## 9. Results and known issues

**Verified** (all in `out/04-gazebo-unreal/`):
- Build and headless checks: `build_editor.log` ("Result: Succeeded"); `import_report.json`
  (13/13 meshes, worst bounds error about 5e-5 cm, 19-actor level, no errors); `probe_report.json`
  (18/18 PASS: conversion math, URDF with 8 links and 17 visuals, all meshes, level contents, 901
  recorded packets with exact URDF link names, live UDP with 720 datagrams drained and 179 applied).
- Gazebo -> Unreal, three modes (§6): `matched/`, `render-only/`, `physics-only/` each hold
  `run.csv`, `summary.json`, `controller_{overview,closeup}.log` and
  `unreal_{overview,closeup}/{renderer.log,unreal_status.json}`. All three status files show
  `last_source: gazebo-dart`, all 8 URDF links seen, `links_unknown: []`, `bad_schema_packets: 0`,
  `meshes_missing: 0`. The Gazebo runs ran at RTF 0.98 (`controller_*.log`).
- Windowed live run on DISPLAY :0: `render-only/live/unreal_render-only_after35s.png` (shot 35 s
  after Unreal started ticking, during the second trajectory loop) and its `unreal_status.json`
  (1893 packets applied, last `sim_time` 30.0 s). It exited without leftover processes.
- The physics log of the matched run is a valid SPEC log: the root `just compare` uses
  `matched/run.csv` as "04 DART->Unreal" in `out/compare/summary.md` (0.3 mm, max lift 0.070 m,
  PASS).

**sim2real dressing** (`just unreal sim2real-shots`, `out/04-gazebo-unreal/sim2real/`):
`matched_real.png`, `render-only_real.png`, `overview.png`, `bare_real.png`, `bare_vs_sim2real.png`
(sim_time 8.2 s, Gazebo physics). The dressed `matched` run's `run.csv` places the cube 0.35 mm from
the target (lift 0.0703 m), identical to the bare runs: the dressing never reaches physics. The import
puts all 8 props within 0.001 cm of their `meta.json` bounds. With `assets/props/` missing the level
is built bare and the renderer prints one fallback line (tested).

**Why the 04 arm is a little ahead of 02/05 at the same t.** In `out/sim2real/renderers_side_by_side.png`
the Unreal arm is visibly further along the carry than Bevy's and Isaac's. This is servo physics,
not a clock offset. Checked on 2026-11-29:
- The time plumbing is exact: the Gazebo run starts at `t0_sim 0.0`, the shot fires on the packet
  with `sim_time 8.210`, and the same Unreal build driven by the MuJoCo recording renders the arm
  exactly where Bevy does (link origins projected through the `real` camera land on both images).
- `run.csv` at t = 8.2 s: shoulder_pan 0.0644 rad (04) vs 0.0404 (01 MuJoCo) and 0.0412 (05 PhysX),
  wrist_roll 0.1131 vs 0.0911 / 0.0921. The trajectory's own value is 0.0644, so Gazebo is on the
  reference. A least-squares time shift over the carry (7.3-8.9 s) gives 0 ms lag for 04 and
  38 ms (pan) / 35 ms (roll) for 01, 37 / 33 ms for 05: MuJoCo's and PhysX's PD position servos
  trail a ramp by about kv/kp, while Gazebo's `use_velocity_commands` servo follows it exactly
  (03 README: tracking error <= 0.15 deg). At the 0.64 rad/s carry speed that is 1.4 deg of pan.
- Changing it would change 04's physics (or fudge the shot time), so it stays. The side-by-side
  caption states it.

**Bonus: same Unreal renderer, MuJoCo physics.** `just unreal mujoco` (windowed) or
`just unreal mujoco-shots` (offscreen) replaces the physics process with
`01-mujoco/run.py --publish` and changes nothing in Unreal. `out/04-gazebo-unreal/same_renderer_two_physics.png`
shows both at the carry: left `source: gazebo-dart, sim_time 8.210 s, 56 pkt/s`, right
`source: mujoco, sim_time 8.200 s, 60 pkt/s`. The two frames are nearly identical, cube in the jaws
over the target. `mujoco_matched_t08.20.png` and `mujoco_bonus/unreal_matched/unreal_status.json`
(`last_source: mujoco`, `objects_drawn: ["cube"]`) are the offscreen output. The protocol decouples
physics from rendering in both directions: demo 02 swaps the renderer under MuJoCo, and this swaps
the physics under Unreal.

**Known gaps and issues:**
- sim2real: no cube edge bevel; manual exposure instead of `auto` (histogram auto exposure was about
  4 stops over in offscreen shots); no floor geometry under the desk with the HDRI (its own floor is
  the backdrop), so the legs cast no floor shadows.
- The scene mode is not on the wire, so a mode mismatch between separately started halves goes
  undetected (§6).
- In `render-only` the renderer's cube is static. If physics ever moves the arm into it, nothing
  happens on either side, which is intended.
- The SO-101 collision in Gazebo is jaw boxes only, so even `matched` does not have full
  visual-collision correspondence for the arm links.
- `same_renderer_two_physics.png` is not produced by any recipe. It was composed by hand from
  `matched_t08.20.png` and an earlier MuJoCo shot (its right panel is seq 1393, while the current
  `mujoco_matched_t08.20.png` is newer). `just mujoco-shots` regenerates only the right-hand image.
- Shots fire on a `sim_time` crossing, so they land up to one packet late (8.210 s for 8.2 s).
- At the same trajectory time the arm is about 38 ms ahead of 01/02/05 (ideal velocity servo vs PD
  servos), see "Why the 04 arm is a little ahead" above.
- `verify` writes `run.csv` for the overview and real cameras; the closeup runs log to
  `controller_closeup.log` only.
- The controller is demo 03 code, so its gz server log goes to `out/03-gazebo/gz_headless.log` and
  overwrites demo 03's.
- `04-gazebo-unreal/unreal/README.md` claims mesh bounds errors of "0.0000 cm". The report shows
  errors up to about 5e-5 cm, well inside the 0.05 cm tolerance.
- Leftovers from earlier testing: `out/04-gazebo-unreal/unreal_physics-only/` is empty, and
  `unreal_matched/` holds one shot from a recording replay (`source: mujoco`, port 15791), not a
  Gazebo run. Only `render-only` has a live-window screenshot.
