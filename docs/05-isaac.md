# Demo 05: Isaac Sim (PhysX physics + RTX rendering)

Talk theme: *physics decides how the world moves, rendering decides how it looks.* Demo 05 is the
one demo where both engines live in the same process, so the separation is something the code has to
keep, not something the architecture gives you for free.

Sources: `05-isaac/run.py`, `05-isaac/scripts/import_urdf.py`, `05-isaac/scripts/check_run.py`,
`05-isaac/scripts/isaac-python.sh`, `05-isaac/Justfile`, `05-isaac/README.md`, `common/SPEC.md`,
`common/scene.yaml`, `common/trajectory.yaml`, `out/05-isaac/`.

> Version note: the installed build is **Isaac Sim 6.2.0-rc.14** (release candidate), not 6.0 GA
> (`out/05-isaac/result.json` `"engine"`, `05-isaac/README.md` "Known limitations"). Only 6.x APIs are used
> (`isaacsim.core.experimental.prims`, `SimulationManager`, `RenderingManager`); no `omni.isaac.*`.

---

## 1. Overview

| Concern | Engine | What it owns |
|---|---|---|
| Physics | **NVIDIA PhysX** (CPU, TGS solver, 500 Hz) | articulation drives, contacts, friction, rigid-body motion |
| Rendering | **RTX** in "RaytracedLighting" (real-time) mode | lights, materials, cameras, tonemapping, screenshots / frames |
| Shared | **USD stage** | one scene description both read: prims carry physics schemas (`UsdPhysics`, `PhysxSchema`) and render schemas (`UsdLux`, `UsdShade`, `UsdGeom.Camera`) side by side |

Both run inside Omniverse Kit, launched by `SimulationApp` (`05-isaac/run.py:54`). At run time the
link between them is **Fabric** (Kit's runtime scene cache): PhysX writes body poses into Fabric each
step and RTX reads poses from Fabric to draw (`05-isaac/run.py:402-405`). The USD layer is only the
initial state; it is not rewritten during simulation.

Isaac Sim 6 also ships the Newton physics backend; this demo pins PhysX via Kit args
(`05-isaac/run.py:60-64`) and double-checks at run time (`05-isaac/run.py:399-401`). The imported
USD indeed contains `Newton*API` schemas alongside the `Physics*` ones, but only the `physx`
variant is selected (`05-isaac/run.py:311-313`).

## 2. Architecture

```text
 scripts/isaac-python.sh  ($ISAACSIM_ROOT/python.sh, EULA accepted, no user site-packages)
          |
          v
 SimulationApp({headless, 1280x720, renderer="RaytracedLighting", physx forced})   run.py:54
          |
          v
 build_stage()  -> USD stage /World                                                  run.py:228
   |  PhysicsScene (gravity, 500 Hz, TGS, CPU, MBP)        <- physics
   |  table (box collider) / cube (rigid body 0.05 kg)     <- physics + look
   |  /World/so101  -> reference model/so101/...usda, variant Physics=physx
   |     - imported STL convex hulls deactivated, 4 jaw box pads added               <- physics
   |     - joint drives (kp, kd, maxForce, armature)                                 <- physics
   |  Dome / Distant / Sphere lights, UsdPreviewSurface looks, floor, legs, target   <- render only
   |  cam_overview, cam_closeup                                                      <- render only
          |
          +---------------------------+------------------------------------------+
          v                           v                                          v
  PhysX scene (2 ms step)      Fabric (runtime poses)  ---------------->  RTX render products
  SimulationManager.step()     PhysX writes, RTX reads                    RenderingManager.render()
          |                                                                      |
          v                                                                      v
  every 10 ms: measured q + cube pose                        headless: 2 cameras -> rgb annotators
          |                                                    -> 7x2 screenshots, 10 fps frames, mp4
          v                                                  windowed: viewport @ ~62.5 Hz, real time
  out/05-isaac/run.csv, result.json                            -> windowed_viewport_03_carry.png
```

Main loop (`05-isaac/run.py:493-536`), per 2 ms step:
1. log at 100 Hz (`n % log_every == 0`) from `measure()` (`run.py:463`);
2. optionally render (headless capture or windowed viewport);
3. `robot.set_dof_position_targets(traj(t+dt))` then `SimulationManager.step(update_fabric=True)`
   (`run.py:535-536`).

Rendering never advances physics, and physics never waits on rendering (except the real-time sleep in
windowed mode, which only affects wall clock).

## 3. Model pipeline (URDF -> USD)

Script: `05-isaac/scripts/import_urdf.py` (recipe `just import`, auto-run by `just model` only if the
USD is missing, `05-isaac/Justfile:42-47`). Input `assets/so101/so101_new_calib.urdf` + STLs.

Importer: `isaacsim.asset.importer.urdf` (`URDFImporter`, `URDFImporterConfig`), headless app
(`import_urdf.py:17-25`). Settings (`import_urdf.py:41-48`):

| Setting | Value | Why |
|---|---|---|
| `fix_base` | `True` | arm bolted to the table (becomes `PhysicsFixedJoint "root_joint"`) |
| `merge_fixed_joints` | `False` | keep `gripper_frame_link` and every URDF link name as a prim name |
| `allow_self_collision` | `False` | |
| `joint_drive_type` | `"force"` | drives output torque (not acceleration) |
| `joint_target_type` | `"position"` | position-target PD drive |

Not configured: collision-from-visuals or convex decomposition. The importer emits each STL
collision as `physics:approximation = "convexHull"` (`model/.../payloads/instances.usda`, e.g.
line 46). Those hulls are **disabled at run time** and replaced with box jaw pads (section 4.4); the
importer itself knows nothing about jaw colliders. The script also strips the absolute repo path from
the generated `.usda` files (`import_urdf.py:52-56`).

Output layout (`05-isaac/model/so101/so101_new_calib/`, committed so the talk never re-imports):

```text
so101_new_calib.usda          # root: defaultPrim, Z-up, metres/kg; refs base.usda;
                              #   variantSet "Physics" = {mujoco, none, physics, physx}
payloads/
  base.usda                   # /Geometry hierarchy, prim names == URDF link names; STL parts are instanceable
  instances.usda              # /Instances: visual instances (material bound) + collision instances (convexHull)
  geometries.usd              # 5.8 MB mesh data
  materials.usda              # visual materials
  robot.usda                  # IsaacRobotAPI: robotJoints / robotLinks lists
  Physics/physics.usda        # mass/inertia/CoM per link, ArticulationRoot on base_link,
                              #   6 RevoluteJoints (DriveAPI:angular, type force, maxForce 10, limits in deg),
                              #   FixedJoints root_joint + gripper_frame_joint
  Physics/physx.usda          # sublayers physics.usda, adds PhysxJointAPI on the 6 joints
  Physics/mujoco.usda         # MuJoCo variant (unused here)
```

Importer drive defaults (`maxForce 10`, no stiffness) are overwritten at run time.

## 4. Physics configuration

All physics authoring happens in `build_stage()` and `main()` of `05-isaac/run.py`.

### 4.1 PhysicsScene (`run.py:238-250`)

| Parameter | Value | Ref |
|---|---|---|
| Gravity | direction from `scene.yaml` normalised, magnitude 9.81 (`[0,0,-9.81]`) | `run.py:240-243` |
| Timestep | `timeStepsPerSecond = 1/dt = 500` (dt from `scene.yaml` 0.002, override `--dt`) | `run.py:239,245` |
| Solver | `TGS` | `run.py:246` |
| GPU dynamics | off (`EnableGPUDynamics False`) + `SimulationManager.set_physics_sim_device("cpu")` | `run.py:247,399` |
| Broadphase | `MBP` | `run.py:248` |
| Stabilization / CCD | both off | `run.py:249-250` |
| Fabric | `SimulationManager.enable_fabric(True)` | `run.py:405` |
| Stage units | Z-up, metersPerUnit 1, kilogramsPerUnit 1 | `run.py:232-234` |

The measured dt is printed and recorded (`run.py:412-414`; `result.json` `"timestep_s": 0.002`).

Solver iterations are set per body, not on the scene: articulation 32 position / 4 velocity,
self-collisions off, sleep threshold 0 (`run.py:355-360`); cube likewise 32 / 4, sleep 0
(`run.py:297-300`).

### 4.2 Articulation drives (`run.py:97-105`, applied `run.py:362-380`)

PhysX drive law: `torque = kp*(q_target - q) + kd*(0 - qdot)`, clipped to `maxForce`
(`run.py:92`). Same SI gains as 01-mujoco so both engines use the same "servo"; kd = MuJoCo kv +
passive joint damping (README).

| Joint | kp [Nm/rad] | kd [Nm s/rad] | maxForce [Nm] | armature [kg m^2] |
|---|---|---|---|---|
| shoulder_pan | 120 | 4.5 | 6.0 | 0.03 |
| shoulder_lift | 150 | 5.5 | 6.0 | 0.03 |
| elbow_flex | 150 | 5.5 | 6.0 | 0.03 |
| wrist_flex | 80 | 2.8 | 4.0 | 0.02 |
| wrist_roll | 50 | 1.7 | 3.0 | 0.01 |
| gripper | 30 | 1.2 | **1.2** | 0.01 |

Details:
- `DriveAPI:angular`, type `force`; stiffness/damping multiplied by `pi/180` because USD angular
  drives are per **degree** (`run.py:367-371`); targets and joint state written in degrees.
- `PhysxJointAPI`: armature, joint friction 0, max joint velocity 600 deg/s (`run.py:374-377`).
- `JointStateAPI:angular` initialised to the first keyframe (`run.py:378-380`); `reset()` also sets
  positions, zero velocities and targets via the `Articulation` API (`run.py:453-457`).
- Gripper force limit 1.2 Nm (~14 N at the jaw): the trajectory commands -0.15 rad *through* the
  cube, the drive saturates and squeezes gently (`run.py:95-96`, `common/trajectory.yaml` header).

### 4.3 Contacts and materials

- `physics_material()` (`run.py:178-187`): `UsdPhysics.MaterialAPI` static = dynamic friction,
  restitution; `PhysxMaterialAPI` friction combine `average`, restitution combine `min`.
- Table: friction 1.0 (`scene.yaml`), restitution 0 (`run.py:267`); cube: friction 1.0, restitution
  0.0 (`run.py:304`); jaw pads: friction 1.0 (`run.py:336`). Bound with purpose `physics`
  (`run.py:209-214`), so the render look and the physics material are separate bindings on the
  same prim.
- Contact offset 2 mm, rest offset 0 on every authored collider (`run.py:114-115,201-203,301-303`).
  PhysX's default contact offset is far too large for a 3 cm cube (README).

### 4.4 Colliders

| Collider | Shape | Ref |
|---|---|---|
| Table | static box, top at z = 0, 0.80 x 0.80 x 0.02 m centred at (0.15, 0) | `run.py:266-270` |
| Cube | `UsdGeom.Cube` size 0.03, rigid body | `run.py:288-296` |
| Imported STL hulls | **deactivated** (instance prims carrying `CollisionAPI`, found via instance proxies; README reports 17) | `run.py:320-333` |
| Jaw pads | 2 boxes on `gripper_link` (`fixed_jaw_pad`, `fixed_jaw_tip`) + 2 on `moving_jaw_so101_v1_link`, sizes identical to 01-mujoco; moving-jaw boxes mapped from gripper frame into the jaw frame using the URDF `gripper` joint origin | `run.py:110-113,335-352` |

Why boxes: the fixed jaw is part of one printed piece whose convex hull fills the gap between the
jaws, so nothing could be grasped (`run.py:106-109`). Pads are `guide` purpose (invisible) unless
`--show-colliders` (`run.py:204-205,345`).

Visual-only (no `CollisionAPI`): floor, 4 table legs, green place-target marker (`run.py:272-283`).

### 4.5 Cube rigid body (`run.py:285-306`)

`RigidBodyAPI` + `CollisionAPI` + `MassAPI` mass 0.05 kg; start pose from `scene.yaml`
(0.20, 0.10, 0.015), identity orientation; inertia left to PhysX (computed from the box shape).

## 5. Rendering configuration

| Item | Setting | Ref |
|---|---|---|
| Render mode | `"RaytracedLighting"` = RTX real-time. Path tracing deliberately not used ("far too slow") | `run.py:58` |
| Anti-aliasing | `anti_aliasing: 3` | `run.py:59` |
| Resolution | 1280 x 720 default (`--width/--height`) | `run.py:45-46,56-57` |
| Tonemap | ACES (`/rtx/post/tonemap/op = 4`), film ISO 200 | `run.py:395-396` |
| Sampled direct lighting | enabled | `run.py:397` |
| Lights | Dome 250 (bluish), Distant "Sun" 1200 angle 1 deg rotated (40,15,30), Sphere "Key" 6000 r = 0.15 m at (0.6,-0.5,0.9) | `run.py:252-263` |
| Materials | `UsdPreviewSurface`; `scene.yaml` sRGB colours converted to linear | `run.py:163-175` |
| Cameras | `cam_overview` eye (0.78,-0.62,0.52) -> (0.13,0,0.10), 24 mm; `cam_closeup` eye (0.56,0,0.24) -> (0.17,0,0.03), 18 mm; aperture 20.955 mm, clip 0.01-100 m | `run.py:217-225,383-384` |

**Headless capture** (`run.py:419-436,443-451`): `omni.replicator.core` render product per camera
+ `rgb` annotator; 20 warm-up `RenderingManager.render()` calls (shader compile, light
accumulation); each capture renders 3 frames and writes PNG with a hand-rolled writer (Kit's Python
has no PIL, `run.py:150-159`). Captures: 7 named moments x 2 cameras (`SHOTS`, `run.py:87-88`) plus
an overview frame sequence at `--frames` fps (default 10), encoded with ffmpeg to
`so101_pick.mp4` at 960 px wide (`run.py:563-569`).

**Windowed** (`run.py:437-441,513-531`): viewport camera set to `cam_overview`; renders every 8th
physics step (16 ms sim, ~62.5 Hz), sleeping so sim time tracks wall time; one viewport capture at
t >= 8.1 s as evidence the window renders.

**Physics/render decoupling**: physics is fixed at 500 Hz regardless; render rate is 0 Hz
(`--no-render`), event-driven + 10 fps (headless) or ~62.5 Hz (windowed). The 100 Hz log is tied to
the physics step counter, never to frames.

## 6. Interfaces

- **Trajectory playback**: `Trajectory` (`run.py:119-126`) reads `common/trajectory.yaml` keyframes and
  linearly interpolates each joint with `np.interp`; held after the last keyframe for `--settle`
  (default 1 s), total 15 s. Targets for step n+1 are set before the step (`run.py:535`).
- **CSV logging**: SPEC header exactly (`run.py:85-86`), 100 Hz (`log_every = round(0.01/dt) = 5`,
  `run.py:473`), measured joint positions from `Articulation.get_dof_positions`, cube pose from
  `RigidPrim.get_world_poses` (`[w,x,y,z]`). Written to `run.csv.partial` then atomically renamed
  only if the pass completes (`run.py:483,540`). Only the first pass is logged in `--loop` mode.
- **result.json**: placement error, lift, yaw/tilt, success = xy error <= 10 mm and max z > target
  z + 2 cm (`run.py:573-599`), same rule as `scripts/check_run.py:30`.
- **link-pose-v1**: **not implemented** (README "Known limitations"; SPEC does not require it for 05). RTX is
  the in-process renderer, so no external pose stream is needed.

## 7. How to run

Requires Isaac Sim 6.x at `$ISAACSIM_ROOT` (default `~/isaacsim`; `ISAACSIM_PATH` also accepted).
Every Python call goes through `05-isaac/scripts/isaac-python.sh`, which sets
`OMNI_KIT_ACCEPT_EULA=YES`, `PYTHONNOUSERSITE=1` and execs `$ISAACSIM_ROOT/python.sh`. No `uv`.
Run as `just -f 05-isaac/Justfile <recipe>` or `cd 05-isaac && just <recipe>`. First launch compiles
shaders (1-2 min), later launches ~10 s.

| Group | Recipe | What it does | Justfile |
|---|---|---|---|
| Live talk | `run *flags` | windowed, real time, `--loop` forever; close window to stop | `:14` |
| | `colliders` | as `run` with `--show-colliders` (blue translucent jaw pads) | `:22` |
| | `once *flags` | windowed single pass: `run.csv` + `windowed_viewport_03_carry.png` | `:18` |
| Headless | `headless *flags` | `run.csv`, `result.json`, 14 screenshots, frames, mp4 | `:26` |
| | `physics-only` | `--headless --no-render`: `run.csv` only, no RTX frames | `:30` |
| | `verify` | `headless` then `check_run.py` PASS/FAIL | `:34` |
| | `check csv=...` | check an existing CSV | `:38` |
| Tooling | `model` / `import` | import URDF if missing / force re-import | `:42`, `:46` |
| | `compare` | overlay with 01-mujoco via `tools/compare.py` (uses 01's uv env) | `:50` |
| | `stop` | kill any leftover `05-isaac/run.py` process | `:54` |

Useful flags (`run.py:33-46`): `--dt`, `--settle`, `--frames`, `--no-cube`, `--passes N`, `--out`
(or `$OUTPUT_DIR`), `--csv`. `PROFILE=1` wraps `main()` in cProfile (`run.py:605-610`).

## 8. Outputs (`out/05-isaac/`)

| File | Producer |
|---|---|
| `run.csv` | every mode (1501 rows, t = 0.00 ... 15.00 s) |
| `result.json` | every completed first pass |
| `{00_home,01_grasp_pose,02_grasped,03_carry,04_placed,05_released,06_end}_{overview,closeup}.png` | headless |
| `frames/frame_<ms>.png` (151 frames at 10 fps), `so101_pick.mp4` | headless, needs ffmpeg |
| `windowed_viewport_03_carry.png` | windowed |
| `compare_mujoco_vs_isaac.png` | `just compare` |

Current `out/05-isaac/result.json` (Isaac Sim 6.2.0-rc.14 / physx):

```json
{ "timestep_s": 0.002,
  "cube_final_p": [0.20027, -0.09974, 0.015], "cube_final_q": [1.0, 0.0, -0.0, 0.0019],
  "target_p": [0.2, -0.1, 0.015], "err_xy_m": 0.00038, "dz_m": 0.0, "moved_m": 0.19974,
  "max_lift_z_m": 0.06873, "yaw_mod90_deg": 0.218, "tilt_deg": 0.0,
  "tolerance_m": 0.01, "success": true }
```

`run.csv` spot checks: at t = 5.80 s (grasped) gripper = 0.2005 rad, cube z = 0.0162 m; at
t = 8.10 s (carry) cube at (0.229, 0.004, 0.0687); final row t = 15.00 s cube at
(0.200267, -0.099736, 0.015000). xy error 0.38 mm against a 10 mm tolerance.

## 9. Tuning notes, known issues, talking points

**Talking points**
- **Renderer does not affect physics.** README reports `run.csv` byte-identical (`cmp`) across
  headless-with-RTX, headless `--no-render` and windowed runs. Physics state is a function of the
  2 ms step sequence only; RTX just reads Fabric.
- **Same scene file, two meanings.** One `/World/cube` prim has a physics material binding
  (`purpose physics`) and a render look binding; jaw pads are physics-only (`guide` purpose), floor
  and legs are render-only. `just colliders` makes "what physics sees" visible vs. the STL meshes.
- **Cost of real-time vs throughput** (README): physics only ~9 s wall for 15 s sim; headless with
  RTX screenshots + 151 frames ~22 s; windowed is throttled to real time (~15.5 s); ~3.2 GB GPU.
- **Cross-engine agreement with 01-mujoco** (README): arm joints within 0.0036 rad; gripper while
  holding 0.205 rad (MuJoCo 0.19). PhysX drags the cube ~4 mm toward the jaw and tilts it ~4 deg on
  grasp before it settles; release happens ~1 mm higher than MuJoCo.

**Tuning notes**
- PhysX -> Fabric instead of -> USD: writing poses into USD every step fired change notices to every
  listening extension; 15 s sim took 20 s wall, with Fabric 9 s and an identical CSV
  (`run.py:402-405`, README).
- USD angular drive units are degrees: forgetting the `pi/180` makes the arm 57x too stiff.
- Contact offset lowered to 2 mm; default is roughly 2 cm (`run.py:114`), larger than a jaw gap.
- Sleep thresholds 0 so the cube and arm never fall asleep mid-task.
- Path tracing was rejected for speed (`run.py:58`); RTX real-time with 20 warm-up frames and 3
  frames per capture gives clean stills.

**Known issues**
- Box pads protrude 1-2 mm beyond the bevelled STL jaw faces, so a small visible gap shows between
  cube and jaws while holding (same as 01-mujoco).
- `--loop` passes reset joints and cube without reloading the stage; pass 2 xy error 0.41 mm vs
  0.38 mm on pass 1 (README).
- Windowed rendering was verified only by programmatic capture, not by a human watching (README).
- `--show-colliders` help text says "red boxes" (`run.py:44`) but the pad look is blue
  (`run.py:337`, `Justfile:21`).
- No `link-pose-v1` stream (not required for 05).
- Runs on 6.2.0-rc.14, not Isaac Sim 6.0 GA.
