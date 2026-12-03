# 05-isaac: Isaac Sim 6, PhysX for physics, RTX for rendering

The SO-101 does the same pick-and-place as the other demos (`common/scene.yaml` + `common/trajectory.yaml`).
Isaac Sim packs two engines into one program: **PhysX** decides how the world moves, and **RTX** decides what the world looks like.
They share the same USD stage, but the main loop in `run.py` keeps the two sides clearly separated:

```text
for every 2 ms:
    robot.set_dof_position_targets(trajectory(t))   # control: joint position targets
    SimulationManager.step()                        # physics: PhysX takes one step, no rendering
    every 10 ms, write one row to run.csv           # read back measured joint angles and cube pose
when a frame is needed:
    RenderingManager.render()                       # rendering: RTX draws the current state, does not advance physics
```

## Running

Requires Isaac Sim 6.x; the default path is `~/isaacsim`. If it is installed elsewhere, set `ISAACSIM_ROOT=/path/to/isaacsim`.
`uv` is not needed; all Python runs through `scripts/isaac-python.sh` using Isaac Sim's bundled Python.

| Command | What it does |
|---|---|
| `just run` | Opens a window, real time, replays forever (for the live demo). Closing the window ends it |
| `just colliders` | Same as above, plus draws the gripper's collision boxes in blue, to show that "the shape physics sees" differs from the STL appearance |
| `just once` | Opens a window and runs once, writing `run.csv` and the window screenshot `windowed_viewport_03_carry.png` |
| `just headless` | No window. Outputs `run.csv`, `result.json`, RTX screenshots (7 moments x overview/closeup/real), 10 fps frames and an mp4 |
| `just sim2real` | No window, sim2real dressing: RTX and **path-traced** stills from the webcam camera `real`, a webcam-view mp4, and a byte-for-byte check of its `run.csv` against the bare run (see "Sim2real dressing") |
| `just bare` | Headless with `--dressing bare`: the old look, without props, HDRI or wood desk |
| `just sim2real-gripper` | No window, sim2real dressing, mp4 from the camera `gripper` that rides on `gripper_link` (`out/05-isaac/sim2real_gripper/`) |
| `just props-usd` | Converts the downloaded props (`assets/props/*/model.glb`) to USD once. `run`, `once`, `headless` and `sim2real` call it automatically |
| `just verify` | After `headless` finishes, checks PASS/FAIL against the criteria in scene.yaml |
| `just physics-only` | Runs physics only, no rendering at all; the output CSV is byte-for-byte identical to the rendered run |
| `just compare` | Uses `tools/compare.py` to overlay and compare 01-mujoco with this demo |
| `just import` | Re-imports the URDF into USD (`model/so101/`). Only needed if the URDF changed |
| `just stop` | Makes sure no Isaac processes are left running |

All output goes to `out/05-isaac/` (can be changed with `--out` or `$OUTPUT_DIR`). `just sim2real` writes to `out/05-isaac/sim2real/`.
Flags you can pass to `run`, `once` or `headless`: `--dressing sim2real|bare` (the default is sim2real when `assets/props/` exists),
`--camera overview|closeup|real|gripper` (windowed view), `--frames-cam overview|closeup|real|gripper`, `--still-t T --pt-spp N`.
The first launch of Isaac Sim compiles shaders, which may take 1 to 2 minutes; after that each launch takes about 10 seconds.

## What is physics and what is rendering

| Part | Belongs to | Where |
|---|---|---|
| URDF → USD (links, joints, mass, inertia, visual meshes) | Asset shared by both sides | `scripts/import_urdf.py` → `model/so101/` (Isaac URDF importer; link prim names are the URDF link names) |
| PhysicsScene: 500 Hz (2 ms), TGS solver, CPU PhysX, gravity -9.81 | Physics | `run.py` `build_stage()` |
| Joint drives: PhysX articulation drive (position-control PD), torque limit, armature | Physics | `run.py` `JOINT_PARAMS` |
| Collision shapes: table (box), cube (box), 4 box pads on the inside of the gripper | Physics | `run.py` `PADS_*` |
| Friction 1.0, restitution 0 (PhysicsMaterial) | Physics | `run.py` `physics_material()` |
| Lights (Dome, Distant, Sphere), ACES tonemap, color materials, cameras | Rendering | `run.py` `build_stage()` / `main()` |
| Table legs, floor, green target frame | Rendering only, no collision | `run.py` |
| Sim2real dressing: HDRI dome, key light, oak desk, painted-cube look, green tape, prop meshes, camera `real` | Rendering only | `sim2real.py` |
| Static box colliders for the 6 props marked `collision: static_box` | Physics (far outside the arm's reach, so nothing ever touches them) | `sim2real.py` `place_props()` |
| STL mesh appearance | Rendering only | The imported USD (the convex hull colliders the importer also generates are disabled at runtime) |

How the two sides connect: each step, PhysX writes rigid body poses into **Fabric** (Omniverse's runtime scene data), and RTX
reads poses from Fabric to draw. The USD file itself is only the initial state and is not modified during simulation.

## Design choices (and why)

- **Box colliders, not STL**: PhysX turns each STL into a convex hull. The fixed jaw and the wrist are a single printed part,
  and its hull fills the gap between the two jaws, so nothing can be grasped. So, as in 01-mujoco, all mesh colliders
  generated by the importer are disabled (17 of them), and instead an inner pad and a fingertip box are added to each of
  `gripper_link` and `moving_jaw_so101_v1_link`, with the same dimensions as 01-mujoco. You can see them with `just colliders`.
- **Same gains as 01-mujoco (SI units)**: kp 120 to 150 Nm/rad, torque limit 6 Nm. The gripper torque limit is 1.2 Nm,
  and the trajectory deliberately commands the gripper "into" the cube (-0.15 rad) so the torque saturates and it grips gently. USD angular drives
  use degrees, so `run.py` multiplies by π/180 when writing them. Damping = MuJoCo's kv plus the joint's passive damping.
- **Contact offset 2 mm, rest offset 0**: PhysX's default contact offset is too large for a 3 cm cube.
- **PhysX → Fabric, not → USD**: writing poses back to USD every 2 ms triggers a flood of USD change notifications,
  and the physics loop runs slower than real time (15 s of simulation takes 20 s). Going through Fabric takes only 9 s, with an identical CSV.
- **PhysX is forced**: Isaac Sim 6 also has the Newton physics engine; `run.py` locks in PhysX via a launch argument
  and prints the engine actually in use to the log.

## Sim2real dressing

The goal is to make the RTX render look like a webcam photo of a real desk, **without changing a single physics number**
(contract: `common/SPEC.md`, section "Dressing (sim2real)").

![real_cam, path traced](../out/05-isaac/sim2real/real_cam_pt.png)

*`out/05-isaac/sim2real/real_cam_pt.png`: camera `real`, path traced at 512 spp, t = 8.1 s (carry).*

| Item | How 05 does it |
|---|---|
| Assets | `just props` (repo root) downloads YCB (CC BY 4.0) and Poly Haven (CC0) assets to `assets/props/` (git-ignored, credits in `assets/PROPS_ATTRIBUTION.md`). `scripts/convert_props.py` converts each `model.glb` with Kit's asset converter to `assets/props/<id>/model.usd`, cached next to the glb |
| Props | Each prop is referenced under `/World/Props/<name>/visual/asset`. The pose comes from `scene.yaml`: `translate p`, `orient q`, then `scale * metersPerUnit` (the converted layers are in cm) and `rotateX 90` (glTF is +Y up). The reference sits on a child prim because the converted layer's root carries its own recentring transform, and an override on that prim would drop it. At startup every prop's mesh points are measured in the prop frame against `half_extents`; the worst error is **0.10 mm** |
| Colliders | Props marked `static_box` get a static `UsdPhysics.CollisionAPI` box of `half_extents` (no rigid body). They are invisible (`guide` purpose) unless you pass `--show-colliders`. Isaac owns both engines, so here the props exist in PhysX too (in 04 they exist only in Unreal) |
| Lighting | A `DomeLight` with `university_workshop_2k.hdr` (lat-long) replaces the three bare lights, plus one `DistantLight` key along `key_light.direction`. Calibration at the fixed ACES / ISO 200 exposure: `hdri.intensity` 1.0 → dome 800, 2000 lux → distant light 2000 (`sim2real.py` `DOME_SCALE`, `KEY_SCALE`). The grey floor slab is hidden so the HDRI's own workshop floor shows |
| Desk | A 1.40 x 1.10 m desk top with **OmniPBR** oak veneer (diffuse, OpenGL normal and roughness maps). Its UVs are projected in world space, so one tile covers 1.83 m. It has four steel legs. The physics table box stays as it was but is hidden (`guide` purpose) |
| Cube | **OmniPBR_ClearCoat**: red paint (sRGB 0.78/0.09/0.07), roughness 0.45, clearcoat 0.3, and wood-grain normal and roughness maps. The UVs use an object-space cubic projection, so each 3 cm face gets one tile. Only the look changes; the rigid body, mass and friction stay the same |
| Target | Green tape around the target replaces the translucent debug square. It is visual only |
| Camera `real` | `/World/real_cam`: horizontal aperture 20.955 mm, focal length 14.963 mm, giving an HFOV of 70° and fx = fy = 914 px at 1280 x 720. It sits at (1.05, -0.38, 0.55) looking at (0.1, 0, 0.06) with +Z up, and clips at 0.05–20 m. It is always defined, even in the bare scene |
| Path tracing | `--still-t 8.1 --pt-spp 512` switches `/rtx/rendermode` to `PathTracing` for a single still of the current physics state, accumulating 16 spp per frame with the OptiX denoiser, and then switches back. `render()` never steps PhysX, so physics simply waits. 512 spp of two cameras takes about 40 s |
| Fallback | If `assets/props/` is missing, the run prints exactly one line, `dressing: assets/props missing (run 'just props'); using the bare scene`, and draws the old scene. If only some files are missing, it prints one line listing them and draws the rest: missing textures fall back to plain colours, and a missing HDRI keeps the old lights. Test it with `--props-root <dir>` |

Measured (2026-11-29): with dressing, `run.csv` is **byte-for-byte identical** to the bare run (`cmp`). That holds for
`just sim2real`, the default `just headless`, windowed `just once --camera real`, and runs with a partial asset folder or none at all.
Placement error is 0.38 mm and the arm-joint RMS against 01-mujoco is 0.0282° in both cases. RTX real time and path tracing
differ by a mean of 1.2 / 255 per pixel, mostly in contact shadows, indirect light on the arm, and the edges of the mug and plant. So for this scene
RTX real time is already close to the reference render.

## Results (2026-11-29, Isaac Sim 6.2.0-rc.14)

`just verify`: PASS. The cube ends at (0.20027, -0.09974, 0.01500) m, target (0.200, -0.100, 0.015),
xy error 0.38 mm, tilt 0.0°, yaw +0.2°, maximum lift z = 0.0687 m.

- Compared with 01-mujoco (`out/05-isaac/compare_mujoco_vs_isaac.png`): arm joint angles differ by at most
  0.0036 rad over the whole trajectory; gripper angle while gripping is 0.205 rad (MuJoCo 0.19). When PhysX grips, the cube is dragged about 4 mm toward the gripper
  and tilts about 4°, then straightens once the grasp is stable; on placing, it releases about 1 mm higher than MuJoCo.
- The `run.csv` files from the three run modes (headless with rendering, headless without rendering, windowed) are byte-for-byte identical (`cmp`),
  showing that rendering does not affect physics.
- Performance: physics only, 15 s of simulation takes about 9 s of wall-clock time. Headless plus RTX screenshots and 151 frames takes about 22 s.
  Windowed runs at real-time speed (about 15.5 s). GPU memory is about 3.2 GB.
- `--loop` replay: xy error on the 2nd run is 0.41 mm (joints and cube are reset without reloading the stage).

## Files

```text
05-isaac/
  Justfile, README.md
  run.py                    # builds the stage, runs the trajectory, writes CSV, RTX screenshots (headless or windowed)
  sim2real.py               # sim2real dressing: HDRI, OmniPBR desk/cube, props + static colliders, camera "real"
  scripts/convert_props.py  # assets/props/<id>/model.glb -> model.usd (Kit asset converter, cached)
  scripts/isaac-python.sh   # the single Python entry point (ISAACSIM_ROOT, default ~/isaacsim)
  scripts/import_urdf.py    # URDF → USD (Isaac URDF importer)
  scripts/check_run.py      # run.csv PASS/FAIL
  model/so101/              # USD produced by the import (committed, to avoid re-importing live)
```

## Known limitations

- This machine has Isaac Sim **6.2.0-rc.14** (release candidate) installed, not the 6.0 GA release. The APIs used
  (`isaacsim.core.experimental.prims`, `SimulationManager`, `RenderingManager`, URDF importer 3.11)
  are all new 6.x APIs; nothing uses `omni.isaac.*`.
- The gripper pads are boxes and protrude 1 to 2 mm beyond the beveled STL jaw faces, so while gripping there is a small visible gap between the cube and the jaws
  (same as 01-mujoco).
- The windowed-mode view was confirmed via programmatic screenshot (`windowed_viewport_03_carry.png`); nobody has actually watched the window.
- The `link-pose-v1` stream is not implemented, and the SPEC does not require 05 to do it.
- Sim2real: the mustard bottle sits behind the arm and is hidden from camera `real`. It shows in `overview`.
  The SPEC's `exposure: auto` is approximated with a fixed exposure (ACES, ISO 200, like a webcam whose auto exposure has settled):
  RTX histogram auto exposure made the HDRI scene almost black. The cube's `bevel_m` (1 mm edge rounding) is not modelled.
  The light calibration (`DOME_SCALE`, `KEY_SCALE`) was tuned by eye.
