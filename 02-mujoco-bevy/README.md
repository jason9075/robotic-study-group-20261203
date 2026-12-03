# 02-mujoco-bevy — MuJoCo handles physics, Bevy handles rendering

01 uses MuJoCo's own viewer to show the results. 02's physics is exactly the same (it runs 01's `run.py` directly), but the
picture is drawn by **Bevy 0.20.1 (Rust, wgpu)** instead. The two sides are connected only by a single UDP stream, `link-pose-v1`
(see `common/SPEC.md` for the spec).

```
 ┌──────────── Physics (01-mujoco/run.py) ─────────────────────────────┐   UDP 127.0.0.1:15700     ┌────────── Rendering (02-mujoco-bevy) ───────────────────────────┐
 │ MuJoCo 4.0.1, 2 ms step, position actuators, contact/friction       │  link-pose-v1 JSON, 60 Hz │ URDF visual + STL mesh, materials, lights, shadows              │
 │ tracks joint targets from trajectory.yaml                           │ ───────────────────────▶  │ orbit camera, overlay (source/seq/rate)                         │
 │ per-frame output: world poses of the 8 URDF links + cube            │  {links:{...}, objects:{}} │ zero physics: just applies the received poses to the meshes     │
 └─────────────────────────────────────────────────────────────────────┘                            └─────────────────────────────────────────────────────────────────┘
          Or: tools/link_pose_replay.py plays back common/recordings/so101_pick.jsonl (no physics running at all)
```

## Which part is physics, which part is rendering

| | Who is responsible | Where |
|---|---|---|
| Gravity, joint PD control, gripper–cube contact/friction, the cube being picked up | **MuJoCo** (physics) | `01-mujoco/run.py`, `01-mujoco/model/so101.xml` |
| Each link's pose in the world (position + quaternion) | Computed by physics, sent over UDP | `link-pose-v1` packets |
| What it looks like: STL meshes, colors, table, lights, shadows, camera, text overlay | **Bevy** (rendering) | `02-mujoco-bevy/src/` |

The Bevy side has **no physics whatsoever**: no rigid bodies, collisions, joints, or gravity, not even forward kinematics. It only reads the URDF's
`<visual>` (mesh filename + visual origin + material color), creates an empty entity for each URDF link,
and attaches the mesh beneath it at the visual origin; when a packet arrives, it sets the link entity's Transform directly to the pose in the packet.
Therefore:

- If you swap out the physics engine (e.g. Gazebo, Isaac), as long as it sends the same `link-pose-v1`, this renderer needs no changes at all.
- When there are no packets, the picture freezes (the overlay shows `STALE`); the arm does not fall on its own, because gravity lives on the physics side.
- Objects are matched by name: a `cube` is drawn only if the packet's `objects` contains `cube` and Bevy's own scene also has a `cube`.
  When 01 runs with `--no-cube`, the packet has no cube, so Bevy hides it (this is behavior required by the SPEC; 04 uses it for a "visible but not touchable" demo).
  Objects the scene does not recognize just produce one log line and are not drawn.

The overlay in the top-left corner of the window says exactly this: `RENDERER Bevy - zero physics`, `PHYSICS source = mujoco`,
`seq`, `sim_time`, `rate` (packets received per second), links 8/8, render fps.

## Coordinate system

Packets use SPEC world coordinates (Z up, meters, quaternion `[w,x,y,z]`), while Bevy is Y up. Here we **do not convert poses one by one**;
instead, all scene content hangs under a single `WorldZUp` root entity, rotated -90° about the X axis (Z→Y). This is the only place in the whole program where the coordinate convention changes.
There is only one quaternion conversion: `[w,x,y,z]` → `Quat::from_xyzw(x,y,z,w)`.

## How meshes are loaded (STL)

Bevy does not support STL, so `src/stl.rs` reads it itself (binary + ASCII, about 80 lines), reading
`assets/so101/assets/*.stl` directly **at startup**, with no conversion to glTF at build time. Reason: URDF + STL is the single source of truth,
so no derived files need to be generated or committed. Normals are recomputed per triangle (flat shading, suitable for 3D-printed parts).
The 13 distinct STLs (17 visuals) are all loaded at once at startup (measured at under 0.3 s including GPU initialization), and the same STL shares one GPU mesh.
The URDF is parsed with `roxmltree` (`src/urdf.rs`); only visuals are read, and joints/inertia/collisions are all ignored.

## Usage

```bash
cd 02-mujoco-bevy
just build          # the first time compiles Bevy
just live           # for the talk: Bevy window + 01's MuJoCo physics streaming in the background (MuJoCo opens no window)
just live-both      # MuJoCo native viewer and Bevy window open at the same time: same physics, two renderers
just replay         # Bevy window + playback of recorded packets: no physics running at all, identical picture
just run            # renderer only, waits for any source to send packets (use just feed-live / just feed-replay in another terminal)
just verify         # headless verification: runs replay and live once each, overview + closeup cameras, offscreen screenshots
```

Window controls: left-drag to rotate, right-drag to pan, scroll wheel to zoom, `O` auto-orbit, `R` reset to default view, `C` close-up, `V` real webcam view, `G` gripper camera, `H` overlay on/off,
`P`/`F12` screenshot (saved to `out/02-mujoco-bevy/manual_*.png`), `Esc` quit.

Renderer arguments (`just run --help`): `--listen HOST:PORT`, `--offscreen` (no window, renders to an image),
`--size WxH`, `--camera overview|closeup|jitter|real|gripper`, `--dressing sim2real|bare`, `--no-overlay`, `--auto-orbit`, `--shot-at t1,t2,...` (take a screenshot when the stream's sim_time
crosses these time points), `--exit-when-done`, `--timeout S`, `--out DIR`.

## Sim2real dressing

When the props are downloaded (`just props` at the repo root, which fills the git-ignored
`assets/props/`), the renderer dresses the scene from `common/scene.yaml` -> `dressing:` so it looks
like a webcam photo of a real desk. That means 8 YCB / Poly Haven tabletop props (glTF), the
`university_workshop` HDRI as a skybox and image-based light, an oak-veneer desk top, a
red-painted wooden cube, SSAO, contact shadows and TAA, and the shared `real` camera (a C920-class
webcam: 1280x720, 70 deg horizontal FOV), plus the `gripper` camera that rides on `gripper_link`
(640x480, 86 deg horizontal FOV). It is **visual only**: the props are not in any packet and
sit outside the arm's reach, and the physics and `run.csv` are untouched.

```bash
just shots-sim2real   # -> out/02-mujoco-bevy/sim2real/{real_cam,overview,closeup,real_cam_bare,bare_vs_sim2real}.png
just stages           # -> out/02-mujoco-bevy/stages/{wireframe,mesh,color,lighting,tonemap}.jpg: one frame per render-pipeline stage (--stage)
just video-real       # -> out/02-mujoco-bevy/sim2real/real_cam.mp4 (15 s, live MuJoCo, real camera, no overlay)
just video-gripper    # -> out/02-mujoco-bevy/sim2real/gripper_cam.mp4 (same run through the gripper camera, 640x480)
just replay --camera real --no-overlay   # window in the webcam view
just live --dressing bare                # the original undressed look
```

`--dressing sim2real|bare` (default: sim2real if `assets/props/` exists), `--camera real`, and
`--no-overlay`. Keys: `V` toggles the real webcam view, `G` the gripper camera, `H` toggles the overlay. Without the
assets the renderer prints one line (`dressing: assets/props missing (run 'just props'); using the
bare scene`) and runs exactly as before. Details and measurements: `docs/02-mujoco-bevy.md`
section 10.

## Failure modes (slides)

Two broken physics setups from `common/failures.yaml`, rendered headless from live MuJoCo physics
(`run.py --failure ...`). They are not part of the pick-and-place contract.

```bash
just failure explosion   # -> out/02-mujoco-bevy/failure/explosion.mp4: explicit-Euler actuator damping blows the arm apart (sim time 5 -> 10.5 s)
just failure jitter      # -> out/02-mujoco-bevy/failure/jitter.mp4: a broken toy ragdoll never rests beside a tuned one (camera jitter)
```

`just video` accepts `VIDEO_START` / `VIDEO_END` (sim-time window, default 0-15 s), and
`scripts/shoot.sh live` passes `PUBLISH_ARGS` to `run.py`. `slides/collect_media.sh` copies both
clips into the deck.

## Headless verification and output

`scripts/shoot.sh` starts the renderer with `--offscreen` (winit disabled, camera output goes to a GPU image, saved with Bevy's
`Screenshot::image`, no display needed), then connects a replay or live packet source,
takes screenshots at sim_time = 0.5, 3, 5, 6.5, 8, 10, 11.5, 13, 14.9 s, and writes `stats.json` at the end
(number of packets received, average packet rate, fps, which links were seen, list of screenshots).

```
out/02-mujoco-bevy/replay_overview/  shot_*.png  stats.json  renderer.log
out/02-mujoco-bevy/replay_closeup/
out/02-mujoco-bevy/live_overview/    (01's MuJoCo real-time physics)
out/02-mujoco-bevy/live_closeup/
out/02-mujoco-bevy/window_overview/  (just shots-window: actually opens a window and captures the window contents)
out/02-mujoco-bevy/live_nocube/      (01 run with --no-cube: packets have no cube, so Bevy does not draw it)
```

## Known limitations

- The cube size comes from the packet's `size`; if absent, the 0.03 m from `scene.yaml` is used. Colors, the table, and the target marker all come from `common/scene.yaml`.
  The table legs and floor are purely decorative.
- 01's gripper collision geometry is boxes 1–2 mm larger than the visual shape, so in close-up you may see a tiny gap between the gripped cube and the gripper mesh;
  this is a property of the physics model, not a renderer problem.
- The packet rate shown is the rate the renderer actually receives (packets over the past 1 second); only the latest packet's contents are applied.
