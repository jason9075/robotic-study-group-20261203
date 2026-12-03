# Shared contract for every demo

Every demo drives the same SO-101 through the same task and writes the same log, so the only
thing that differs between demos is the physics engine and/or the renderer. Do not fork this
contract per demo; if it must change, change it here and tell every consumer.

## Layout

| dir | physics | renderer |
|---|---|---|
| `01-mujoco/` | MuJoCo | MuJoCo native viewer |
| `02-mujoco-bevy/` | MuJoCo (from 01) | Bevy, fed by `link-pose-v1` |
| `03-gazebo/` | Gazebo Harmonic, DART | Ogre2 (gz-sim GUI) |
| `04-gazebo-unreal/` | Gazebo (from 03), DART | Unreal 5.8, fed by `link-pose-v1` |
| `05-isaac/` | Isaac Sim 6.0, PhysX | RTX |
| `assets/so101/` | source of truth: `so101_new_calib.urdf` + STL meshes (TheRobotStudio/SO-ARM100 @ a758567, Apache-2.0) |
| `common/` | this spec, `scene.yaml`, `trajectory.yaml` |
| `assets/props/` | sim2real dressing assets, downloaded by `just props` (git-ignored; see `assets/PROPS_ATTRIBUTION.md`) |
| `tools/` | `notify.sh` (Discord progress), `link_pose_replay.py`, `compare.py` |
| `out/<demo>/` | run outputs (CSV, recordings, screenshots, videos); git-ignored |

Each demo dir owns its own `Justfile`, `README.md` and environment (prefer `uv` for Python).
The root `Justfile` only delegates.

## World frame and units

Right-handed, Z up, metres, radians, seconds. The arm's URDF `base` link frame is the world origin
and sits on the table top, which is the plane z = 0. Quaternions are always `[w, x, y, z]`.
Unreal (left-handed, cm) converts at its own boundary; nobody else changes convention.

## Scene (`common/scene.yaml`)

- Table: top surface z = 0, static, at least 0.6 x 0.6 m around the arm.
- Cube: 0.03 m edge, 0.05 kg, friction 1.0 (sliding), restitution 0, start pose and place target
  in `scene.yaml`.
- Gravity -9.81 z. Physics step 2 ms (500 Hz) unless an engine cannot; record what you used.

## Task and trajectory (`common/trajectory.yaml`)

Pick the cube from its start pose, lift, carry, place it at the target, release, return home.
The trajectory is joint-space keyframes `{t, q: {shoulder_pan, shoulder_lift, elbow_flex,
wrist_flex, wrist_roll, gripper}}`, linearly interpolated, sent as position targets to each joint's
position controller (PD / position actuator). Joint names are the URDF joint names. Engines may
need different gains to track it; gains live in the demo dir with a comment saying why.

## Log (`out/<demo>/run.csv`)

100 Hz, header exactly:

```
t,shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper,cube_x,cube_y,cube_z,cube_qw,cube_qx,cube_qy,cube_qz
```

`t` is sim time from trajectory start; joint columns are *measured* joint positions (not targets).
`tools/compare.py` overlays any number of these.

## Pose stream `link-pose-v1` (physics → external renderer)

One UDP datagram per rendered frame (~60 Hz), JSON, to `127.0.0.1:15700` by default
(port overridable). Each datagram is self-contained; receivers drain the socket and apply only the
newest packet.

```json
{
  "schema": "link-pose-v1",
  "source": "mujoco",
  "seq": 1234,
  "sim_time": 3.52,
  "links":   {"base": {"p": [0, 0, 0], "q": [1, 0, 0, 0]}, "shoulder": {"p": [...], "q": [...]}, "...": {}},
  "objects": {"cube": {"p": [...], "q": [...], "size": [0.03, 0.03, 0.03]}}
}
```

- `links` keys are URDF link names; the pose is that URDF link frame in world. Renderers attach
  each link's URDF `<visual>` meshes with the URDF visual origin, so the renderer needs only the
  URDF + meshes, never the physics model.
- `objects` are non-robot bodies the physics side knows about. A renderer draws only the objects
  that exist in its own scene, matched by name — this is deliberate (see below).
- Receivers ignore unknown schemas loudly and unknown keys silently.

## The asset-correspondence demo (04)

Physics and renderer each own a scene. `04` must be runnable in three scene modes:
- `matched`: cube exists in both.
- `render-only`: cube exists only in Unreal → the gripper closes through it, nothing is lifted
  ("visible but not touchable").
- `physics-only`: cube exists only in Gazebo → the gripper is blocked by / lifts an invisible
  object ("touchable but not visible").

## Dressing (sim2real) (`common/scene.yaml` -> `dressing:`)

Optional render-side set dressing so 02 (Bevy), 04 (Unreal) and 05 (Isaac RTX) look like a webcam
photo of a real desk: tabletop props, an indoor HDRI, a wood desk top, a painted-wood cube and one
shared "real" camera. It is **visual only**: it must never change the physics or any `run.csv`
number. 01, 03 and the Gazebo side of 04 ignore the section entirely.

**Assets.** `just props` (`tools/fetch_props.py`) downloads everything to `assets/props/`
(git-ignored; URLs + md5 pinned in `tools/props_lock.json`; licences in
`assets/PROPS_ATTRIBUTION.md`). `just props --check` verifies the files; `just props-layout`
re-checks the placement and draws `out/sim2real/layout.png`. Layout of `assets/props/`:

| path | content |
|---|---|
| `<id>/model.glb` | glTF 2.0 binary, textures embedded, metres, **glTF axes (+Y up)**, origin = bottom-centre of the bounding box |
| `<id>/original/` | untouched source: YCB `textured.obj/.mtl` + `texture_map.png` (Z-up, scan origin); Poly Haven `.gltf/.bin` + `textures/` (Y-up) |
| `<id>/meta.json` | `bbox_size_zup`, the translation from the original to the normalised frame, licence, URL |
| `hdri/<id>_2k.hdr` | equirectangular HDR |
| `textures/<id>/<id>_{diff,nor_gl,nor_dx,rough,arm}_1k.jpg` | PBR set (`arm` = AO/rough/metal packed; `nor_gl` OpenGL/glTF/USD normal, `nor_dx` DirectX/Unreal) |
| `manifest.json` | all of the above in one file |

**Props** (`dressing.props[]`: `name, asset, source, license, p, q, yaw_deg, scale, collision,
half_extents`). The pose places the asset's *normalised* frame (origin at the bottom-centre of
its bounding box, Z up) in the world frame, so `p.z = 0` sits it on the table. Order of operations
for a glb vertex `v` (glTF axes): `world = p + R(q) * (scale * (v.x, -v.z, v.y))`, i.e. first the
usual glTF Y-up -> Z-up rotation (+90 deg about X; most importers already do it), then scale, then
the pose. `half_extents` is the scaled bounding box in the prop frame, centred at
`[0, 0, half_extents.z]`.

- `collision: none` -> purely visual.
- `collision: static_box` -> **only 05** may add a static box collider of `half_extents` (Isaac owns
  both engines). 02 and 04 treat every prop as visual; in 04 the props exist **only in Unreal**,
  which is the asset-correspondence "deliberately ignore" strategy (visual objects that the arm
  can never reach), not a bug.
- Keep-out (`dressing.keepout`): every footprint lies entirely beyond `radius` (0.45 m) from the
  world origin or entirely at `x < behind_x` (-0.12 m); all footprints stay on the 0.8 x 0.8
  physics table, >= 11 cm from the arm's swept footprint over the recorded trajectory.

**Environment.** `hdri` (file, `intensity` linear multiplier, `yaw_deg` about world Z,
`show_background`), plus one directional `key_light` (`direction` = travel direction, world) for
contact shadows. `table_visual` is a larger desk top drawn instead of the bare table box (top
still at z = 0, oak veneer texture with world-metre UVs, one tile = `tile_size_m`); the physics
`table:` is unchanged. `cube_material` restyles only the look of the manipulated cube (red paint
`base_color_srgb`, `roughness`, wood-grain normal/roughness maps, one tile per face); size, mass and
friction stay in `cube:`.

**Real camera** (`dressing.camera`, name `real`). A Logitech C920-class webcam on a tripod in front
of the desk: pinhole, 1280 x 720, horizontal FOV 70 deg (vertical 43.0 deg, fx = fy = 914.0 px,
cx = 640, cy = 360), at `position` looking at `look_at` with world +Z up, near 0.05 m, far 20 m.
Every renderer that implements dressing offers it as camera `real` so the three renders are
directly comparable frame by frame.

**Gripper camera** (`dressing.gripper_camera`, name `gripper`). A small wide-angle board camera
fixed in a URDF link frame (`link`, default `gripper_link`), so it moves with the packet pose of
that link: pinhole, 640 x 480, horizontal FOV 86 deg (vertical 70.0 deg), at `position` (link
frame, m) with the optical axis along `forward` and image up along `up` (orthogonalised against
`forward`), near 0.01 m, far 20 m. The URDF has no camera mount; the pose looks down past the
moving jaw at the fingertips. Every renderer that implements dressing offers it as camera
`gripper`. Unreal's near plane is global (default 10 cm), so 04 lowers it to 1 cm in gripper runs.

**Fallback (mandatory).** Dressing is optional. A renderer must start and run normally when
`assets/props/` (or any single file) is missing: it skips what is missing — props not drawn, plain
`roughness`/`base_color_srgb` instead of textures, its previous lighting instead of the HDRI — and
prints exactly one line, e.g. `dressing: assets/props missing (run 'just props'); using the bare
scene`. The `real` and `gripper` cameras need no assets and are always available.

## Progress

Post a one-line progress message at milestones with `tools/notify.sh "<demo>: <what happened>"`.
Never print or commit `.env`.
