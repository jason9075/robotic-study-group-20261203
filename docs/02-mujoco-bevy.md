# Demo 02: MuJoCo physics + Bevy rendering

Talk: *Robotics Simulator: Physics & Rendering*. **Physics decides how the world moves; rendering
decides how it looks.** Demo 02 is **swap #1: same physics, different renderer.** The physics is
demo 01 unchanged (`01-mujoco/run.py`). The MuJoCo viewer is replaced by a Rust/Bevy app that is
fed only by the `link-pose-v1` UDP stream defined in `common/SPEC.md`.

---

## 1. Overview: who does what

| Concern | Owner | Where |
|---|---|---|
| Gravity, joint position actuators, contact/friction, grasping the cube, 2 ms step | **MuJoCo** (physics) | `01-mujoco/run.py`, `01-mujoco/model/so101.xml` |
| World pose of every URDF link and of the cube, once per frame | physics -> UDP | `01-mujoco/so101_mj/linkpose.py` |
| STL meshes, materials, table/floor, lights, shadows, camera, overlay, screenshots | **Bevy** (rendering) | `02-mujoco-bevy/src/` |

**The renderer has zero physics.** It has no rigid bodies, colliders, joints, gravity, or forward
kinematics. It reads only the URDF `<visual>` elements. Every link and object `Transform` is copied
straight from the newest packet (`02-mujoco-bevy/src/main.rs:1-11`, `02-mujoco-bevy/src/urdf.rs:1-2`).
The receive system describes itself as "the whole simulation" (`02-mujoco-bevy/src/main.rs:518`).
When packets stop arriving, the arm freezes in its last pose and the overlay shows `STALE`. It does
not fall, because gravity lives on the physics side.

## 2. Architecture

```
 LIVE (just live)
 ┌───────────── 01-mujoco/run.py ─────────────┐                 ┌──────────────── so101-bevy-viewer (Bevy 0.20.1) ────────────────┐
 │ MuJoCo, 2 ms step, trajectory.yaml targets │                 │ Update schedule, chained, one pass per frame:                    │
 │ on_frame (~60 Hz):                         │  UDP datagram   │  receive_and_apply ─ Receiver::poll(): drain non-blocking socket │
 │   PacketBuilder.build(d, t)  (linkpose.py) │  JSON           │                      keep the NEWEST datagram, parse, check schema│
 │   UdpPublisher.send()  fire-and-forget     │ ──────────────▶ │                      copy poses -> LinkFrame / SceneObject        │
 │ --no-render: no MuJoCo window              │ 127.0.0.1:15700 │  take_scheduled_shots -> orbit_camera -> keyboard               │
 └────────────────────────────────────────────┘ link-pose-v1    │  -> update_overlay -> finish (stats.json)                        │
                                                                 │ Render: WorldZUp root (-90° about X) -> link entities -> STL meshes│
 REPLAY (just replay): no physics anywhere                       └──────────────────────────────────────────────────────────────────┘
 tools/link_pose_replay.py common/recordings/so101_pick.jsonl --loop  ──▶ same port, same packets
```

Note: there is **no separate network thread**. The socket is non-blocking and is polled on the
main ECS schedule at the start of every frame (`02-mujoco-bevy/src/main.rs:265-279`,
`02-mujoco-bevy/src/main.rs:519-525`). The `Receiver` resource holds the "latest packet" slot
(`02-mujoco-bevy/src/net.rs:56-70`).

**Publisher side** (`01-mujoco/so101_mj/linkpose.py`):
- `PacketBuilder` maps the 8 URDF link names (`LINKS` in `01-mujoco/so101_mj/common.py:22`) to
  MuJoCo body ids and reports `d.xpos` / `d.xquat` (MuJoCo quats are already `[w,x,y,z]`), rounded
  to 6 decimals (`linkpose.py:31-60`). Objects are reported only if the body exists in the physics
  scene, so `--no-cube` produces packets with no `cube` (`linkpose.py:36-43`).
- `UdpPublisher.send` swallows `OSError`, so UDP is fire-and-forget (`linkpose.py:63-71`).
- `run.py` builds and sends one packet per `on_frame` callback (`01-mujoco/run.py:99-105`). The
  same callback can also record JSONL with `--record`.

**Replay side** (`tools/link_pose_replay.py`): it loads the JSONL and skips lines that are not
`link-pose-v1` (`:44-53`). It paces packets by `sim_time` (with `--speed`), rewrites `seq` so it
keeps increasing across loops, and holds the last pose for `--pause` seconds between loops
(`:66-83`). It uses only the standard library. The committed recording
`common/recordings/so101_pick.jsonl` has 901 packets (15 s at 60 Hz) with `source: "mujoco"`.

## 3. Asset pipeline (URDF + STL, loaded at startup)

| Step | What happens | Ref |
|---|---|---|
| Default paths | URDF `assets/so101/so101_new_calib.urdf`, scene `common/scene.yaml`. Both can be overridden with `--urdf` / `--scene` | `02-mujoco-bevy/src/main.rs:63-67` |
| URDF parse | `roxmltree`. Top-level named `<material>` -> rgba map (`3d_printed` yellow `1.0 0.82 0.12`, `sts3215` dark `0.1 0.1 0.1`) | `02-mujoco-bevy/src/urdf.rs:30-39` |
| Visuals only | Per `<link>`, each `<visual>` with a `<mesh filename>`. Primitives are skipped. Joints, inertia and collision are ignored | `02-mujoco-bevy/src/urdf.rs:40-50` |
| Visual origin | `xyz` + `rpy`. URDF fixed-axis RPY becomes `Quat::from_euler(EulerRot::ZYX, yaw, pitch, roll)`, i.e. `Rz*Ry*Rx` | `02-mujoco-bevy/src/urdf.rs:52-56` |
| Colour | Inline `<color>`, else the named material, else grey 0.7 | `02-mujoco-bevy/src/urdf.rs:57-61` |
| Mesh path | `package://` prefix stripped. Resolved relative to the URDF directory (`assets/...stl`) | `02-mujoco-bevy/src/urdf.rs:62`, `02-mujoco-bevy/src/main.rs:380,396` |
| STL reader | Own ~80-line loader, because Bevy has no STL support. Binary is detected by exact size `84 + n*50`, otherwise ASCII | `02-mujoco-bevy/src/stl.rs:14-16,46-53` |
| Normals | Stored normals are ignored. Per-facet normals are recomputed from the winding (flat shading). The mesh is non-indexed-style: 3 unique verts per triangle | `02-mujoco-bevy/src/stl.rs:20-38,59` |
| Units | STL vertices are used as-is (the SO-101 STLs are already in metres). No scale applied | `02-mujoco-bevy/src/stl.rs:3-4` |
| Entity tree | One `LinkFrame(name)` entity per URDF link (hidden until its first pose arrives). Each visual is a child with `Transform = visual origin` | `02-mujoco-bevy/src/main.rs:387-418` |
| Caching | `mesh_cache` per STL path, `mat_cache` per rgba | `02-mujoco-bevy/src/main.rs:384-412` |

Result, logged at startup (from `out/02-mujoco-bevy/*/renderer.log`):
`URDF .../so101_new_calib.urdf: 8 links, 17 visuals, 13 distinct STL meshes`.

Design choice: nothing is converted to glTF at build time, so the URDF + STL folder stays the single
source of truth and no derived files are committed (`02-mujoco-bevy/src/stl.rs:3-6`).

## 4. Coordinate frames

SPEC world: right-handed, **Z up**, metres, quats `[w,x,y,z]` (`common/SPEC.md:26-30`). Bevy:
right-handed, **Y up**. Instead of converting each pose, the code converts **once**. All scene
content (table, cube, links) is parented under a `WorldZUp` root rotated -90° about X:

```rust
// 02-mujoco-bevy/src/main.rs:299-301
let world = commands
    .spawn((WorldZUp, Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)), Visibility::default()))
    .id();
```

Packet poses are applied as local transforms under that root, with only a quaternion component
reorder:

```rust
// 02-mujoco-bevy/src/net.rs:18-22
pub fn transform(&self) -> Transform {
    let [w, x, y, z] = self.q;
    let q = Quat::from_xyzw(x as f32, y as f32, z as f32, w as f32).normalize();
    Transform::from_xyz(self.p[0] as f32, self.p[1] as f32, self.p[2] as f32).with_rotation(q)
}
```

Things that are *not* children of the root (lights, camera targets) use the matching point helper:

```rust
// 02-mujoco-bevy/src/main.rs:204-207   SPEC (x, y, z) -> Bevy (x, z, -y)
fn zup(v: Vec3) -> Vec3 { Vec3::new(v.x, v.z, -v.y) }
```

`Rx(-90°)` maps `(x,y,z)` to `(x, z, -y)`, so the root and `zup()` agree. No handedness flip is
needed because both frames are right-handed. Exception: `CLOSEUP` is written directly in Bevy
coordinates (`02-mujoco-bevy/src/main.rs:209-210`).

## 5. Networking

| Aspect | Behaviour | Ref |
|---|---|---|
| Bind | `UdpSocket::bind(--listen)`, default `127.0.0.1:15700`, set non-blocking. A bind failure exits with code 2 ("is another renderer already listening?") | `02-mujoco-bevy/src/net.rs:72-74`, `02-mujoco-bevy/src/main.rs:220-227` |
| Drain | Each frame, `recv_from` runs in a loop until `WouldBlock`. Every datagram updates `total`, `last_rx`, the arrival queue. Only the **last** datagram's bytes are kept | `02-mujoco-bevy/src/net.rs:107-127` |
| Buffer | 64 KiB stack buffer (a link-pose-v1 packet is ~1 KB) | `02-mujoco-bevy/src/net.rs:109` |
| Parse | `serde_json` into `Packet`. Unknown keys are ignored silently (serde default). Missing optional fields default | `02-mujoco-bevy/src/net.rs:40-54` |
| Schema check | `schema == "link-pose-v1"` -> becomes `latest` with `fresh = true`. Otherwise `wrong_schema += 1` plus a loud `warn!`. Malformed JSON -> `bad += 1` plus `warn!`. Warnings are throttled to 1/s per kind | `02-mujoco-bevy/src/net.rs:98-105,132-147` |
| Apply | Only when `fresh`: link poses go to matching `LinkFrame`s (made visible). Packet links not in the URDF are warned about once | `02-mujoco-bevy/src/main.rs:525-552` |
| Objects | Matched **by name** against this renderer's own scene (`cube`). Present -> pose + scale from packet `size` (fallback `scene.yaml` size). Absent -> `Visibility::Hidden`. Packet objects with no counterpart are logged once and not drawn (SPEC rule used by demo 04) | `02-mujoco-bevy/src/main.rs:553-571` |
| Rate | `rate()` = number of arrivals in the last 1 s of wall time | `02-mujoco-bevy/src/net.rs:90-93,128-131` |
| Staleness | Overlay shows `STALE {age}s (last pose held)` when no packet for > 1 s | `02-mujoco-bevy/src/main.rs:691-692` |

Overlay (top-left, `02-mujoco-bevy/src/main.rs:674-711`):

```
RENDERER  Bevy 0.20.1 (wgpu) - zero physics
PHYSICS   source = mujoco
seq       <seq>
sim_time  <t> s
rate      <n> pkt/s  (udp://127.0.0.1:15700)
links     8/8   objects: cube
render    <fps> fps
```

## 6. Rendering configuration

| Item | Setting | Ref |
|---|---|---|
| Engine | `bevy = "=0.20.1"` (pinned; pre-1.0 API churn). Dev profile `opt-level=1`, deps `opt-level=3` | `02-mujoco-bevy/Cargo.toml:9-21` |
| Window | 1280x720 default (`--size WxH`), title "02 - MuJoCo physics -> Bevy rendering (link-pose-v1)" | `02-mujoco-bevy/src/main.rs:231-241` |
| Background | `ClearColor` sRGB (0.11, 0.12, 0.14) | `02-mujoco-bevy/src/main.rs:262` |
| Ambient | `GlobalAmbientLight` white, brightness 250 | `02-mujoco-bevy/src/main.rs:263` |
| Key light | `DirectionalLight` 9000 lux, shadows on, from SPEC (0.6, 0.5, 1.2) looking at origin. Cascades: 2, min 0.05, first far bound 0.9, max 4.0 m | `02-mujoco-bevy/src/main.rs:428-441` |
| Fill light | `PointLight` 40 000 lm (intensity), range 5 m, no shadows, at SPEC (-0.4, -0.6, 0.8) | `02-mujoco-bevy/src/main.rs:442-445` |
| Camera | `Camera3d`, perspective FOV 45°, near 0.01, `Msaa::Sample4`, `ShadowFilteringMethod::Gaussian`, `ShadowLodOrigin` (needed when there is no window) | `02-mujoco-bevy/src/main.rs:461-469` |
| Robot materials | `StandardMaterial` from URDF rgba. Dark (servo, r<0.3): roughness 0.35, reflectance 0.5. Printed PLA: roughness 0.6, reflectance 0.3 | `02-mujoco-bevy/src/main.rs:402-412` |
| Table | Cuboid from `scene.yaml` (`size_xy` 0.80x0.80, `thickness` 0.02, top at `top_z` 0, centred at (0.15, 0)), wood roughness 0.7. Plus 4 decorative 0.72 m legs and a 6x6 m floor | `02-mujoco-bevy/src/main.rs:303-343` |
| Place target | Translucent, unlit, alpha-blended 0.6 mm slab at `place_target.p`, `NotShadowCaster`. Purely visual | `02-mujoco-bevy/src/main.rs:346-360` |
| Cube | Unit cuboid scaled to the size, colour `cube.rgba` from `scene.yaml`, roughness 0.5, **hidden until a packet carries `cube`** | `02-mujoco-bevy/src/main.rs:362-375` |
| Orbit camera | `Orbit{target,yaw,pitch,dist}`. L-drag rotates (pitch clamped -0.2..1.5), R/M-drag pans, wheel zooms (0.15..4 m), `O` auto-orbit (0.15 rad/s) | `02-mujoco-bevy/src/main.rs:608-643` |
| Presets | `overview` = target `zup(0.13, 0, 0.09)`, yaw 1.0, pitch 0.5, dist 0.78. `closeup` = `CLOSEUP` (target (0.2, 0.06, 0) Bevy, yaw 1.3, pitch 0.38, dist 0.5). Keys `R` home, `C` closeup | `02-mujoco-bevy/src/main.rs:210,447-452,654-659` |
| Offscreen mode | `--offscreen`: no primary window, `WinitPlugin` disabled, `ScheduleRunnerPlugin` loop at 60 Hz, camera renders to an `Rgba8UnormSrgb` image target | `02-mujoco-bevy/src/main.rs:231-248,470-480` |
| Screenshots | `--shot-at t1,..` fires when stream `sim_time` crosses each t (works with mid-stream starts and loops). `Screenshot::image(target)` offscreen or `Screenshot::primary_window()` windowed, then `save_to_disk`. Manual `P`/`F12` -> `manual_NNN.png` | `02-mujoco-bevy/src/main.rs:574-606,662-668` |
| Exit/report | `--exit-when-done` / `--timeout S`. Waits 300 ms for PNG writes, then writes `stats.json`. A timeout exits with an error | `02-mujoco-bevy/src/main.rs:712-770` |

The table above is the **bare** scene (`--dressing bare`, or no `assets/props/`). The sim2real
dressing replaces the table, lights, cube material and camera post-processing; see section 10.
(Line references in this table predate the dressing change and are approximate.)

## 7. How to run

Run from `02-mujoco-bevy/` (`just <recipe>`) or with `just -f 02-mujoco-bevy/Justfile <recipe>`.
`just build` compiles first (a few minutes the first time). Every window recipe depends on it.

**Live talk**

| Recipe | What it does |
|---|---|
| `just live` | Bevy window + 01 MuJoCo physics streaming in the background (`run.py --publish 127.0.0.1:15700 --loop --no-render`). This is the main demo |
| `just live-both` | Same, with MuJoCo's native viewer also open: one physics, two renderers side by side |
| `just run [args]` | Renderer only; waits for any source on :15700 |
| `just feed-live [addr]` | Physics server only (delegates to `01-mujoco/Justfile publish`) |

**Replay (no physics running anywhere)**

| Recipe | What it does |
|---|---|
| `just replay` | Bevy window + `link_pose_replay.py common/recordings/so101_pick.jsonl --loop` |
| `just feed-replay [addr]` | Replay feeder only (pair with `just run`) |

All window recipes show the sim2real dressing by default when `assets/props/` exists (run
`just props` at the repo root once). Append `--dressing bare` for the original look, or
`--camera real` to start in the shared webcam view (key `V` toggles it at runtime).

**Sim2real stills and video**

| Recipe | Output (`out/02-mujoco-bevy/sim2real/`) |
|---|---|
| `just shots-sim2real [t=8.0]` | `real_cam.png`, `overview.png`, `closeup.png`, `real_cam_bare.png`, `bare_vs_sim2real.png` (replay of the recording, frame at sim_time t) |
| `just video-real [fps=30]` | `real_cam.mp4`: the full 15 s pick-and-place of live MuJoCo physics through the `real` camera, dressed, no overlay |
| `just video fps camera name *args` | generic: `just video 30 real sim2real/real_cam --no-overlay` is what `video-real` runs |

**Headless verification** (`02-mujoco-bevy/scripts/shoot.sh <replay|live> <subdir> <camera>`)

| Recipe | Output |
|---|---|
| `just shots-replay` | `replay_overview/`, `replay_closeup/` |
| `just shots-live` | `live_overview/`, `live_closeup/` |
| `just shots-window` | `window_overview/` (real window, `WINDOW=1`, needs a display) |
| `just verify` | `shots-replay` + `shots-live` (~70 s) |

`shoot.sh` starts the renderer with `--offscreen --shot-at 0.5,3,5,6.5,8,10,11.5,13,14.9
--exit-when-done --timeout 60`. It waits `WARMUP` s (default 5) so pipelines and the dressing load,
then attaches the feeder; the `live` feed is preceded by 2 s of the home pose (the recording's first
packet, sim_time 0, below every shot time), because the first visible frames of the link meshes came
out as dark silhouettes (the first ~0.3 s of `demo.mp4` used to be black). It then prints a stats
line from `stats.json`. `SHOTS`, `PORT`, `WARMUP` and `WINDOW` can be overridden with environment
variables (`02-mujoco-bevy/scripts/shoot.sh`).

Renderer flags (`--help`, `02-mujoco-bevy/src/main.rs:98-113`): `--listen`, `--urdf`, `--scene`,
`--out`, `--offscreen`, `--size`, `--shot-at`, `--exit-when-done`, `--timeout`,
`--camera overview|closeup|real`, `--auto-orbit`, `--dressing sim2real|bare`, `--no-overlay`.
Keys: `V` real webcam on/off, `H` hide/show the overlay (plus the original `O R C P Esc`).

## 8. Outputs (`out/02-mujoco-bevy/`)

Each run dir holds `shot_NN_tXX.XX.png`, `stats.json` and `renderer.log` (plus `publisher.log`,
which is empty, for live runs).

| Run | Mode | Feed | Packets | Mean / max rate (pkt/s) | Mean fps | Shots | Malformed / wrong schema |
|---|---|---|---|---|---|---|---|
| `replay_overview` | offscreen | recording | 901 | 60.25 / 61 | 59.4 | 9/9 | 0 / 0 |
| `replay_closeup` | offscreen | recording | 901 | 60.24 / 61 | 59.5 | 9/9 | 0 / 0 |
| `live_overview` | offscreen | MuJoCo live | 917 | 60.28 / 61 | 59.2 | 9/9 | 0 / 0 |
| `live_closeup` | offscreen | MuJoCo live | 917 | 60.25 / 61 | 59.3 | 9/9 | 0 / 0 |
| `window_overview` | window | recording | 901 | 60.65 / 66 | 55.6 | 9/9 | 0 / 0 |
| `just_live` | window | MuJoCo live | 616 | 60.42 / 61 | 58.6 | 1/1 (t=5.0) | 0 / 0 |
| `live_nocube` | offscreen | MuJoCo `--no-cube` | 502 | 60.33 / 61 | 59.1 | 1/1 (t=8.0) | 0 / 0 |

In every run, all 8 URDF links were seen in packets, with `unknown_links: []`,
`objects_not_in_scene: []` and `timed_out: false`. In `live_nocube`, packets carry no `cube`, so
the Bevy cube stays hidden. There is no Justfile recipe for it; it was produced by running 01 with
`--no-cube`.

## 9. Talking points and known issues

**What this proves**
- **The interface is poses only.** About 1 KB of JSON per frame (8 link poses + 1 object) is
  enough to fully drive a different renderer. Bevy needs the URDF visuals and STLs, never the
  MuJoCo model.
- **Replay is identical to live.** The renderer cannot tell recorded physics from running physics
  (compare `replay_*` with `live_*`). Rendering can be developed with no physics running.
- **Swappable physics:** any engine that emits `link-pose-v1` (Gazebo in 03/04, etc.) drives this
  renderer without code changes.
- **Scene ownership is split:** the renderer draws only objects it owns *and* that the packet
  names. This sets up demo 04's "visible but not touchable" scene modes.

**Limits / known issues**
- **One-way, kinematic-only stream.** No contact points, forces, velocities, joint torques or
  sensor data cross the wire. The renderer cannot visualise contact forces or any physics state
  beyond poses, and it cannot interact (no clicking to push the cube).
- **Visual vs collision mismatch:** 01's gripper collision boxes are 1-2 mm larger than the mesh,
  so a small gap between fingers and cube can show in close-up. This comes from the physics model,
  not the renderer (`02-mujoco-bevy/README.md`, known limitations).
- **Latency:** up to one renderer frame (poll happens at frame start) plus the UDP loopback hop
  plus the publisher frame period. There is no interpolation or extrapolation, and the newest
  packet is shown as-is.
- **Frame-rate decoupling:** physics runs at 500 Hz and publishes ~60 Hz. Bevy renders at its own
  rate (offscreen loop fixed at 60 Hz). Several packets arriving in one frame are coalesced and
  intermediate poses dropped. With no packets, the last pose is held. `window_overview` shows a
  max of 66 pkt/s, which is burstiness, not a higher publish rate.
- **Newest-datagram policy edge case:** only the last datagram drained in a frame is parsed. If
  that one is malformed or has the wrong schema, older valid datagrams from the same frame are
  discarded too (`02-mujoco-bevy/src/net.rs:119,132-147`). `seq` is displayed but not used to
  reject out-of-order packets; arrival order wins (fine on loopback).
- **Rate counts all datagrams,** including malformed ones (`02-mujoco-bevy/src/net.rs:114-116`).
- **Decorative scenery:** table legs, floor and the target marker exist only in the renderer. The
  table size and cube colour come from `common/scene.yaml`, not from the physics.
- **Single listener:** only one renderer can bind :15700 at a time. Use `--listen` /
  `feed-* addr` for a second port.

## 10. Sim2real dressing (`--dressing sim2real`)

Goal: make the Bevy frame look like a photo of a real desk taken by a USB webcam, using the shared
contract in `common/scene.yaml` -> `dressing:` (`common/SPEC.md`, "Dressing (sim2real)"). It is
**render-side only**: no packet, pose, physics number or `run.csv` changes. The props are not in
any packet; Bevy draws them as its own scenery, and they sit outside the arm's swept workspace.
Code: `02-mujoco-bevy/src/dressing.rs` (YAML, asset checks, texture/HDRI loaders, desk mesh) and
the dressing helpers in `02-mujoco-bevy/src/main.rs` (`resolve_dressing`, `spawn_desk`,
`cube_material`, `environment`, `real_camera`).

| Item | Implementation |
|---|---|
| Props (8) | `<id>/model.glb` loaded by Bevy's glTF loader (`WorldAssetRoot` + `GltfAssetLabel::Scene(0)`). Each prop is an entity with the SPEC pose `p`, `q`, `scale` under the `WorldZUp` root, with one child rotated +90 deg about X for glTF Y-up -> prop Z-up, i.e. `world = p + R(q) * scale * (x, -z, y)`. The `AssetPlugin` root is the repo root, so asset paths are `assets/props/...`. Every prop is visual (no colliders: Bevy has no physics) |
| HDRI | `hdri/university_workshop_2k.hdr` decoded with the `image` crate and resampled on the CPU into a 1024 px `Rgba16Float` cubemap (bilinear; Blender's equirect convention in the Z-up world; `yaw_deg` about world Z; ~0.5 s at startup). Used as both a `Skybox` (`show_background`) and a `GeneratedEnvironmentMapLight` (GPU prefiltered diffuse + specular IBL) |
| HDRI calibration | HDR files carry relative radiance. Bevy wants cd/m2. The loader integrates the cubemap's upward illuminance (3.24 units for this HDRI) and scales it so the HDRI alone puts `HDRI_DESK_LUX` = 500 lux on the desk at `intensity` 1.0 (scale = 154 cd/m2 per unit). `intensity` multiplies that linearly |
| Key light | `DirectionalLight` from `key_light` (2000 lux, warm white, travel direction (-0.4, 0.3, -1)), shadow maps + screen-space contact shadows, 3 cascades to 6 m. `GlobalAmbientLight::NONE`: the HDRI is the fill |
| Camera post | `Hdr`, fixed `Exposure` EV100 9.0 (deterministic frames), `Msaa::Off` + `TemporalAntiAliasing`, `ScreenSpaceAmbientOcclusion` (radius 0.12 m, thickness 0.05 m), `ContactShadows` (length 6 cm) |
| Desk | `table_visual`: 1.40 x 1.10 x 0.03 m oak-veneer top, still top at z = 0, with world-metre UVs (one tile = 1.83 m) on every face, plus generated tangents. `diff` (sRGB) + `nor_gl` + `arm` (AO / roughness / metal). Four steel legs down to z = -0.75. The floor plane is dropped while the HDRI is the backdrop: the photographed floor reads better than a flat plane |
| Textures | Decoded synchronously, with a CPU box-filtered mip chain (in linear light for sRGB) and a repeating 16x anisotropic sampler. Loaded JPEGs have no mips, and a grazing desk top would shimmer without them |
| Cube | Same entity and pose path. Only the material changes: paint `base_color_srgb` (0.78, 0.09, 0.07), clearcoat 0.3, wood-grain `nor_gl` flattened to `normal_strength` 0.5 on the CPU, and the `rough` map scaled so its mean equals `roughness` 0.45. The Cuboid UVs give one tile per face. The 1 mm `bevel_m` is not modelled |
| Place target | The glowing decal is replaced by a square of matte coloured tape (4 strips, 6 mm wide) around the target |
| `real` camera | `dressing.camera`: at (1.05, -0.38, 0.55) looking at (0.1, 0, 0.06), +Z up, vertical FOV 2 atan(tan(35 deg) * 720/1280) = 43.0 deg (fx = 914 px at 1280x720), near 0.05, far 20. `--camera real` or key `V`. It needs no assets and also works with `--dressing bare` |

**Fallback.** `resolve_dressing` prints exactly one line. With no `assets/props/` and no
`--dressing` flag, it prints `dressing: assets/props missing (run 'just props'); using the bare
scene` and draws the bare scene exactly as before (only the overlay gains a `scene` line). With `--dressing sim2real` and files
missing, it prints `dressing: sim2real with N file(s) missing ...; skipped: ...`. It then draws the
desk in plain `base_color_srgb` / `roughness`, the cube in plain paint, no props, and keeps the
original light rig in place of the HDRI. Both paths were tested with a copy of `scene.yaml` whose
`assets_root` points at a missing directory.

**Measured** (offscreen, RTX 3080 Ti, replay of `common/recordings/so101_pick.jsonl`):

| Check | Result |
|---|---|
| Real-camera geometry | The place-target tape centroid in `real_cam.png` is at (590.7, 456.5) px. The pinhole projection of (0.20, -0.10, 0) with fx = 914, cx = 640, cy = 360 gives (591.2, 456.6): 0.5 px |
| Frame rate | Mean fps over an 8 s single-shot run: 53.8 dressed vs 59.3 bare. The offscreen loop is capped at 60 Hz, and the mean includes the ~0.8 s extra startup (textures + HDRI). Full 15 s video run: 54.4 fps mean, 449/449 frames |
| Packets | 60.2-60.5 pkt/s, 8/8 links, `unknown_links: []`, identical to bare. `stats.json` now also records `dressing`, `dressing_props`, `dressing_hdri`, `dressing_missing_files` and `camera` |

**Screenshot fix found on the way.** When a dressed frame took longer than the 1/30 s shot
spacing of `just video`, two `Screenshot` entities were spawned for the same image in one frame,
and one of them was lost (439/449 frames). Now every threshold crossed since the last frame is
served by one capture saved to all of its paths (449/449).

**Known gaps.** The HDRI is a real workshop photographed at room scale, so its far background
has no parallax and its floor is at infinity. That is fine for a fixed webcam but visible while
orbiting. The glTF props have no mip maps (the glTF loader does not generate them). The cube's
1 mm edge bevel is not modelled.

