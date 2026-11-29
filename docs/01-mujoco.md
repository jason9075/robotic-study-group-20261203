# Demo 01: MuJoCo physics + MuJoCo native viewer

Demo 01 is the **baseline** of the series: one engine (MuJoCo 4.0.1) does both physics and
rendering. It also **authors the shared artefacts** that every other demo consumes:
`common/scene.yaml`, `common/trajectory.yaml`, `common/recordings/so101_pick.jsonl`, and it is
the reference implementation of the `link-pose-v1` publisher.

---

## 1. Overview

| Role | Component | Where |
|---|---|---|
| **Physics** | MuJoCo (`mj_step`, 2 ms, implicit-fast integrator, Newton solver, elliptic cones) | `01-mujoco/so101_mj/sim.py`, `01-mujoco/so101_mj/common.py:43` (`build_spec`), `01-mujoco/model/so101.xml` |
| **Rendering (live)** | MuJoCo native viewer (`mujoco.viewer.launch_passive`, OpenGL window) | `01-mujoco/run.py:133-140` |
| **Rendering (offscreen)** | `mujoco.Renderer` (EGL), 1280x720 screenshots, frames, mp4 | `01-mujoco/run.py:74-88` |
| **Rendering (external)** | none in this demo; it *publishes* `link-pose-v1` UDP for Bevy (02) / Unreal (04) | `01-mujoco/so101_mj/linkpose.py` |

In short, the URDF is turned into an MJCF model by a custom converter. That converter adds
position actuators, armature, damping and primitive collision pads on the jaws. `build_spec`
then adds the table, the cube, lights and cameras from `common/scene.yaml`. The physics loop
steps MuJoCo at 500 Hz and feeds it linearly interpolated joint targets from
`common/trajectory.yaml`. Consumers hang off the loop as hooks on a sim-time clock: CSV logging
runs at 100 Hz, and the "frame" consumers (offscreen renderer, UDP publisher, JSONL recorder) run
at 60 Hz. A separate pacer syncs the native viewer and keeps the loop at wall-clock speed.
Rendering never writes to `MjData`, so you can remove the viewer or swap the renderer without
changing the physics.

---

## 2. Architecture

```
 common/trajectory.yaml ──► Trajectory (linear interp)          common/scene.yaml
                               │  so101_mj/common.py:136                 │
                               ▼                                         ▼
                        d.ctrl[:] = traj(d.time)      build_spec(): so101.xml + table + cube
                               │  sim.py:56-58              + lights + cameras  (common.py:43)
                               ▼                                         │
               ┌──────── 6 x <position> actuators ◄──────────────────────┘
               │          (kp/kv, forcerange)
               ▼
        mujoco.mj_step  (dt = 2 ms, 500 Hz)    Sim.run()  sim.py:72-95
               │
     ┌─────────┼──────────────────────────────┬──────────────────────────┐
     │ on_log @100 Hz sim time                │ on_frame @60 Hz sim time │ pacer (every step)
     ▼                                        ▼                          ▼
 out/01-mujoco/run.csv        ┌───────────────┼───────────────┐   viewer.sync() every 8 steps
 (measured q + cube pose)     ▼               ▼               ▼   + real-time sleep
                       PacketBuilder    JSONL recorder   mujoco.Renderer (headless only)
                       link-pose-v1     (--record)       screenshots / frames → mp4
                       UDP 127.0.0.1:15700
                              │
                              ▼
                 02 Bevy / 04 Unreal (or tools/link_pose_replay.py replays the JSONL instead)
```

Everything runs in one process (`run.py`). The only inter-process interface is the UDP
`link-pose-v1` stream.

---

## 3. Model pipeline (URDF to MJCF)

`just build-model` runs `01-mujoco/scripts/build_mjcf.py`. It reads
`assets/so101/so101_new_calib.urdf` and writes `01-mujoco/model/so101.xml`, which is a generated
file and should not be edited by hand (`01-mujoco/model/so101.xml:1`).

**Why a custom converter** instead of MuJoCo's built-in URDF import (`build_mjcf.py:1-19`):

- **Link names are kept verbatim as body names.** `link-pose-v1` needs URDF link names.
  Inertia goes in an explicit `<inertial>` element (`build_mjcf.py:145-152`), so each body
  frame stays equal to its URDF link frame. As a result, `d.xpos/xquat` *is* the URDF link pose.
  Fixed joints become child bodies without a joint, so `gripper_frame_link` exists as a body
  too (`so101.xml:68`).
- **Meshes are referenced in place**, not copied: `meshdir="../../assets/so101/assets"`
  (`so101.xml:3`).
- **It adds things URDF cannot express.** These are listed below.

| Added / changed | Value | Where | Why |
|---|---|---|---|
| `<position>` actuator per joint | kp, kv, forcerange from `JOINT_PARAMS`; `ctrlrange` = URDF limits | `build_mjcf.py:40-50`, `202-211`; `so101.xml:84-89` | SPEC asks for a position controller per joint |
| Actuator order | forced to SPEC joint order | `build_mjcf.py:214-219` | `d.ctrl` index = CSV column = trajectory joint order |
| `armature` | 0.03 (shoulder/elbow), 0.02 (wrist_flex), 0.01 (wrist_roll, gripper) | `so101.xml:40,46,51,57,62,71` | Models STS3215 rotor inertia through its gearbox (~1:345 according to the comment), and keeps the light links stable at 2 ms (`build_mjcf.py:36-39`) |
| Joint `damping` / `frictionloss` | 0.5 / 0.3 / 0.2, frictionloss 0.02 | same | Near-critical response |
| Visual geoms | class `visual`: mesh, `contype=conaffinity=0`, group 2, density 0 | `so101.xml:7` | STL meshes are visual only |
| **Collision: jaw pads only** | 4 boxes: `fixed_jaw_pad` 6x15x42 mm, `fixed_jaw_tip` 14x14x8 mm, plus the mirrored `moving_jaw_pad` / `moving_jaw_tip` | `so101.xml:65-66,73-74`; `build_mjcf.py:180-198` | See below |
| `grasp` site | gripper_link (0.0055, 0, -0.080), group 4 | `so101.xml:67` | Where a held cube's centre sits (debug marker) |

**Jaw collision (the key modelling choice).** MuJoCo collides meshes through their convex hull.
The fixed jaw is part of one printed piece (`wrist_roll_follower`), so its hull would fill the
gap between the jaws and nothing could be grasped (`build_mjcf.py:10-19`). The converter
therefore gives the robot **only** primitive boxes:

- one pad on each jaw's inner face,
- one fingertip box per jaw, so the jaws cannot pass through the table.

The arm links have **no collision at all**. They never touch anything in this task, and leaving
them out also avoids spurious self-contacts. The moving-jaw pads are defined in the
`gripper_link` frame at `q_gripper = 0` and are mapped into the jaw frame through the gripper
joint origin (`build_mjcf.py:191-198`). According to the code comment and the README, the pad
positions come from STL cross-sections.

**Pad contact class** (`so101.xml:10`, `build_mjcf.py:125-127`): `friction="1.0 0.02 0.001"`,
`condim="4"` (adds torsional friction so the cube does not spin in the grasp),
`solref="0.004 1"`, `solimp="0.95 0.99 0.001"`, `priority="1"`, group 3, translucent red.

---

## 4. Physics configuration

### Global options (`01-mujoco/so101_mj/common.py:47-53`)

| Option | Value | Source |
|---|---|---|
| timestep | 0.002 s (500 Hz) | `scene.yaml` `physics.timestep` → `common.py:48` |
| gravity | (0, 0, -9.81) | `scene.yaml` → `common.py:49` |
| integrator | `implicitfast` | `common.py:50` |
| cone | `elliptic` | `common.py:52` |
| impratio | 10 | `common.py:53` ("stiff, non-slipping frictional grasps") |
| solver | Newton (MuJoCo default, not set explicitly) | checked on the compiled model |
| iterations / tolerance | 100 / 1e-8 (defaults) | same |
| ls_iterations / noslip_iterations | 50 / 0 (defaults) | same |

### Contact parameters

| Geom | friction (slide, torsion, roll) | condim | solref | solimp | priority |
|---|---|---|---|---|---|
| Jaw pads + tips | 1.0, 0.02, 0.001 | 4 | 0.004, 1 | 0.95, 0.99, 0.001 | 1 |
| Cube (`common.py:88-91`) | 1.0, 0.02, 0.001 | 4 | 0.004, 1 (critically damped = restitution 0) | default | 0 |
| Table (`common.py:79-81`) | 1.0, 0.005, 0.0001 | 3 (default) | default 0.02, 1 | default | 0 |
| Place-target marker (`common.py:94-97`) | n/a: `contype=conaffinity=0`, visual only (group 1) | | | | |

The pads have `priority=1`, so every pad–cube and pad–table contact uses the pad's parameters.
Cube–table contacts follow MuJoCo's mixing rules: friction is the element-wise max, condim is the
max (4), and solref/solimp are averaged by solmix.

Cube: 0.03 m edge, 0.05 kg, free joint, start pose taken from `scene.yaml` (`common.py:85-87`).
Table: 0.8 x 0.8 x 0.02 m box with its top at z = 0, centred at (0.15, 0) (`common.py:76-81`).

### Actuators (`01-mujoco/model/so101.xml:84-89`, generated from `build_mjcf.py:40-50`)

MuJoCo `<position>`: `torque = kp*(q_target - q) - kv*qdot`, clipped to `forcerange`.

| Joint | kp | kv | forcerange (N·m) | armature | damping |
|---|---|---|---|---|---|
| shoulder_pan | 120 | 4 | ±6 | 0.03 | 0.5 |
| shoulder_lift | 150 | 5 | ±6 | 0.03 | 0.5 |
| elbow_flex | 150 | 5 | ±6 | 0.03 | 0.5 |
| wrist_flex | 80 | 2.5 | ±4 | 0.02 | 0.3 |
| wrist_roll | 50 | 1.5 | ±3 | 0.01 | 0.2 |
| gripper | 30 | 1 | **±1.2** | 0.01 | 0.2 |

The kp values are "high-ish" so that gravity sag stays below about 0.5° under open-loop joint
targets (`build_mjcf.py:36-37`).

### Control loop (`01-mujoco/so101_mj/sim.py`)

- `reset()` sets `qpos` **and** `ctrl` to the first keyframe, then runs `mj_forward`
  (`sim.py:39-44`). This follows the SPEC rule that the robot starts at keyframe 0.
- Before every `mj_step`, `step()` writes `d.ctrl[:] = traj(d.time)` (`sim.py:56-58`).
  Interpolation is `np.interp` per joint and is clamped outside the keyframe range
  (`common.py:136-138`).
- The run ends at `duration + settle` (14 s + 1 s) (`sim.py:52-54`).

### Gripper grasp strategy

The gripper is a **force-limited squeeze**, not position control to the cube width.

- The trajectory commands the gripper to **-0.15 rad**, which is past contact (`GRIP_CLOSED`,
  `author_trajectory.py:28`).
- The servo saturates at 1.2 N·m. The comment estimates about 14 N at the jaw tip
  (`build_mjcf.py:47-49`).
- In `run.csv` the gripper angle while holding (t = 6–10 s) is **0.188–0.192 rad**.
- The moving jaw closes toward the fixed jaw. IK places the cube with a **6 mm gap** to the fixed
  pad at grasp time (`PICK_POINT`, `ik.py:13`), and the moving jaw then pushes the cube onto the
  fixed pad (`HELD_CUBE`, `ik.py:12`).

---

## 5. Rendering configuration

| | Native viewer (`--viewer`) | Offscreen (`--headless`, default) |
|---|---|---|
| API | `mujoco.viewer.launch_passive(m, d)` (`run.py:133-135`) | `mujoco.Renderer(m, 720, 1280)` (`run.py:75`) |
| GL backend | system OpenGL window | `MUJOCO_GL=egl` set before `import mujoco` (`run.py:22-24`, also in the Justfile) |
| Camera | free camera: lookat (0.17, 0, 0.06), distance 0.75, azimuth 135°, elevation -25° (`run.py:136-140`); named cameras can be selected in the viewer | named cameras `overview` and `closeup` |
| Update | `viewer.sync()` every 8 physics steps (16 ms of sim time ≈ 62.5 Hz) inside the pacer (`run.py:120-127`) | in the 60 Hz `on_frame` hook (`run.py:108-115`) |
| Pacing | real time: sleeps when sim time is more than 2 ms ahead of wall time (`run.py:127-130`) | as fast as possible (unless `--realtime`) |
| Output | none | PNGs, frame sequence, mp4 |

**Scene visuals** are set in `build_spec`, renderer side only (`common.py:55-74`):

- offscreen buffer 1280x720
- shadow map 4096
- headlight ambient 0.35, diffuse 0.5
- checker-textured table material (texrepeat 8x8)
- gradient skybox
- lights: `key` at (0.4, -0.4, 1.2) with shadows, diffuse 0.7; `fill` at (-0.4, 0.5, 1.0) without
  shadows, diffuse 0.3
- materials from the converter: `3d_printed` (yellow) and `sts3215` (black), specular 0.3,
  shininess 0.4 (`so101.xml:28-29`)

**Cameras** (`common.py:100-105`, placed with the `look_at` helper):

| Name | Target | Azimuth | Elevation | Distance |
|---|---|---|---|---|
| overview | (0.14, 0, 0.09) | 28° | 24° | 0.52 m |
| closeup | (0.21, 0, 0.04) | 15° | 24° | 0.42 m |
| side | (0.17, 0, 0.08) | -90° | 8° | 0.60 m |
| top | (0.17, 0, 0.0) | -90° | 89° | 0.70 m |

**Geom groups** (useful in the viewer):

| Group | Contents |
|---|---|
| 1 | place-target marker |
| 2 | STL visuals |
| 3 | collision pads |
| 4 | grasp site |

**Frame output** (headless, first pass only):

- Screenshots from both `overview` and `closeup` at 7 moments: `SHOTS`, `run.py:35-36`.
- Frame sequence from `overview` at `--frames` fps (default 10), saved as
  `frames/frame_<ms>.png`.
- If `ffmpeg` is on PATH, the frames are encoded to `so101_pick.mp4`: yuv420p, scaled to 960 px
  wide (`run.py:195-199`).

---

## 6. Interfaces

### link-pose-v1 publisher (`01-mujoco/so101_mj/linkpose.py`)

- **Rate:** one packet per `on_frame` call, at 60 Hz of sim time (`sim.py:72`). With real-time
  pacing (implied by `--viewer` or `--publish`, `run.py:64`), that is about 60 Hz wall clock.
- **Address:** default `127.0.0.1:15700` (`linkpose.py:14`). `--publish` accepts `host:port`,
  `:port`, a bare `port` or a bare `host` (`linkpose.py:17-25`).
- **Transport:** UDP, fire-and-forget. `OSError` is swallowed (`linkpose.py:63-68`).
- **Link poses:** `d.xpos[body]` / `d.xquat[body]` for the 8 URDF links in `LINKS`
  (`common.py:22-23`), rounded to 6 decimals (`linkpose.py:46-47`). This is valid because each
  body frame equals its URDF link frame (Section 3).
- **Objects:** only bodies that exist in this physics scene are reported. With `--no-cube`, the
  `objects` field is empty (`linkpose.py:36-43`). The cube quaternion is renormalised and
  `size` = [0.03]*3.
- **Packet fields:** `schema`, `source: "mujoco"`, `seq` (monotonic), `sim_time`, `links`,
  `objects` (`linkpose.py:52-55`). Compact JSON (`run.py:103`).
- **Smoke test:** `scripts/udp_listen.py` counts packets, prints the rate and the last cube
  pose, and flags unknown schemas.

### run.csv logging (`sim.py:19-20`, `60-70`)

- 100 Hz with the exact SPEC header. Joint columns are **measured** `qpos`, not targets. The cube
  pose is read from the free-joint `qpos` (x y z qw qx qy qz). Without a cube, those columns are
  NaN.
- `t` is snapped to the step grid (`round(d.time/dt)*dt`, `sim.py:47-50`), and hook times come
  from the integer step count `n*dt` (`sim.py:82`). This keeps rows exactly 0.01 s apart.
- Rows are written to `run.csv.partial`, which is renamed only after a complete pass
  (`run.py:147-168`). An interrupted live run therefore never overwrites a good `run.csv`. With
  `--loop`, only the **first** pass is logged.

### Recording

- `--record file.jsonl` writes the same packets as the UDP stream, one per line, 60 Hz. It uses
  the same `.partial` handling as the CSV.
- `just record` regenerates the committed `common/recordings/so101_pick.jsonl`: 901 packets,
  0–15 s.
- `tools/link_pose_replay.py` replays a recording over UDP. Timing follows `sim_time`
  (`--speed` scales it), `seq` is rewritten so it keeps increasing across loops, and it uses the
  standard library only. Renderers can therefore be developed with no physics running.

---

## 7. Shared-artefact authoring

`common/scene.yaml` holds hand-chosen values that follow SPEC:

- cube start (0.20, 0.10, 0.015)
- target (0.20, -0.10, 0.015)
- tolerance 10 mm
- table 0.8 x 0.8 m

The file header says not to edit them by hand without re-authoring the trajectory.

`common/trajectory.yaml` is **generated** by `just author` (`scripts/author_trajectory.py`):

1. **IK** (`so101_mj/ik.py`): damped least squares on the MuJoCo model, using `mj_kinematics` and
   `mj_jac` on `gripper_link`.
   - λ = 1e-4, step 0.5, rotation weight 0.3, up to 300 iterations, clipped to joint limits
     (`ik.py:17-55`).
   - Target orientation: jaws pointing straight down, with the closing axis along world +x
     (`top_down_R`, `ik.py:58-65`, `CLOSING_AXIS` `author_trajectory.py:34`).
   - The IK fails if the position error is above 0.5 mm or the rotation error is above
     5 mrad (`author_trajectory.py:41-43`).
2. **Poses** (`author_trajectory.py:46-90`):
   - home: held-cube point at (0.20, 0, 0.08)
   - hover: +55 mm (`HOVER`)
   - midway: +25 mm (`MID`). The midway keyframes keep joint-linear descents close to vertical.
   - grasp: +4 mm (`PICK_DZ`). Uses `PICK_POINT`, which leaves the 6 mm fixed-jaw gap.
   - after the grasp, poses use `HELD_CUBE`
   - place: release 3 mm above resting (`PLACE_DZ`)
   - retreat, then home
   - total 14 s, 18 keyframes, deliberately slow "so every engine can track it"
     (`author_trajectory.py:70`)
3. **Simulated refinement** (`author_trajectory.py:141-153`): each iteration runs the full
   trajectory in MuJoCo, measures the final cube xy error, and subtracts it from the place IK
   target. It aborts the refinement if the cube moved less than 5 cm (meaning it was never
   carried). `just author` uses `--iters 2`. The script's own default is 3.
4. **Output:** writes the YAML along with a header recording the MuJoCo result
   (`author_trajectory.py:99-129`).

Because the trajectory is tuned against **MuJoCo's** grasp, other engines inherit two margins:
the 6 mm fixed-jaw gap and the slow timing.

---

## 8. How to run

Use `just -f 01-mujoco/Justfile <recipe>`, or `cd 01-mujoco && just <recipe>`. Run `just setup`
(`uv sync`) once first.

| Group | Recipe | What it does |
|---|---|---|
| **Live talk** | `viewer` | native viewer, real time, loops forever |
| | `viewer-publish [addr]` | viewer + `link-pose-v1` to `127.0.0.1:15700` |
| | `publish [addr]` | no window, no offscreen rendering; a real-time physics server for an external renderer |
| | `view-model` | bare `so101.xml` in `mujoco.viewer`; drag the actuator sliders |
| **Headless verification** | `headless` | `MUJOCO_GL=egl run.py --headless`: CSV, screenshots, frames, mp4, `result.json` |
| | `verify` | `headless`, then `scripts/check_run.py`. PASS requires xy error ≤ tolerance **and** max cube z > target z + 2 cm (`check_run.py:22`) |
| | `record` | headless + rewrites `common/recordings/so101_pick.jsonl` |
| **Tooling** | `build-model` | regenerates `model/so101.xml` from the URDF |
| | `author [iters=2]` | re-authors `common/trajectory.yaml` (shared contract: tell the other demos) |
| | `replay [addr]` | replays the recording over UDP, no physics (`python3`, stdlib only) |
| | `listen [port] [seconds]` | `link-pose-v1` smoke-test receiver |
| | `compare [csvs...]` | `tools/compare.py` overlay, saved to `out/01-mujoco/compare.png` |

Other `run.py` flags (`run.py:40-54`):

| Flag | Effect |
|---|---|
| `--no-cube` | physics scene without the cube |
| `--frames <fps>` | frame-sequence rate; 0 turns it off |
| `--no-render` | headless without offscreen rendering |
| `--realtime` | pace to the wall clock |
| `--settle <s>` | hold time after the last keyframe |
| `--csv`, `--out` | override output paths |

---

## 9. Outputs (`out/01-mujoco/`)

| File | Content |
|---|---|
| `run.csv` | 1501 rows (t = 0.00–15.00 s), SPEC header |
| `result.json` | final cube pose, xy/xyz error, yaw mod 90, tilt, success, engine, timestep (`sim.py:98-123`) |
| `00_home_*.png` … `06_end_*.png` | 7 moments x {overview, closeup}, 1280x720 |
| `frames/frame_*.png` | 10 fps overview sequence (151 frames) |
| `so101_pick.mp4` | encoded frames (if ffmpeg is installed) |
| `compare.png` | `tools/compare.py` output |
| `run.csv.partial` | leftover from an interrupted run; safe to delete |

**Current result** (`result.json`, MuJoCo 4.0.1, dt = 2 ms):

| Metric | Value |
|---|---|
| cube final p | (0.20000, -0.09999, 0.01496) m |
| xy error | 0.01 mm (tolerance 10 mm): **success** |
| distance moved | 199.99 mm |
| yaw mod 90 / tilt | -0.027° / 0.0° |
| max cube z | 0.068 m (at t ≈ 7.4 s) |
| arm tracking RMS (5 arm joints, gripper excluded) | 0.0076 rad (max 0.024 rad), computed like `tools/compare.py:69` |
| gripper angle while holding | ≈ 0.19 rad (command -0.15) |

---

## 10. Tuning notes & known issues

**What had to be tuned, and why** (talking points):

1. **Convex-hull collision kills the grasp.** Mesh collision in MuJoCo uses convex hulls, and the
   fixed jaw is fused to the wrist part, so the hull filled the jaw opening. The fix was to make
   all meshes visual-only and add hand-placed box pads. *Talking point:* the collision geometry
   is a physics asset separate from the visual mesh. Toggle geom group 3 in the viewer to show
   the difference.
2. **Squeeze by force, not by position.** Commanding the gripper past contact (-0.15 rad)
   against a 1.2 N·m force limit gives a stable grasp without tuning the gripper to the cube
   width. Every engine has to reproduce this: a stiff, unlimited position servo would push
   through the cube or make it explode out of the grasp.
3. **Friction model for a non-slipping grasp.** The settings are elliptic cones, `impratio = 10`,
   `condim = 4` (torsional friction) on pads and cube, and stiffer pad `solimp` 0.95/0.99. They
   keep the cube from sliding or spinning in the jaws during the carry (final yaw error
   -0.03°).
4. **Restitution 0 in MuJoCo terms.** MuJoCo has no restitution coefficient. Zero bounce is
   expressed as a critically damped `solref = [0.004, 1]`.
5. **Armature is a stability knob.** The links weigh 12–150 g and would be stiff at 2 ms. The
   armature values (0.01–0.03) model the geared servo's reflected inertia and keep the
   implicit-fast integration stable.
6. **High kp against gravity sag.** The trajectory is open loop in joint space, so kp 120–150 on
   shoulder and elbow keeps the sag below about 0.5°. The remaining placement residual is
   removed by the simulated refinement loop in `author_trajectory.py`.
7. **Deterministic timing.** CSV time comes from the integer step count, not `d.time`.
   Rendering hooks only read `MjData`. The README states that the CSV is bit-identical with
   and without a renderer.

**Known issues / caveats:**

- The trajectory is **MuJoCo-tuned**. The README's robustness notes (claims, not re-verified
  here) say these still succeed: cube start ±8 mm in y, +8/-5 mm in x, dt = 1 ms, 3x mass, and
  friction 0.5. At **x -8 mm the run fails**, because the fixed jaw lands on top of the cube.
  Other engines with larger tracking errors run into this margin first.
- **The arm has no collision.** It cannot hit the table or itself. That is fine for this
  trajectory, but it is not a general robot model.
- The **solver and iteration count are MuJoCo defaults** (Newton, 100 iterations), not set
  explicitly in `build_spec`. Record them if you compare engines.
- **Viewer timing:**
  - The viewer is synced from the pacer, not from the 60 Hz `on_frame` hook. The README
    groups it with the frame consumers.
  - In `--viewer` mode no offscreen renderer is created, so there are no screenshots.
  - If the machine falls behind real time, the pacer does not drop work; the simulation just
    runs slower than real time.
- **Looping:** with `--loop`, the CSV, recording, screenshots and frames cover the first pass
  only. Later passes only drive the viewer and UDP.
- **Default mismatch:** `just author` passes `--iters 2`, while `author_trajectory.py` defaults
  to 3.
- A stale `out/01-mujoco/run.csv.partial` is present from an interrupted run. It is harmless.
