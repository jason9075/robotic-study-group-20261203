# 01-mujoco — MuJoCo physics + MuJoCo native viewer

The SO-101 arm performs the same pick-and-place: it grasps a 3 cm cube at the start position from `common/scene.yaml`, lifts it, carries it,
places it at the target, releases it, and returns home. In this demo both physics **and** rendering are MuJoCo, making it the baseline for the whole series;
it also produces the shared files that every other demo depends on (scene / trajectory / recording / tools).

## Which part is physics, which part is rendering

| Part | File | Responsible for |
|---|---|---|
| **Physics model** | `model/so101.xml` (generated from the URDF by `scripts/build_mjcf.py`) | Rigid bodies, mass/inertia, joints, position actuators, collision geometry |
| **Physics scene** | `so101_mj/common.py::build_spec` | Adds the table, cube (mass/friction), gravity, 2 ms timestep |
| **Physics loop** | `so101_mj/sim.py::Sim` | `mj_step` every 2 ms; linear trajectory interpolation → actuator targets |
| **Rendering (window)** | `run.py --viewer` | MuJoCo native viewer (OpenGL), only reads `MjData` to draw it |
| **Rendering (offscreen)** | `run.py --headless` | `mujoco.Renderer` (EGL) saves screenshots / frames / mp4 |
| **Rendering (external)** | `run.py --publish` | Sends each link's world pose every frame over UDP as `link-pose-v1`, for Bevy / Unreal to draw |

How they connect: the physics loop advances at a fixed simulation time and has two "hooks" attached — a 100 Hz CSV logger and a 60 Hz
"frame" consumer (viewer sync, offscreen screenshots, UDP publishing, JSONL recording). The renderer never modifies physics state,
so removing the viewer, or switching to offscreen rendering or an external renderer, gives exactly the same physics result (the CSV is bit-for-bit identical).

`link-pose-v1` only sends "the world pose of each URDF link + the object pose"; the rendering side only needs the URDF + STLs
and does not need the MuJoCo model at all — this is the interface between physics and rendering.

## Quick start

```bash
cd 01-mujoco
just setup          # uv sync (mujoco 4.0.1, numpy...)
just verify         # one headless run + check success criteria from run.csv (PASS/FAIL)
just viewer         # live: MuJoCo native viewer, real time, infinite loop
just viewer-publish # live: viewer + link-pose-v1 → 127.0.0.1:15700
just publish        # windowless physics server, streams link-pose-v1 only (display handled by an external renderer)
just replay         # no physics, directly replays common/recordings/so101_pick.jsonl
just compare        # generates out/01-mujoco/compare.png
```

`run.py` options: `--headless | --viewer`, `--publish [host:port]`, `--record file.jsonl`, `--loop`,
`--no-cube` (no cube in the physics scene; the gripper closes on nothing), `--frames <fps>`, `--no-render`, `--realtime`.
`--failure explosion|jitter` builds a deliberately broken scene from `common/failures.yaml` (articulation
explosion of the arm, or a jittering ragdoll); its `result.json` reports the blow-up time or the
doll speeds instead of the placement. Render them with `just bevy failure <kind>`.

## Output (`out/01-mujoco/`, git-ignored)

- `run.csv` — 100 Hz, columns exactly per SPEC; joints are **measured values**, not target values
- `result.json` — final cube pose and placement error
- `00_home_*.png` … `06_end_*.png` — screenshots at key moments (two cameras: overview / closeup)
- `frames/frame_*.png` (10 fps) and `so101_pick.mp4` (when ffmpeg is available)
- `compare.png` — output of `tools/compare.py`

Shared, committed artifacts: `common/scene.yaml`, `common/trajectory.yaml`,
`common/recordings/so101_pick.jsonl` (60 Hz, 901 packets, 15 s).

## Results (MuJoCo 4.0.1, dt = 2 ms)

| Item | Value |
|---|---|
| Cube start | (0.200, 0.100, 0.015) m |
| Placement target | (0.200, −0.100, 0.015) m |
| Cube final position | (0.20000, −0.09999, 0.01496) m |
| xy error | 0.01 mm (tolerance 10 mm) → **PASS** |
| Maximum lift height | cube center z ≈ 0.068 m |
| Cube final yaw / tilt | −0.03° / 0.0° |
| Arm tracking RMS error | ≈ 0.008 rad (excluding the gripper, which is intentionally blocked by the cube) |

Robustness (same trajectory, perturbed scene): cube start y ±8 mm, x +8 mm / −5 mm, dt 1 ms, cube mass ×3,
and friction 0.5 all still succeed; x −8 mm fails (the fixed jaw presses down on top of the cube; see the gripper notes below).

## Design choices (for reference by other demos)

**URDF → MJCF**: a custom converter (`scripts/build_mjcf.py`) keeps URDF link names as body names,
and body frame = URDF link frame (inertia is given explicitly via `<inertial>`, which does not move the frame), so
`link-pose-v1` can read `xpos/xquat` directly. STLs are referenced by relative path to `assets/so101/assets/`, not copied.

**Collision geometry (gripper)**: MuJoCo uses convex-hull collision for meshes; the fixed jaw and the wrist are the same printed part, so the convex hull fills in the space
between the two jaws and nothing can be grasped. So the robot has **only** primitive-geometry collision: one box pad on the inner side of each jaw
(6 × 15 × 42 mm) plus small fingertip boxes (to prevent passing through the table); all STLs are visual only. The other arm links do not touch anything in this task,
so they have no collision (faster, no spurious self-collisions). The pad positions were measured from STL cross-sections.

**Actuators / gains** (in `JOINT_PARAMS` in `build_mjcf.py`, with comments): MuJoCo `<position>`
actuators, kp 120–150 (shoulder/elbow), 80 (wrist), 50 (roll), kv 1–5; armature 0.01–0.03 models the STS3215's
post-reduction rotor inertia and keeps the 2 ms timestep stable; torque limits 3–6 N·m. kp is on the high side so that, with open-loop joint targets,
gravity sag is < 0.5°. Gripper torque limit is 1.2 N·m (about 14 N at the fingertip): the trajectory sets the gripper target to −0.15 rad (through the cube),
and once the servo saturates that is the "clamp"; the measured gripper angle is about 0.19 rad.

**Contact**: elliptic friction cone, `impratio = 10`, `condim = 4` between pads and cube (including torsional friction) —
the cube neither slips nor rotates while grasped. Cube restitution 0 is expressed with a critically damped `solref`.

**How the trajectory was made** (`scripts/author_trajectory.py`): damped-least-squares IK in MuJoCo,
with the gripper pointing straight down and the closing direction aligned with the world x axis, solving for the hover / midway / grasp / lift / carry / place poses;
vertical moves get an extra midway keyframe so the motion stays close to vertical under linear joint interpolation. The grasp point intentionally leaves the cube 6 mm from the fixed jaw
(giving other engines margin for tracking error), and when closing, the moving jaw pushes the cube toward the fixed jaw. Then one real simulation is run, and the residual
(< 1 mm) is fed back into the placement point and IK is solved again. Total length is 14 s (+1 s settling), slow enough for other engines to keep up.

**Time**: the CSV `t` uses integer step count × dt to avoid floating-point accumulation error in `d.time`, so rows are exactly 0.01 s apart.
A live run interrupted midway (closing the viewer, Ctrl-C) does not overwrite a good `run.csv` / recording (it writes `.partial` first).

## Files

```
01-mujoco/
  Justfile, README.md, pyproject.toml, uv.lock
  run.py                     main program (headless / viewer / publish / record)
  model/so101.xml            generated MJCF (do not edit by hand; edit build_mjcf.py then `just build-model`)
  so101_mj/common.py         paths, scene construction, trajectory interpolation
  so101_mj/sim.py            physics loop, CSV, placement error
  so101_mj/linkpose.py       link-pose-v1 packets + UDP
  so101_mj/ik.py             IK (used only when authoring the trajectory)
  scripts/build_mjcf.py      URDF → MJCF
  scripts/author_trajectory.py  generates common/trajectory.yaml
  scripts/check_run.py       determines success from run.csv
  scripts/udp_listen.py      link-pose-v1 receiver for testing
```
