# 03-gazebo — Gazebo Harmonic: DART physics + Ogre2 rendering

The SO-101 performs the same pick-and-place task as the other demos in Gazebo Harmonic (gz-sim 8.15):
the same URDF, the same `common/scene.yaml`, the same `common/trajectory.yaml`, and the log uses the same `run.csv` format.
The only differences between this demo and 01 (MuJoCo) are the "physics engine" and the "renderer".

## What is physics and what is rendering

| | Physics (DART, inside the gz-sim server) | Rendering (Ogre2) |
|---|---|---|
| What it looks at | `<collision>`, `<inertial>`, joints, `<surface>` friction | `<visual>` (the URDF's STL meshes), materials, lights |
| Arm | Only the gripper has collision: each jaw has one inner pad + one fingertip block (box); other links have mass but no collision | The original STL meshes, completely unchanged |
| Who runs it | `gz sim -s`: Physics system (`gz-physics-dartsim-plugin`), one step every 2 ms | GUI window (the 3D View of `gz sim`), or camera sensors in the server (offscreen EGL) |
| Output | Joint angles, world-frame poses of each link / the cube | Images: GUI or `out/03-gazebo/*.png` |

The two sides are connected through **poses in the ECM (Entity Component Manager)**: after every step DART writes the link poses back into the ECM,
SceneBroadcaster sends the poses to the GUI, and the Sensors system uses the same poses to arrange the Ogre2 scene and take pictures.
The renderer never sees the collision shapes, so the gripper mesh on screen differs from the boxes that actually touch the cube; this is intentional (explained below).

Sending poses outside works the same way: `pose_publisher.py` reads `/world/so101_pick/pose/info` and converts it into `link-pose-v1` UDP packets;
04's Unreal receives them and draws only with the URDF's visual meshes, i.e. **the renderer is swapped while physics stays the same**.

```
common/trajectory.yaml ──► controller.py ──cmd_pos──► JointPositionController ─┐
                              ▲ (gz-transport)                                    │
                              │ joint_state / cube pose                           ▼
                         run.csv (100 Hz)                              DART (2 ms/step)
                                                                                  │ poses written back to ECM
                     ┌──────────────────────────────┬─────────────────────────────┤
                     ▼                              ▼                             ▼
             Ogre2 GUI (gz sim)          Ogre2 camera sensor (offscreen)  pose/info ─► pose_publisher.py ─► UDP link-pose-v1 ─► 04 Unreal
                                              out/03-gazebo/*.png
```

## Quick start

```bash
cd 03-gazebo
just setup        # check gz sim 8 and the Python bindings, and generate model/world
just headless     # windowless verification: run.csv, screenshots, frames, mp4, result.json, then prints PASS/FAIL
just run          # for the talk: open the gz sim GUI, trajectory loops continuously
```

Python is the system `python3`, where Gazebo's Python bindings (`gz.transport13`, `gz.msgs10`, `gz.sim8`) are installed;
the only other requirements are PyYAML, NumPy, and Pillow (Ubuntu packages), so no venv is needed and ROS is not used.
All processes share the gz-transport partition `$GZ_PARTITION` (default `so101`), so they do not interfere with other Gazebo instances on the machine.

| recipe | Purpose |
|---|---|
| `just run [scene]` | GUI + looping playback (for the talk) |
| `just run-publish [scene] [addr]` | GUI + also sends link-pose-v1 |
| `just headless [scene]` / `just verify` | Windowless verification; all outputs go to `out/03-gazebo/` |
| `just serve [scene] [addr]` | No window at all, only runs physics and sends link-pose-v1 (the physics side for 04) |
| `just world [scene] [gui]` + `just control` + `just publish-poses [addr]` | Start the three parts separately (the world starts paused, with the arm at home) |
| `just scenes` | Run each of the three scene modes once (headless) |
| `just pid` | Control variant: use a plain torque PID instead (with MuJoCo's gains) |
| `just pads-original [gui]` | Control variant: use 01-mujoco's original jaw pads; the cube wobbles in the gripper |
| `just compare` | Use `tools/compare.py` to overlay 01's and 03's run.csv in a plot |
| `just record` / `just listen` | Record link-pose-v1 to JSONL; receive packets as a smoke test |
| `just stop` | Clean up leftover gz sim processes |

## Scene modes (for 04)

The world can be started with `--scene matched|physics-only|render-only` (works with `just run <scene>`, `just serve <scene>`, and `just world <scene>`):

- `matched`, `physics-only`: the cube **exists** in Gazebo. From Gazebo's side the two are identical; the only difference is whether 04's Unreal draws the cube.
- `render-only`: there is **no** cube in Gazebo; the gripper closes all the way to -0.15 rad and grasps nothing. The `objects` in link-pose-v1 are empty and the cube columns in `run.csv` are `nan`.

## Files

| File | Contents |
|---|---|
| `scripts/build_world.py` | Converts the URDF to `models/so101/model.sdf` and `scene.yaml` to `worlds/so101_pick_<scene>.sdf`. Gains, jaw pads, collision detector settings and their comments all live here |
| `models/so101/` | The generated SDF model; `meshes` is a symlink to `assets/so101/assets` (the STLs are not copied) |
| `worlds/*.sdf` | The generated worlds: DART, 2 ms, table, cube, target marker, two offscreen cameras, GUI settings |
| `scripts/gz_initial_state.py` | A Python system running in the server: at iteration 0 sets the joints to the trajectory's home pose |
| `scripts/controller.py` | Plays the trajectory, records `run.csv`, saves screenshots and frames; can also publish link-pose-v1 |
| `scripts/pose_publisher.py` | UDP bridge from Gazebo to link-pose-v1; can run standalone or be imported by the controller |
| `scripts/launch_world.py` | Starts only the world (with `--scene`, `--gui`) |
| `scripts/check_run.py` | Decides PASS/FAIL from `run.csv` and computes tracking error and cube wobble |
| `scripts/udp_listen.py` | Test tool that receives link-pose-v1 packets |

## Physics settings

- **Engine**: the world's `<physics type="dart">`, with the Physics system explicitly set to `gz-physics-dartsim-plugin`; step size 2 ms (`max_step_size` 0.002, real_time_factor 1), matching the SPEC.
- **Initial state**: SDF in gz-sim 8 has no general "joint initial angle" field, so `gz_initial_state.py` (via `gz-sim-python-system-loader`) sets the joints to the first trajectory frame at iteration 0.
- **Joint control**: one `JointPositionController` per joint, with `use_velocity_commands` enabled. The plugin converts the position error into a velocity command, which DART achieves with a SERVO actuator; the torque limit is the SDF's `<effort>` (gripper 1.2 N·m, shoulder and elbow 6 N·m). This control style behaves like a real servo motor: position is held very tightly, but force is capped. The gripper is commanded to -0.15 rad (a position through the cube), so it squeezes the cube with 1.2 N·m; the measured angle while grasping is about 0.2 rad, almost the same as MuJoCo.
- **Collision**: only the jaw boxes collide; their sizes are copied from 01-mujoco. The only change is that **the moving jaw's pad is rotated -0.2 rad about the joint axis**, so that while grasping (about 0.2 rad) it is parallel to the fixed jaw's pad (the reason is in the next section).
- **Friction**: μ is 1.0 for the cube, the table, and the pads (DART takes the smaller of the two surfaces), restitution 0.
- **Control timing**: `controller.py` sends the next step's target every time it receives a `joint_state` message (one per physics step), so commands lag by at most 1 to 2 steps. Trajectory time is sim time (the world starts paused and the controller unpauses it).

## Results (headless, `just headless`)

Detailed numbers are in `out/03-gazebo/result.json`; `run.csv` has 1501 rows, 100 Hz, 0 to 15 s.

| Item | 03-gazebo (DART) | 01-mujoco (reference) |
|---|---|---|
| Final cube position | (0.1997, -0.1002, 0.0150) m | (0.2000, -0.1000, 0.0150) m |
| xy error (tolerance 10 mm) | **0.34 mm → PASS** | 0.01 mm |
| Max lift z | 0.070 m | 0.068 m |
| Cube rotation during transport (7.5–9 s) | 0.5–1.1° | 3.5–3.9° |
| Final tilt / yaw | 0.0° / 0.0° | 0.0° / -0.03° |
| Gripper angle while grasping | 0.19–0.21 rad | about 0.2 rad |
| Arm joint tracking error (max) | ≤ 0.15° (servo mode) | RMS 0.0076 rad |

- Outputs: `out/03-gazebo/run.csv`, `result.json`, `00_home_*.png` to `08_end_*.png` (two Ogre2 offscreen cameras, overview and closeup),
  `frames/` (150 images, 10 fps), `so101_pick_gazebo.mp4`, `compare.png` (overlay with 01), and `gui/` (run.csv and GUI screenshots from GUI mode).
- **Reproducibility**: 3 consecutive headless runs without cameras gave identical results (0.35 mm). Headless runs with and without cameras differ by at most 0.012 rad in run.csv,
  and GUI mode and headless run.csv are identical to 6 decimal places. Commands are sent asynchronously over gz-transport, so bit-exactness is not guaranteed.
- **Three scenes**: `matched` and `physics-only` both PASS (0.35 mm). In `render-only` the gripper closes to -0.150 rad (through where the cube would be) and the cube columns are nan.
- **Cube start offsets** (same trajectory, `--cube-offset`): y ±8 mm, x +8 mm, and x -5 mm all succeed (a y offset carries through to the end, giving errors of 7.8 mm and 8.2 mm, still within tolerance).
  x -8 mm fails because the fixed jaw presses down on top of the cube. This range matches what 01-mujoco reported.
- **link-pose-v1**: about 55.6 packets per second of sim time (SceneBroadcaster's pose/info), 8 URDF links plus `cube`.
  Compared with 01's recording `common/recordings/so101_pick.jsonl` at the same sim time, each link's position differs by at most 4.6 mm (from the wrist onward),
  which also shows that both sides define the link frames consistently. The recording is at `out/03-gazebo/so101_pick_gazebo.jsonl` (`just record`).

## Things we tried (where DART differs from MuJoCo)

1. **Joint control: torque PID vs servo mode** (`just pid`)
   01-mujoco's position actuator gains (kp 120–150, kd 4–5, same torque limits) were moved directly into the torque PID mode of `JointPositionController`.
   It does not blow up, but arm tracking error reaches 3–7°, the gripper barely follows its command (error up to 50°), and the cube is lifted only about 4 mm before dropping: **FAIL** (`out/03-gazebo/variants/pid.csv`).
   MuJoCo can use these gains because it has armature (rotor inertia) and implicitly integrated damping; on the DART side the PID torque is computed explicitly.
   In the end `use_velocity_commands` (velocity servo plus torque limit) was adopted; it is closer to a real STS3215 and avoids retuning a large set of gains.
2. **The cube swings like a pendulum in the gripper** (`just pads-original`, `--pad-twist 0`)
   Using 01's jaw pads directly still PASSes (1.0 mm), but during transport the cube swings 16–38° about the grip axis (48° in another test); MuJoCo only shows about 4°.
   The reason is that the two pads are parallel only at gripper = 0; while grasping (about 0.2 rad) the faces differ by about 11°, and the box-box contact is left with about 1 point per side.
   DART has no torsional friction (MuJoCo's `condim=4` does), so nothing resists this rotation.
   Rotating the moving jaw's pad -0.2 rad about the joint axis makes it parallel to the fixed pad while grasping, turning it into face-to-face contact, and the swing drops to 0.5–1.2°.
   This is the only collision geometry in 03 that differs from 01.
3. **DART's collision detector** (`--detector`, default is gz-physics' ode)
   One run each with the original pads: ode swings 16–38°, bullet 3–4°, fcl 6–10°; specifying `dart` gives exactly the same result as ode.
   With the parallel pads, ode and bullet both give 0.35 mm with 0.5–1.2° swing, and fcl gives 0.30 mm with 1.1–1.3°. So no detector is specified by default.
4. **Maximum gripper speed**: lowering the gripper vmax from 3 rad/s to 0.5 rad/s makes the cube drop after lifting (it closes too slowly and is not yet gripped firmly when the lift begins), so it stays at 3 rad/s.
5. **World reset in gz-sim 8.15**: after calling `reset.all` on `/world/<w>/control`, PosePublisher is recreated and `/model/cube/pose` is no longer published.
   So loop mode does not use reset: the arm returns home anyway (the trajectory's last frame), the cube is put back at its start with `/world/<w>/set_pose`, and time is restarted from the current sim time.
6. **Stuck for about 3 seconds at the start**: in GUI mode the server takes about 3 seconds to reply to the unpause control request; the Python binding's blocking `request` also stalls the subscriber callbacks,
   so all commands from the first 3 seconds were lost. Unpause now uses a `gz service` CLI subprocess and does not wait for the reply.
   Early headless tests with cameras were also affected by this (RTF 0.82, varying results); after the fix RTF is about 0.98 and results are stable.

## Known issues

- Only the jaws have collision; other links (including the base) never touch the table or the cube. This task does not need it, but the arm is not blocked when it sweeps over the table.
- The collision boxes do not exactly coincide with the jaw meshes on screen: the pads protrude about 1–2 mm beyond the slanted face, and the moving jaw's pad is rotated an extra 0.2 rad. So a small gap is visible on screen while grasping; this is an example of "the shape used by physics is not the shape used by rendering".
- `use_velocity_commands` is a "perfect" velocity servo: as long as the torque limit is not hit, the joint follows the command exactly (tracking error ≤ 0.15°). This is more ideal than a real servo, and stiffer than MuJoCo's PD.
- Commands and logs both go through asynchronous gz-transport. The target is resent every step and the log is aligned by sim time, but bit-exactness is not guaranteed; under heavy load it may lag by 1–2 steps.
- The cube pose is available every step (PosePublisher), while link-pose-v1 comes from pose/info at about 55 packets per second of sim time, not exactly 60 Hz. While paused it keeps sending packets with the same sim time.
- GUI mode ignores `--shots` (offscreen cameras plus the GUI in the same server slow down the start); for GUI screenshots use `--gui-shot T` or `just run-once`.
  The GUI's Screenshot plugin always saves the file, but the service does not always reply within the timeout, so the controller sends the request from a subprocess and does not wait for the reply.
- GUI mode has actually been run on DISPLAY :0 (`out/03-gazebo/gui/`: screenshots, run.csv, two loop iterations both succeeded), but nobody has watched the whole run on screen.
- The world starts paused. You can also press play manually in the GUI, but then the controller is not synchronized; use `just run` (or `just world` + `just control`).
