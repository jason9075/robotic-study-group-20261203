# Demo 03: Gazebo Harmonic (gz-sim 8), DART physics, Ogre2 rendering

> **Status:** this describes the `03-gazebo/` working tree and `out/03-gazebo/` as of 2026-11-29.
> Someone is still editing `03-gazebo/` (the jaw-pad tuning, `PAD_TWIST`, changed while this was
> being written), so this doc may get refreshed. When the code and this doc disagree, trust the code.

Talk framing: **physics decides how the world moves, rendering decides how it looks.** In demo 03
both halves live in one program, `gz sim`. They are separate plugins that share one entity-component
database (the ECM).

---

## 1. Overview

| concern | component | how it gets loaded |
|---|---|---|
| Physics | **DART** through `gz-physics-dartsim-plugin` | `gz::sim::systems::Physics` world plugin with `<engine><filename>gz-physics-dartsim-plugin</filename></engine>` (`03-gazebo/scripts/build_world.py:281-282`), plus `<physics type="dart">` |
| Rendering (sensors) | **Ogre2** through gz-rendering | `gz::sim::systems::Sensors` with `<render_engine>ogre2</render_engine>` (`build_world.py:285`) |
| Rendering (GUI) | **Ogre2** in the gz-gui `MinimalScene` plugin | `<gui><plugin filename="MinimalScene"><engine>ogre2</engine>` (`build_world.py:297-308`) |
| State to GUI/clients | `SceneBroadcaster` | world plugin (`build_world.py:284`) |

The Physics system steps DART and writes the resulting poses into the ECM. The Sensors system
(server side) and the GUI (a separate client process) read those poses and draw them with Ogre2.
The renderer never touches DART. It only sees the URDF **visual** meshes, while DART only sees the
**collision** boxes (section 3).

Everything is generated from the shared sources: the URDF in `assets/so101/`, plus
`common/scene.yaml` and `common/trajectory.yaml`. The two YAML files set gravity -9.81, a 2 ms step,
the table, a 0.03 m / 0.05 kg cube with friction 1.0 and restitution 0, the cube's start pose, the
place target (0.20, -0.10) with a 10 mm tolerance, and 18 joint keyframes over 14 s.

---

## 2. Architecture

```
                         gz sim  (one process; GUI adds a 2nd process)
 ┌──────────────────────────────── server ─────────────────────────────────┐
 │  world "so101_pick"   step 2 ms, RTF 1.0          ECM (entities+components)│
 │                                                                           │
 │  Physics system ──► gz-physics-dartsim-plugin (DART, bullet detector)      │
 │  JointPositionController x6 (velocity "servo" mode)  ◄── cmd_pos topics    │
 │  JointStatePublisher  ──► /world/so101_pick/model/so101/joint_state (500Hz)│
 │  PosePublisher (cube) ──► /model/cube/pose                       (500Hz)   │
 │  SceneBroadcaster     ──► /world/so101_pick/pose/info  (~60 Hz) + scene/info│
 │  Sensors (ogre2, EGL offscreen) ──► /cam/overview, /cam/closeup  (10 Hz)   │
 │  UserCommands         ◄── /world/so101_pick/set_pose (cube reset)          │
 │  PythonSystemLoader: gz_initial_state.py (home pose at iteration 0)        │
 └───────────────▲───────────────────────┬───────────────────────────────────┘
                 │   gz-transport (partition $GZ_PARTITION, default "so101",  │
                 │   GZ_IP=127.0.0.1)                                         │
   cmd_pos / control / set_pose          │ joint_state, cube pose, images, pose/info
                 │                       ▼
 ┌───────────────┴──────────┐   ┌────────────────────────────┐   ┌─────────────────────┐
 │ controller.py            │   │ pose_publisher.py          │   │ gz sim GUI client   │
 │ trajectory playback      │   │ pose/info + scene/info     │   │ MinimalScene (ogre2)│
 │ → out/03-gazebo/run.csv  │   │ → UDP JSON link-pose-v1    │   │ WorldControl/Stats  │
 │ → PNG shots, frames/     │   │   127.0.0.1:15700          │   │ Screenshot service  │
 └──────────────────────────┘   └─────────────┬──────────────┘   └─────────────────────┘
                                              ▼
                                   demo 04 Unreal / udp_listen.py
```

All the clients are pure gz-transport Python (`gz.transport13`, `gz.msgs10`). There is no ROS. The
environment comes from `gzcommon.gz_env` (`03-gazebo/scripts/gzcommon.py:24-38`). It sets
`GZ_SIM_RESOURCE_PATH` to `03-gazebo/models` and puts `03-gazebo/scripts` on `PYTHONPATH` and
`GZ_SIM_SYSTEM_PLUGIN_PATH`, so the server can load `gz_initial_state.py`.

---

## 3. Model pipeline: URDF to SDF (`03-gazebo/scripts/build_world.py`)

`build_model()` (`build_world.py:129-248`) writes `03-gazebo/models/so101/model.sdf` (SDF 1.10) and
`model.config`. `models/so101/meshes` is a symlink to `assets/so101/assets`. The output files carry
a "GENERATED, do not edit" header.

| what | where | why |
|---|---|---|
| Link poses: parent link frame × URDF joint origin (`relative_to` the parent) | `:149-152` | The URDF kinematics are kept exactly |
| Inertials copied from the URDF. A massless link gets 1e-5 kg / 1e-10 inertia | `:153-165` (`:158`) | `gripper_frame_link` is a massless marker. DART needs mass and inertia > 0 (`model.sdf:345`) |
| Visuals: the URDF STL meshes with the URDF visual origins, colours by material name (`3d_printed` yellow, `sts3215` black) | `:166-174`, `MATERIALS` `:92` | This is the only geometry Ogre2 sees |
| **Collisions: only 4 boxes on the jaws.** No meshes collide | `PADS` `:80-88`, `:175-182` | Copied from `01-mujoco/model/so101.xml` so both engines grasp with the same geometry. Mesh-mesh contact in DART is slow and the fixed jaw's mesh makes contact patches jitter. Box-box contacts are clean (docstring `:10-16`) |
| Moving-jaw pad gets an extra rotation `PAD_TWIST` about the jaw axis | `:84`, `:89` (now `-0.2` rad, it was `+0.2` minutes earlier) | Being tuned right now. It tries to make the moving pad parallel to the fixed pad at the closed angle (the comment says "see below", but no explanation follows yet) |
| Surface friction `mu = mu2 = 1.0` (`PAD_MU`), restitution 0 | `surface()` `:113-120`, `:90` | The comment says DART takes the min of the pair, so the cube's 1.0 is the value that binds |
| `world_fixed` joint welds `base_link` to the world | `:185-187` | SPEC: the URDF base frame is the world origin |
| Revolute joints: URDF limits, but **`<effort>` and `<velocity>` come from `GAINS`**, damping is set, friction 0 | `:189-208`, `GAINS` `:50-57` | The URDF says 10 N m for every joint. The demo lowers it so the gripper squeezes with a realistic force (section 4) |
| One `JointPositionController` per joint, `initial_position` = home keyframe | `:212-227` | Position control as the SPEC asks |
| `JointStatePublisher` | `:229-230` | Measured joint positions every physics step |
| `PythonSystemLoader` → `gz_initial_state` | `:233-235` | SDF in gz-sim 8 has no portable initial joint position. `03-gazebo/scripts/gz_initial_state.py:20-30` calls `Joint.reset_position` / `reset_velocity` to put the joints at the home keyframe whenever `iterations == 0` |

`build_world(scene)` (`:265-455`) writes `03-gazebo/worlds/so101_pick_<scene>.sdf`. Each world
contains physics, plugins, GUI layout, scene and lights, then: a static table box with its top face
at z = 0 (`:371-382`), a visual-only place-target marker (`:385-393`), the cube (`:396-422`, with
inertia m·s²/6), `<include>` of `model://so101` (`:425-428`), and the static `cameras` model with
two camera sensors (`:431-449`). There is no ground plane: the table is the floor.

`gzcommon.launch_server` re-runs `build_world.py` before every launch, with the requested
`--scene/--control/--detector` (`03-gazebo/scripts/gzcommon.py:58-60`). So the files in `worlds/`
always reflect the most recent launch options.

---

## 4. Physics configuration (DART)

### World (`build_world.py:271-286`, as generated in `worlds/so101_pick_matched.sdf:5-22`)

```xml
<physics name="dart_2ms" type="dart">
  <max_step_size>0.002</max_step_size>          <!-- scene.yaml physics.timestep, 500 Hz -->
  <real_time_factor>1.0</real_time_factor>
  <real_time_update_rate>500</real_time_update_rate>
  <dart><collision_detector>bullet</collision_detector></dart>
</physics>
<gravity>0 0 -9.81</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
  <engine><filename>gz-physics-dartsim-plugin</filename></engine>
</plugin>
```

- **How DART gets selected:** DART is the gz-sim default anyway. The world names it explicitly in the
  Physics plugin `<engine>` and in `type="dart"`.
- **Step:** 2 ms, which matches the SPEC, so nothing extra needs recording.
- **Solver:** the gz-physics default for DART (its LCP-based constraint solver). The demo sets no
  solver options.
- **Collision detector:** `bullet` (`DETECTOR`, `build_world.py:73-77`, and the CLI `--detector` choices
  `"" | ode | bullet | fcl | dart`). The comment explains the choice. The gz-physics default is
  `ode`, and with it the held cube pivots 40-50° in the jaws, because box-box contact between
  slightly non-parallel pads collapses to about one point per side. Bullet returns a proper
  manifold. The saved variants agree with the comment (max cube rotation between t = 6.5 and 10.4 s,
  computed from the CSVs):

  | file | detector | max in-hand rotation | xy error | check |
  |---|---|---|---|---|
  | `out/03-gazebo/variants/det_bullet.csv` | bullet | 4.4° | 0.66 mm | PASS |
  | `variants/det_fcl.csv` | fcl | 13.1° | 0.38 mm | PASS |
  | `variants/det_ode.csv` | ode | 46.0° | 1.01 mm | PASS |
  | `variants/det_dart.csv` | dart | 46.0° | 1.01 mm | PASS (end state matches ode) |

- **Contact surfaces:** `<surface><friction><ode><mu>/<mu2>` (gz-physics' DART backend reads the
  `ode` block) and `<bounce><restitution_coefficient>0`. Values: table 1.0, cube 1.0, jaw pads 1.0.

### Joint control: velocity "servo" (default) vs force PID

The SPEC says "position targets to each joint's position controller". Both modes use the gz-sim
`JointPositionController` on topic `/model/so101/joint/<joint>/0/cmd_pos` (`gz.msgs.Double`).
They differ in what the controller hands to DART (`build_world.py:38-72`, `:212-227`).

**`--control velocity` (default, servo-like).** The controller has `<use_velocity_commands>true`
and `cmd_max/cmd_min = ±vmax`. It converts the position error into a joint velocity command
(roughly the velocity that would close the error in one step), clamped to ±vmax. The Physics
system passes that to DART as a velocity-servo actuator, whose torque is clamped to the joint's
SDF `<effort>`. The result behaves like a hobby servo (STS3215): a stiff position hold with bounded
torque. There are no p/d gains. The tuning knobs are:

| joint | effort [N m] | vmax [rad/s] | damping [N m s/rad] |
|---|---|---|---|
| shoulder_pan | 6.0 | 4.0 | 0.5 |
| shoulder_lift | 6.0 | 4.0 | 0.5 |
| elbow_flex | 6.0 | 4.0 | 0.5 |
| wrist_flex | 4.0 | 4.0 | 0.3 |
| wrist_roll | 3.0 | 4.0 | 0.2 |
| gripper | **1.2** | 3.0 | 0.2 |

The gripper's 1.2 N m clamp is the grasp force. The trajectory commands the gripper to −0.15 rad,
which is *through* the cube. The servo saturates and squeezes, and the gripper's measured angle
stays at 0.187-0.199 rad while holding (`out/03-gazebo/result.json`). That matches the ~0.2 rad
measured in MuJoCo (`common/trajectory.yaml` header). DART integrates the joint damping implicitly,
so the damping costs no stability.

**`--control pid` (comparison).** A classic force PID with the MuJoCo position-actuator gains from
01-mujoco: `p_gain`, `d_gain`, `i_gain = 0`, and `cmd_max/min = ±effort` (`PID_GAINS`,
`build_world.py:62-71`).

| joint | kp | kd |
|---|---|---|
| shoulder_pan | 120 | 4.0 |
| shoulder_lift / elbow_flex | 150 | 5.0 |
| wrist_flex | 80 | 2.5 |
| wrist_roll | 50 | 1.5 |
| gripper | 30 | 1.0 |

The code comment says this stays stable in DART but lags, and the gripper barely follows. MuJoCo gets
away with these gains because of armature and implicit actuator damping. The saved run
`out/03-gazebo/variants/pid.csv` shows the result: max shoulder_lift error 3.2°, gripper error
49.7°, the cube lifted only to z = 0.019 m, final xy error 184 mm. **FAIL.**

---

## 5. Rendering configuration (Ogre2)

- **Engine:** `ogre2` both in the server Sensors system (`build_world.py:285`) and in the GUI
  `MinimalScene` (`:297-308`).
- **GUI (`just run`):** `gz sim <world>` starts server + GUI. The camera starts at
  (0.45, −0.32, 0.26) looking at (0.15, 0, 0.05) (`look_at`, `:251-255`, `:306`). Near/far clip
  0.01/50. GUI ambient 0.4, background (0.75, 0.8, 0.86). Plugins: GzSceneManager,
  InteractiveViewControl, CameraTracking, MarkerManager, SelectEntities, EntityContextMenu,
  **Screenshot** (service `/gui/screenshot`), WorldControl (play/pause/step), and WorldStats (sim
  time, real time, RTF, iterations) (`:309-347`).
- **Headless (`just headless`):** `gz sim -s --headless-rendering <world>` (`gzcommon.py:61-63`).
  This runs the server only, and Ogre2 renders the camera sensors offscreen through EGL. The log
  shows harmless `libEGL warning: ... failed to create dri2 screen` lines and an Ogre2
  `SetVisibilityMask` warning (`out/03-gazebo/gz_headless.log`).
- **Offscreen cameras** (`CAMERAS`, `build_world.py:258-262`, `:431-449`). Both are 1280×720
  R8G8B8, hfov 0.95 rad, 10 Hz, `always_on`, clip 0.01-20, topic `/cam/<name>`:
  - `overview`: eye (0.62, −0.42, 0.40) looking at (0.14, 0, 0.06)
  - `closeup`: eye (0.50, 0, 0.16) looking at (0.20, 0, 0.03)
- **Lights / scene** (`:349-369`): scene ambient 0.4, shadows on. Directional `sun` (diffuse 0.9,
  casts shadows, direction (−0.4, 0.3, −1)) plus a point `fill` light at (0.4, 0.5, 0.6) (diffuse
  0.35, no shadows, range 5).
- **Materials:** printed parts are yellow (1, 0.82, 0.12), servos (0.1, 0.1, 0.1). Table is brown,
  cube red (`scene.yaml` rgba). The target marker is a 36×36×1 mm green box with transparency
  1 − α = 0.65 and **no collision**.
- **Screenshots / video** (`03-gazebo/scripts/controller.py`):
  - `SHOTS` (`:33-37`): at sim t = 0.5, 2.6, 4.4, 5.7, 7.2, 8.2, 10.8, 11.8, 14.95 s, each camera
    saves `NN_<label>_<cam>.png`.
  - Every 0.1 s (`FRAME_DT`, `:38`) the overview camera writes `frames/frame_NNNN.png`, which gives
    150 frames for 15 s.
  - The Justfile runs `ffmpeg -framerate 10 ... libx264` to make `so101_pick_gazebo.mp4`, so the
    video plays in real time.
  - In GUI mode, `--gui-shot T` asks the GUI Screenshot plugin to save the 3D view into
    `<shots>/gui/` (`gui_screenshot`, `:169-179`).

---

## 6. Scene modes (for demo 04)

`SCENES = ("matched", "physics-only", "render-only")`. The only branch is
`if scene_mode != "render-only":` around the cube (`build_world.py:396`).

| mode | cube in Gazebo (DART) | Gazebo world file | what happens on the Gazebo side |
|---|---|---|---|
| `matched` | yes | `so101_pick_matched.sdf` | normal pick and place |
| `physics-only` | yes | `so101_pick_physics-only.sdf` (identical to matched apart from the header comment) | same physics. The difference is that demo 04's renderer *doesn't draw* a cube, so the gripper is blocked by and lifts an invisible object |
| `render-only` | **no** | `so101_pick_render-only.sdf` (cube model and its PosePublisher removed) | the gripper closes to its commanded −0.15 rad. `/model/cube/pose` never publishes, so the CSV cube columns are `nan`, and `check_run.py` reports "no cube in the physics scene" and exits 1 |

Gazebo's own GUI still draws the cube in `physics-only`, because the cube exists in the ECM. The
mode only matters when an external renderer consumes `link-pose-v1`. `pose_publisher.py` sends the
cube under `objects` whenever Gazebo has one, and the renderer decides whether to draw it
(`03-gazebo/scripts/launch_world.py:5-12`). The saved `variants/render-only.csv` shows the gripper
tracking with 0.0° max error, since nothing blocks it, and all cube columns are `nan`.

---

## 7. Interfaces

### Trajectory playback (`03-gazebo/scripts/controller.py`)

- `gzcommon.Trajectory` (`gzcommon.py:83-102`) interpolates `common/trajectory.yaml` linearly and
  holds the last keyframe after t = 14 s.
- **Start:** the world is launched paused, since `gz sim` starts paused unless given `-r`. At
  iteration 0, `gz_initial_state` puts the arm at home. The controller waits for joint_state, sends
  home targets once (`:210`), then unpauses through `/world/so101_pick/control`. From then on,
  trajectory time = sim time − `t0`.
- **Closed loop on sim time:** each `joint_state` message, one per 2 ms step, triggers a publish of
  the targets for `t + step` on the six `cmd_pos` topics (`on_joint_state`, `:74-82`). Commands are
  at most about one step late, and wall-clock jitter doesn't matter.
- **Loop mode (`--loop`):** the controller does **not** use the world reset service. A comment says
  that in gz-sim 8.15 a reset re-creates the PosePublisher and `/model/cube/pose` then goes silent
  (`:192-198`). Each loop starts where the previous one ended, with the arm already back home. The
  controller moves the cube back with `/world/so101_pick/set_pose` (`reset_cube`, `:155-166`) and
  offsets `t0`. Only the first loop writes the CSV and shots (`:322`).
- `--cube-offset DX,DY` moves the cube's start pose through `set_pose`, as a robustness test.

### CSV log (`out/03-gazebo/run.csv`, SPEC header)

| columns | source topic | rate |
|---|---|---|
| joint positions (measured, `axis1.position`) | `/world/so101_pick/model/so101/joint_state` (`gz.msgs.Model`, JointStatePublisher) | every physics step (500 Hz) |
| cube p + q (w, x, y, z) | `/model/cube/pose` (`gz.msgs.Pose`, PosePublisher on the cube model, `update_frequency -1` = every step, `build_world.py:414-422`) | 500 Hz |

The cube has its own PosePublisher because `pose/info` only arrives at about 60 Hz, below the
SPEC's 100 Hz. Samples are keyed by step index and resampled onto the 10 ms grid, taking the latest
sample at or before each grid time (normally an exact hit) (`write_csv`, `:120-152`). The run lasts
14 s of trajectory plus `--hold 1.0` s, which gives 1501 rows.

### `link-pose-v1` publisher (`03-gazebo/scripts/pose_publisher.py`)

- **Source:** `/world/so101_pick/pose/info` (`gz.msgs.Pose_V` from the SceneBroadcaster, about
  60 Hz of sim time). It sends **one datagram per pose/info message**, so the rate follows the
  SceneBroadcaster.
- **ID → name:** the `/world/so101_pick/scene/info` service maps model and link ids to names. The
  map is refreshed if ids go missing, at most once per second (`refresh_map`, `:69-86`).
- **links:** pose/info gives links relative to their model, so the publisher composes them with
  the model pose to get the world pose of each URDF link frame (`compose`, `:48-51`). Keys are the
  URDF link names.
- **objects:** every non-robot model except the static ones (`table`, `place_target`, `cameras`,
  `ground_plane`, `:32`). In practice that is just `cube`, with `size [0.03, 0.03, 0.03]`. It is
  absent in render-only.
- `source: "gazebo-dart"`, plus `seq` and `sim_time`. The default target is `127.0.0.1:15700`
  (`--target` standalone, `--publish HOST:PORT` from the controller). `--record file.jsonl` saves
  every packet.
- `03-gazebo/scripts/udp_listen.py` is a stdlib receiver that prints the packet rate, the links,
  and the cube pose.

---

## 8. How to run (`03-gazebo/Justfile`)

Run `just -f 03-gazebo/Justfile <recipe>`. It uses the system `python3`, which ships the gz bindings,
plus PyYAML, NumPy, and Pillow. No venv.

| group | recipe | what it does |
|---|---|---|
| Setup | `setup` | `gz sim --versions`, imports the bindings, builds the worlds |
| | `build [control=velocity]` | regenerates `model.sdf` and the three worlds |
| Live talk | `run [scene]` | GUI plus controller, looping the trajectory |
| | `run-publish [scene] [addr]` | the same, plus streams `link-pose-v1` |
| Verification | `headless [scene]` / `verify` | headless run → `run.csv`, PNGs, `frames/`, mp4, `result.json`, PASS/FAIL |
| | `scenes` | all 3 modes headless → `out/03-gazebo/variants/<scene>.csv` |
| | `pid` | force-PID comparison → `variants/pid.csv`, then rebuilds velocity mode |
| | `compare [csvs]` | `tools/compare.py` overlays 01-mujoco and 03 → `compare.png` |
| Demo 04 physics half | `serve [scene] [addr]` | no window, loops, streams `link-pose-v1` |
| | `world [scene] [gui]` | world only, paused at home (`launch_world.py`) |
| | `control` | attaches the controller to a running world |
| | `publish-poses [addr]` | attaches the standalone pose publisher |
| | `record` | headless run, saves packets to `so101_pick_gazebo.jsonl` (port 15799) |
| | `listen [port] [seconds]` | UDP smoke test |
| Housekeeping | `stop` | `pkill -INT` any leftover `gz sim ... so101_pick` |

Every process must share `GZ_PARTITION` (default `so101`).

---

## 9. Outputs (`out/03-gazebo/`, current contents)

- `run.csv` (1501 rows) and `result.json` from `check_run.py`. PASS requires a lift > 2 cm and a
  final xy error ≤ 10 mm (`03-gazebo/scripts/check_run.py`):

  ```json
  "max_tracking_err_deg": {"shoulder_pan": 0.22, "shoulder_lift": 0.04, "elbow_flex": 0.06,
                           "wrist_flex": 0.1, "wrist_roll": 0.22, "gripper": 2.2},
  "cube_final": [0.20076, -0.10026, 0.015], "target": [0.2, -0.1, 0.015],
  "err_xy_m": 0.00081, "tilt_deg": 0.0, "yaw_mod90_deg": -0.01, "max_cube_z": 0.0695,
  "gripper_while_holding_rad": [0.187, 0.199], "success": true
  ```

  The gripper tracking error skips t = 5.0-11.6 s, the stretch where the gripper is deliberately
  commanded through the cube.
- `NN_<label>_{overview,closeup}.png` (9 moments × 2 cameras), `frames/frame_0001..0150.png`,
  `so101_pick_gazebo.mp4`.
- `compare.png`: overlay with 01-mujoco. It is older (11:29) than the current `run.csv` (11:37).
- `gz_headless.log`, `gz_gui.log`: server logs.
- `variants/`: ad-hoc tuning runs. `det_*` compare detectors, `pid` compares control modes,
  `render-only`, and `repeat_1..4` repeat runs (identical cube trajectories, so the setup is
  deterministic). `grip_v05 / v1.5 / v6.0` and `tw` are unlabelled. Judging by their names and
  results they vary the gripper speed limit and the pad twist. `grip_v05` fails: the cube is
  dropped, 189 mm off target.

---

## 10. Tuning notes, known issues, talking points

- **Same task, different engine, different gains.** MuJoCo's PD gains don't carry over to DART
  (`variants/pid.csv` FAILs). DART tracks well with a velocity servo plus a torque clamp, the same
  way a real STS3215 servo works. That illustrates the SPEC line "engines may need different gains".
- **Holding a grasp in DART vs MuJoCo.** The grasp depends on contact *manifold* quality, which is a
  collision-detector property, not the solver. ODE-in-DART and DART's own detector give about 46°
  of in-hand rotation, bullet about 4°. MuJoCo holds the cube with the same box pads. The
  "physics" choice is really several choices: integrator, constraint solver, and collision
  detector.
- **Known issue (as of now): the current `run.csv` still shows the cube tilting up to about 55° in
  the jaws during the carry** (tilt, not yaw; computed from `run.csv` t = 6.5-10.4 s). It only
  lands flat on release, which is why `result.json` says `tilt_deg 0.0`. `det_bullet.csv` (4.4°)
  was the best run so far. The other agent is iterating on `PAD_TWIST` (+0.2 → −0.2 rad) right now,
  so expect this to change. `tilt_deg` in `result.json` looks only at the final row, so it can't
  catch in-hand slip.
- **Visual ≠ collision.** Ogre2 draws the full STL meshes, while DART collides only 4 small jaw
  boxes. The rest of the arm can pass through the table and the cube with no contact. This is the
  in-engine version of demo 04's asset-correspondence point.
- **World reset breaks PosePublisher (gz-sim 8.15),** so looping uses `set_pose` instead
  (`controller.py:195`). `gz_initial_state.py`'s docstring still says it is "used by the looping GUI
  mode" after resets, which is stale. It now only matters at first load.
- **`build_world.py` comments reference `README, "what we tried"`, but `03-gazebo/README.md` does
  not exist yet** (and the SPEC expects each demo dir to have one).
- `launch_world.py` (`just world`) doesn't forward `--detector`. It falls back to the default
  `bullet`, which is fine unless you are comparing detectors.
- The headless EGL `dri2` warnings are harmless. The offscreen cameras still render (the PNGs and
  mp4 exist).
