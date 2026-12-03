# Robotics Simulator: Physics & Rendering

Demo project for the study group (2026-12-03). The same **SO-101 robot arm** performs **the same pick-and-place task** in different simulators,
to show that every simulator actually contains two engines:

- **The physics engine decides how the world moves**: joint dynamics, contact, friction, whether the gripper actually holds the object.
- **The rendering engine decides what the world looks like**: lighting and shadows, materials, camera images.

The point is not to tour each simulator's features, but to show how these two engines can be **separated, combined, and swapped**.

## Five combinations

| # | Directory | Physics | Rendering | Role |
|---|---|---|---|---|
| 1 | `01-mujoco/` | MuJoCo 4.0.1 (2 ms) | MuJoCo built-in viewer | Stock pairing |
| 2 | `02-mujoco-bevy/` | MuJoCo (reuses 01) | **Bevy 0.20.1** | Renderer swap #1: physics unchanged, different renderer |
| 3 | `03-gazebo/` | DART (Gazebo Harmonic, 2 ms) | Ogre2 | Stock pairing |
| 4 | `04-gazebo-unreal/` | DART (reuses 03) | **Unreal Engine 5.8** | Renderer swap #2, plus the "asset correspondence" problem |
| 5 | `05-isaac/` | PhysX (Isaac Sim 6.2.0-rc.14, 2 ms, TGS) | RTX | Stock pairing |

Each directory has its own `Justfile` and `README.md`; detailed setup is in [`docs/`](docs/README.md).

## Only "poses" travel between the two engines

In the renderer-swap combinations (2, 4), the physics side sends the world-frame pose of every URDF link over UDP each frame
(`link-pose-v1`, default `127.0.0.1:15700`). The rendering side only places meshes at those poses and
**has no physics at all** (no rigid bodies, collision, gravity, or kinematics).

```
Physics (MuJoCo / Gazebo-DART) ──UDP link-pose-v1──▶ Rendering (Bevy / Unreal)
      ▲ common/trajectory.yaml                           ▼ image
      └──── out/<demo>/run.csv (measured state, used to compare physics engines)
```

- The rendering side only needs URDF + STL (`assets/so101/`), not a physics model.
- The physics side only needs collision geometry; to it the STL is just appearance (in 01/03/05 the collision shapes are box pads on the gripper).
- The only contract between the two sides is [`common/SPEC.md`](common/SPEC.md): the same world frame (Z up, meters, quaternions `[w,x,y,z]`),
  the same scene (`common/scene.yaml`), the same joint trajectory (`common/trajectory.yaml`), and the same log format (`run.csv`).

## Two "swap" stories

**Story one: same physics, different renderer (01 → 02).**
The same MuJoCo simulation is first viewed in MuJoCo's own viewer; then the viewer is turned off (`--no-render`)
and a zero-physics Bevy program written in Rust receives `link-pose-v1` and draws it. The arm motion is identical; only the lighting, materials, and table change.
You can even skip physics entirely and replay the recorded `common/recordings/so101_pick.jsonl` (`just bevy replay`) —
the renderer cannot tell the difference, because it only ever looks at poses.

**Story two: same renderer, different physics (04's Unreal driven by both Gazebo and MuJoCo).**
The same Unreal build is first driven by Gazebo-DART (`just unreal scene=matched`), then closed and driven by MuJoCo instead (`just unreal mujoco`).
Not a single line of Unreal changes; the on-screen `source:` changes from `gazebo-dart` to `mujoco`
(comparison image: `out/04-gazebo-unreal/same_renderer_two_physics.png`).
Conversely, look at the three stock pairings (01 / 03 / 05): same trajectory, same cube, and the three physics engines give results that are almost but not exactly the same.
The differences are all recorded in `run.csv` and overlaid with `just compare`:

| Engine | Cube final xy error | Max lift z | Arm joint tracking RMS | Notes |
|---|---|---|---|---|
| 01 MuJoCo | 0.0 mm | 0.068 m | 0.0076 rad | The trajectory was generated with IK inside MuJoCo |
| 03 Gazebo-DART | 0.3–0.4 mm | 0.070 m | 0.00002–0.00003 rad | Velocity-command servo mode, nearly ideal tracking |
| 04 DART→Unreal (matched) | 0.3 mm | 0.070 m | 0.00000 rad | Same physics as 03; Unreal does not affect physics |
| 05 Isaac-PhysX | 0.4 mm | 0.069 m | 0.0074 rad | Same PD gains as 01 |

(Numbers from the 2026-11-29 reruns, before and after the sim2real dressing; see `out/compare/summary.md` and `out/compare/compare.png`.
01 and 05 are bit-for-bit repeatable; Gazebo steps against the wall clock, so 03/04 vary by a few hundredths of a millimetre between runs.)
Details worth mentioning live: the gripper closing angle is about 0.19 rad in MuJoCo and about 0.20 rad in DART/PhysX;
DART has no torsional friction, so 03 has to make the gripper pads parallel, otherwise the cube rotates 16–48 degrees inside the gripper (`just gazebo pads-original`).

## The asset correspondence problem (demo 4)

Physics and rendering each own their own copy of the scene. What happens when they disagree:

| Mode | Gazebo (physics) | Unreal (rendering) | What you see | Evidence in `run.csv` |
|---|---|---|---|---|
| `matched` | Has cube | Has cube | Normal pick and place | Gripper stops at ~0.20 rad, cube lifted to 0.070 m |
| `render-only` | — | Has cube | Gripper passes straight through the cube: **visible but not touchable** | Gripper closes to -0.150 rad (command limit), cube columns are all NaN |
| `physics-only` | Has cube | — | Gripper is blocked by something invisible and carries it away: **touchable but not visible** | Identical to matched |

```bash
just unreal scene=matched
just unreal scene=render-only
just unreal scene=physics-only
```

Three strategies to resolve it (details in the 04 README): copy the collision information to the physics side, let the rendering side own collision and report back (render-event / ground query),
or deliberately ignore it (purely visual objects).

## Sim2real dressing (02, 04, 05)

The renderer demos can also draw the task the way a USB webcam on a tripod would see it on a real
desk, to show how far each renderer gets toward a photo when it is given the same assets:

![Same webcam camera, three renderers](out/sim2real/renderers_side_by_side.png)

*(`out/` is not in git: `just props` then `just sim2real` regenerates the image above, ~5 min.)*
*The 04 arm is slightly further along than 02/05: Gazebo's velocity servo follows the trajectory with ~0 lag,
MuJoCo's and PhysX's PD servos trail it by ~38 ms. That is physics, not a clock offset ([docs/04](docs/04-gazebo-unreal.md)).*

- **What is added**, all specified once in `common/scene.yaml` (`dressing:`, contract in [`common/SPEC.md`](common/SPEC.md)):
  an oak-veneer PBR desk top, 8 real-world tabletop objects (6 YCB benchmark scans: cracker box, soup can,
  mustard bottle, banana, apple, mug; 2 Poly Haven models: potted plant, screwdrivers), an indoor workshop
  HDRI for image-based lighting and background, one key light for contact shadows, a red-painted wooden look
  for the 3 cm cube, green tape around the target, and a shared `real` camera (1280x720, 70° horizontal FOV).
- **Physics is untouched.** Only the look changes: the cube's size, mass and friction, its start/target,
  the trajectory and every `run.csv` stay the same (05's dressed `run.csv` is byte-identical to the bare one).
  Props sit at least 11 cm outside the arm's swept footprint (`just props-layout` checks it).
- **Why the props are render-only in 04.** Gazebo never sees them; they exist only in Unreal. That is the
  third strategy of the asset-correspondence problem above, used on purpose: purely visual objects that are
  out of reach can be ignored by physics. 05 owns both engines, so it gives the boxy props static colliders anyway.
- **Optional.** Without `assets/props/` every demo prints one warning line and draws the bare scene.

```bash
just props                          # download YCB + Poly Haven assets into assets/props/ (git-ignored, idempotent)
just bevy shots-sim2real            # 02 stills; `just bevy live` is dressed by default, `--dressing bare` for the old look
just unreal real                    # 04 live, webcam view (after `just props`, re-import once: just -f 04-gazebo-unreal/unreal/Justfile assets)
just isaac sim2real                 # 05 dressed headless run + RTX and path-traced (512 spp) webcam stills
just sim2real                       # all three webcam stills at t = 8.2 s -> out/sim2real/renderers_side_by_side.png
```

Wrap anything that starts Unreal or Isaac in `flock /tmp/study-group-gpu.lock ...` when scripting
(`just sim2real` already does), so the two never share the GPU.

**Licences.** YCB objects: CC BY 4.0 (Calli et al., cite the YCB benchmark). Poly Haven models, HDRI
and textures: CC0. Full attribution and the citation: [`assets/PROPS_ATTRIBUTION.md`](assets/PROPS_ATTRIBUTION.md).

## How to run

The root `Justfile` only forwards to each demo's own `Justfile`:

```bash
just                         # list root recipes
just mujoco viewer           # 01: MuJoCo physics + MuJoCo viewer (for --loop use 01's recipe)
just bevy live               # 02: MuJoCo physics (headless) + Bevy window
just bevy replay             # 02: no physics, replay recorded poses into Bevy
just gazebo run              # 03: DART physics + gz sim GUI (Ogre2), looping
just unreal scene=matched    # 04: headless Gazebo + Unreal window; scene=matched|render-only|physics-only
just unreal mujoco           # 04 bonus: the same Unreal driven by MuJoCo instead
just isaac run               # 05: Isaac Sim window (PhysX + RTX), looping
just isaac colliders         # 05: same as above, with the gripper collision boxes drawn in blue
just mujoco                  # no recipe given: list all recipes of that demo

just verify-all              # run each demo's headless verification in sequence (GPU-heavy ones never run concurrently), then compare
just compare                 # overlay run.csv of 01/03/04-matched/05 -> out/compare/compare.png + summary.md
just stop                    # clean up processes demos may have left behind
just props                   # download the sim2real dressing (YCB + Poly Haven) into assets/props/ (optional)
just props-layout            # check the dressing layout and draw out/sim2real/layout.png
just sim2real                # Bevy / Unreal / Isaac webcam stills side by side -> out/sim2real/renderers_side_by_side.png
just notify "message"        # post a one-line progress message to Discord (webhook is in .env; do not print it)
```

First-time use: `just setup` (sim2real assets via `just props`, 01's uv environment, 03's Gazebo check, 02's Bevy build).
04's Unreal project additionally needs `just unreal setup` (the first build and mesh import take several minutes).

Requirements: Linux, NVIDIA GPU (this machine: RTX 3080 Ti 12 GB), `uv`, `just`, Rust, Gazebo Harmonic (gz-sim 8),
Isaac Sim (`~/isaacsim`, actually 6.2.0-rc.14), Unreal Engine 5.8 (`~/Downloads/UnrealEngine`).

### Arm sweeps a block wall

From the repository root, run `just bevy wall`, `just unreal wall`, or `just isaac wall`. Twelve blocks stand on the table in four columns and three layers. The arm holds still for 1.5 seconds, sweeps through the wall, and the scene resets after each round. Bevy and Unreal receive each block's position and rotation from MuJoCo; Isaac simulates the same initial layout and joint trajectory with PhysX. The scene is defined in `common/wall.yaml`.

## Live demo notes

**Suggested order**

1. `just mujoco viewer` — stock pairing, so everyone understands the task first.
2. `just bevy live` — the same MuJoCo physics, rendered by Bevy instead. Then `just bevy replay` to show that "the renderer only sees poses".
3. `just gazebo run` — the second physics engine (DART).
4. `just gazebo stop`, then `just unreal scene=matched` → `render-only` → `physics-only`. Close the previous one before each switch.
5. Only **after closing Unreal (`just stop`)** start `just isaac run`.
6. Finish by showing `out/compare/compare.png`.

**VRAM / resources**

- **Never run Isaac Sim and Unreal at the same time** (12 GB VRAM; Isaac uses about 3.2 GB while rendering, the Unreal editor more, and together with screen recording it easily runs out).
- Only one process can bind UDP 15700 at a time. If Bevy and Unreal must receive simultaneously, change `--listen` / the port.
- Gazebo in 03/04 is isolated with `GZ_PARTITION` (03 defaults to `so101`, 04 uses `so101_04`), but running only one at a time is still recommended.
- Cold start times: Isaac Sim 1–2 minutes the first time (shader compilation), about 10 seconds afterwards; Unreal about 25 seconds (about 90 seconds the first time).
  **Warm each one up once before going on stage.**
- After each segment run `just stop`, then confirm with `nvidia-smi` that VRAM is back to ~0.5 GB.

**Pre-recorded fallbacks** (`out/` is not in git; rerunning `just verify-all` locally before the talk regenerates it)

| demo | Fallback |
|---|---|
| 01 | `out/01-mujoco/so101_pick.mp4`, `out/01-mujoco/0*.png` |
| 02 | `just bevy replay` (needs no physics, only the recorded `common/recordings/so101_pick.jsonl`); screenshots `out/02-mujoco-bevy/*/shot_*.png` |
| 03 | `out/03-gazebo/so101_pick_gazebo.mp4`, `out/03-gazebo/0*.png` |
| 04 | Screenshots of the three modes `out/04-gazebo-unreal/{matched,render-only,physics-only}_*.png`, `modes_grid.png` (no video) |
| 05 | `out/05-isaac/so101_pick.mp4`, `out/05-isaac/0*.png` |
| Comparison | `out/compare/compare.png`, `out/compare/summary.md` |

## Talk slides

`slides/index.html` is the HTML deck for the talk, published at
<https://jason9075.github.io/robotic-study-group-20261203/> on every push to `main` that changes
the deck or its media. The demo recordings and
figures it embeds are committed in `slides/media/`, so a fresh clone plays them without running any
engine. After re-recording a demo, refresh them from `out/` and commit the result:

```bash
just slides                      # slides/collect_media.sh, then serve on http://127.0.0.1:8123/
just dev                         # serve slides and synced speaker notes on the LAN
```

For a talk, open the **Presenter** URL printed by `just dev` on the computer driving the
display. On a phone connected to the same network, open the printed **LAN notes** URL to
follow the current slide's speaker notes. Swipe left or right to browse notes manually, and
tap **跟隨講者** (follow presenter) to resume syncing. Use **LAN slides** to browse the slides with the same
gestures or the navigation buttons. Use `just dev 8124` to choose another port.

Opening `slides/index.html` directly from disk also works. Keys: arrows / space / `I J K L` to navigate, `N` speaker notes (Traditional Chinese), `P` presenter
window with timer, `F` fullscreen. Slides 6 and 12 are interactive: the discrete-timestep demo
(Chapter 3) and the coupled vs. decoupled rendering-bottleneck demo (Chapter 5) run in the browser
with their own integrators; no physics engine is involved. A missing video shows a placeholder
naming the expected file.

## License

Project code is [MIT](LICENSE). The SO-101 description files and meshes in `assets/so101/` come from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (Apache-2.0, see `assets/so101/LICENSE`);
the MJCF / SDF / USD / FBX derived from them remain Apache-2.0.
The sim2real dressing assets (YCB objects, CC BY 4.0; Poly Haven models, HDRI and textures, CC0) are not in git:
`just props` downloads them into `assets/props/`; attribution and the YCB citation are in [`assets/PROPS_ATTRIBUTION.md`](assets/PROPS_ATTRIBUTION.md).
