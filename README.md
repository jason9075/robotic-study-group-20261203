# Robotics Simulator: Physics & Rendering

Demo project for a study-group session on 2026-12-03. An **SO-101 robot arm** performs the same
pick-and-place task in several simulators to show the two engines inside every simulator:

- **The physics engine decides how the world moves**: joint dynamics, contact, friction, whether the grasp holds.
- **The rendering engine decides how the world looks**: lighting, materials, camera images.

The goal is not to tour each simulator's features, but to show how these two engines are
**split, combined and swapped**.

## Five combinations

| # | Directory | Physics | Rendering | Role |
|---|---|---|---|---|
| 1 | `01-mujoco/` | MuJoCo | MuJoCo native viewer | stock pairing |
| 2 | `02-mujoco-bevy/` | MuJoCo | **Bevy** | swap #1: same physics, new renderer |
| 3 | `03-gazebo/` | DART (Gazebo Harmonic) | Ogre2 | stock pairing |
| 4 | `04-gazebo-unreal/` | DART (Gazebo Harmonic) | **Unreal Engine 5.8** | swap #2: same physics, new renderer, plus the asset-correspondence problem |
| 5 | `05-isaac/` | PhysX | RTX | stock pairing |

## The engines only exchange poses

In the swapped combinations (2 and 4) the physics side sends the world pose of every URDF link
over UDP each frame (`link-pose-v1`, port 15700). The renderer only places meshes at those poses
and **contains no physics at all**. Because the interface is nothing but poses, MuJoCo can also
drive Unreal and Gazebo can drive Bevy.

```
physics (MuJoCo / Gazebo) ──UDP link-pose-v1──▶ renderer (Bevy / Unreal)
       ▲ trajectory.yaml                               ▼ pixels
       └──────── run.csv (measured state, used to compare physics engines)
```

## The asset-correspondence problem (demo 4)

Physics and rendering each own a copy of the scene. What happens when they disagree:

| Mode | Gazebo (physics) | Unreal (rendering) | What you see |
|---|---|---|---|
| `matched` | cube | cube | normal pick-and-place |
| `render-only` | — | cube | the gripper closes through the cube: visible but not touchable |
| `physics-only` | cube | — | the gripper is blocked by and lifts something invisible: touchable but not visible |

## Shared contract

Every demo follows [`common/SPEC.md`](common/SPEC.md): one world frame, one scene
(`common/scene.yaml`), one joint trajectory (`common/trajectory.yaml`), and one log format
(`out/<demo>/run.csv`). `tools/compare.py` overlays the logs to compare the physics engines.

## Running

The root `Justfile` delegates to each demo's own `Justfile`:

```bash
just                    # list root recipes
just mujoco viewer      # 01: MuJoCo physics + MuJoCo viewer
just bevy live          # 02: MuJoCo physics + Bevy renderer
just gazebo run         # 03: DART physics + Ogre2 (gz sim GUI)
just unreal run         # 04: DART physics + Unreal
just isaac run          # 05: PhysX + RTX
just mujoco             # no recipe: list that demo's recipes
just verify-all         # headless verification of every demo, one at a time
just compare            # overlay every run.csv -> out/compare/compare.png
```

Requirements: Linux, an NVIDIA GPU (Isaac Sim / Unreal), `uv`, `just`, a Rust toolchain,
Gazebo Harmonic, Isaac Sim 6.0, Unreal Engine 5.8.

Never run Isaac Sim and Unreal at the same time on a 12 GB GPU.

## License

The project code is [MIT](LICENSE). The SO-101 description and meshes in `assets/so101/` come from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) under Apache-2.0
(see `assets/so101/LICENSE`); MJCF / SDF / USD / FBX files derived from them remain Apache-2.0.
