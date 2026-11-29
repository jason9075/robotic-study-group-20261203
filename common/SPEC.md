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

## Progress

Post a one-line progress message at milestones with `tools/notify.sh "<demo>: <what happened>"`.
Never print or commit `.env`.
