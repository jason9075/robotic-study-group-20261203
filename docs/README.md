# Demo configuration docs

One page per demo, describing how it is wired: which component is the physics engine, which is the
renderer, how the SO-101 URDF becomes each engine's model format, the physics and rendering
settings actually used (with file references), and how to run it.

| Doc | Physics | Rendering | Notes |
|---|---|---|---|
| [01-mujoco.md](01-mujoco.md) | MuJoCo | MuJoCo native viewer | also authors the shared `scene.yaml` / `trajectory.yaml` |
| [02-mujoco-bevy.md](02-mujoco-bevy.md) | MuJoCo | Bevy | swap #1: renderer replaced, fed by `link-pose-v1` |
| [03-gazebo.md](03-gazebo.md) | DART (Gazebo Harmonic) | Ogre2 | provides the physics half of demo 04 |
| [04-gazebo-unreal.md](04-gazebo-unreal.md) | DART (Gazebo Harmonic) | Unreal Engine 5.8 | swap #2 + asset-correspondence scene modes |
| [05-isaac.md](05-isaac.md) | PhysX | RTX | |

**Sim2real dressing** (02, 04, 05): the optional realistic desk, YCB / Poly Haven props, indoor HDRI
and painted-wood cube are specified once in `common/scene.yaml` (`dressing:`, contract in
[`../common/SPEC.md`](../common/SPEC.md)); each renderer's doc has a sim2real section
([02 §10](02-mujoco-bevy.md#10-sim2real-dressing---dressing-sim2real), [04](04-gazebo-unreal.md#sim2real-dressing-strategy-3-on-purpose), [05 §10](05-isaac.md#10-sim2real-dressing-05-isaacsim2realpy)). `just props` downloads
the assets, `just sim2real` renders the three-renderer comparison.

The contract every demo follows (frames, scene, trajectory, CSV log, `link-pose-v1`) is
[`../common/SPEC.md`](../common/SPEC.md).

## Model pipeline at a glance

```
assets/so101/so101_new_calib.urdf + STL
 ├─▶ MJCF            01-mujoco/scripts/build_mjcf.py         (MuJoCo)
 ├─▶ SDF             03-gazebo/scripts/build_world.py        (Gazebo / DART)
 ├─▶ USD             05-isaac/scripts/import_urdf.py         (Isaac Sim / PhysX)
 ├─▶ meshes in-app   02-mujoco-bevy/src/urdf.rs, stl.rs      (Bevy, visuals only)
 └─▶ glTF → .uasset  04-gazebo-unreal/unreal/tools/          (Unreal, visuals only)
```

Renderers fed by `link-pose-v1` (Bevy, Unreal) only need the URDF's visual meshes and origins;
they never load a physics model.
