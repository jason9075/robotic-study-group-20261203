# Demo 04: Gazebo computes physics, Unreal 5.8 draws the picture

The same SO-101 cube-grasping task. **Physics** is handled by Gazebo Harmonic (DART, 2 ms per step, reusing `03-gazebo`,
no window), **rendering** by Unreal Engine 5.8 (Lumen). The two sides share no code or scene files; between them there is only one
UDP line: `link-pose-v1` (see `common/SPEC.md`).

```
 ┌────────────── Physics: Gazebo (gz sim -s --headless-rendering) ──────────────┐
 │ 03-gazebo/scripts/controller.py                                              │
 │   trajectory.yaml → joint targets every 2 ms → DART computes gravity,        │
 │   contact, grasping                                                          │
 │   run.csv (100 Hz, measured values)                                          │
 │ 03-gazebo/scripts/pose_publisher.py (built into controller --publish)        │
 │   /world/so101_pick/pose/info → world pose of every URDF link + cube         │
 └──────────────────────────────────────┬───────────────────────────────────────┘
                                        │ UDP 127.0.0.1:15700, JSON, ~55 Hz
                                        │ {"schema":"link-pose-v1","source":"gazebo-dart",
                                        │  "links":{...8 URDF links...},"objects":{"cube":...}}
 ┌──────────────────────────────────────▼───────────────────────────────────────┐
 │ Rendering: Unreal 5.8 (unreal/SimArm, -game)                                 │
 │   AArmRenderBridge: drain the socket, use only the latest packet             │
 │   → SimArm::ToUnreal() (right-handed meters → left-handed centimeters)       │
 │   → place each link's StaticMesh → Lumen renders the image                   │
 │   No physics, no collision; the cube is drawn only if its own scene          │
 │   has a linkpose:cube actor                                                  │
 └──────────────────────────────────────────────────────────────────────────────┘
```

| | Who is responsible | Files |
|---|---|---|
| How joints move, whether the cube is grasped, whether it drops | Gazebo / DART | `../03-gazebo/` (unchanged by this demo) |
| Arm appearance, lighting, cameras, on-screen text | Unreal | `unreal/SimArm/` |
| Interface | `link-pose-v1` + the same URDF/STL | `03-gazebo/scripts/pose_publisher.py` → `unreal/SimArm/Source/SimArm/LinkPose.{h,cpp}` |
| Wiring the three processes together | This folder | `scripts/run_demo.sh`, `Justfile` |

The rendering side only needs the URDF + meshes (to know which meshes hang on each link) and needs no physics model at all;
the physics side does not even know whether anyone is watching. So either side can be swapped without touching the other (see the MuJoCo bonus at the end).

## How to run

```bash
cd 04-gazebo-unreal
just setup                       # first time: check Gazebo, build the Unreal project, import meshes (~6 minutes, CPU)
just run                         # live demo: matched, Unreal with a window, Gazebo headless looping playback
just run render-only             # or just run scene=render-only; a second argument closeup switches to the close-up camera
just run physics-only closeup
just verify matched              # windowless verification: Unreal -RenderOffscreen + one Gazebo run, screenshots + run.csv
just verify-all                  # three modes × (5 overview + 2 closeup shots) + summary.json, ~5 minutes
just summary                     # read the three run.csv files and write out/04-gazebo-unreal/summary.json
just mujoco                      # bonus: the same Unreal fed by MuJoCo's packets instead (window)
just mujoco-shots                # bonus: windowless version
just stop                        # clean up leftover Unreal / gz (only touches GZ_PARTITION=so101_04)
```

Order of `just run`: Unreal starts first (cold start ~25 seconds; it is ready when `ArmRenderBridge: mode=` appears in the log),
then `gz sim` headless + the controller (loops the trajectory; `--publish` has the pose publisher built in). Closing the Unreal window shuts everything down.
Gazebo uses its own `GZ_PARTITION=so101_04`, so it does not clash with the 03 demo.

`just verify` likewise starts Unreal first (offscreen), waits until it is ready, then runs Gazebo **once** (15 s of sim time, RTF ≈ 0.98).
Unreal takes screenshots when the packet `sim_time` passes 2.6 / 5.7 / 8.2 / 11.8 / 14.9 s (5.7 s just grasped, 8.2 s carrying),
and exits by itself when done.

## Three scene modes: the asset correspondence problem

Physics and rendering **each own a scene**. The arm exists on both sides (both are generated from the same URDF),
but "environment objects" such as the cube and the table have to be placed by each side separately. Whenever the two sides are out of sync, you get the following:

| Mode | Gazebo scene | Unreal scene | Picture (Unreal) | `run.csv` (measured by Gazebo) |
|---|---|---|---|---|
| `matched` | Has cube | Has cube, position follows the packets | Normal pick up, carry over, put down | Gripper stops at 0.19–0.20 rad (held open by the cube), cube z rises to 0.070 m, placement error 0.35 mm |
| `render-only` | **No** cube | Has cube, static at the start position (no cube in the packets either) | The gripper closes straight **through** the cube, which stays in place: visible but not touchable | Gripper closes to the command value −0.150 rad (nothing blocks it); cube columns are all `nan` (the physics world has no cube at all) |
| `physics-only` | Has cube | **No** cube (deleted at startup; the packet's cube finds no actor, so it is not drawn) | The gripper stops half open, as if pinching air, lifts and puts down: touchable but not visible | **Exactly the same** as `matched` (gripper 0.19–0.20 rad, cube z 0.070 m, error 0.35 mm) |

The most interesting point from the CSV: **`physics-only`'s run.csv is identical to `matched`'s**. Physics neither knows nor cares
what the rendering side draws; "invisible" happens only on the rendering side, and no physics log can catch it. Conversely, in `render-only` Unreal's cube
**does not appear in any log**: it exists only in the rendering side's scene, and the physics-side CSV only shows "the gripper closed all the way".
So this class of bug can only be caught by "watching the picture + checking the log", which is exactly how the problem of each side owning its own scene becomes visible.

(The `render-only` CSV is Gazebo's world, which has no cube, so the cube columns are `nan`, not "static at 0.015 m".
The static cube exists only in Unreal's picture.)

### What are the solutions (presentation material)

1. **Duplicate collision into physics**: for everything in the rendering scene that should be "touchable", place a corresponding collision
   on the physics side (usually simplified geometry: box / convex hull). This demo's `matched` does exactly that:
   `common/scene.yaml` is the single source; 03's `build_world.py` generates the SDF and Unreal's `ue_import_assets.py` generates the level.
   The upside is fully deterministic, replayable physics; the cost is maintaining two scenes together (same name, position, size), and missing one turns into render-only / physics-only.
   Isaac Sim / USD's approach is to have the same prim carry both visual and collision, collapsing "two copies" into one file.
2. **Renderer-owned collision**: the environment already lives in the rendering engine (e.g. Unreal's large maps, terrain),
   and the physics side asks the rendering side when needed. The drone project in `~/projects/uav-world` works this way: Unreal returns render-event /
   `ground_query` (cast a ray downward to get ground height) to the physics side, so the physics side does not need the whole map's mesh. Suitable for large scenes that need only a few queries
   (ground height, ray cast); the cost is that physics depends on the rendering side being online, adds latency, and can no longer be replayed on its own.
3. **Ignore**: accept that only one side has it. Pure decoration (trees, sky, distant buildings) living only on the rendering side is perfectly reasonable (that is render-only,
   but nobody tries to grasp it); invisible debug triggers / safety zones living only on the physics side are also reasonable (physics-only).
   The point is to decide this **deliberately**, not to miss it by accident.

This demo's design makes the "deliberate" part of option 3 visible: the packet's `objects` are what the physics side knows about, and the rendering side only draws things that have an actor with the same name
(tag `linkpose:<name>`) in its own scene; anything unmatched is written to `objects_not_drawn` in `unreal_status.json`.

## Verification results (2026-11-29, RTX 3080 Ti)

All produced by `just verify-all` and `just mujoco-shots`, in `out/04-gazebo-unreal/`:

- `matched_t08.20.png`, `render-only_t08.20.png`, `physics-only_t08.20.png`: carrying the cube (overview camera);
  `*_closeup_t05.70.png`: close-up just as the gripper closes (in the render-only one you can see the gripper inside the cube). Each mode also has 2.6 / 5.7 / 11.8 / 14.9 s.
- `modes_grid.png`: three modes × (close-up 5.7 s, wide 8.2 s) grid.
- `<mode>/run.csv` (SPEC format, 1501 rows), `<mode>/summary.json`, `summary.json`: the numbers in the table above.
- `<mode>/unreal_<camera>/unreal_status.json`: how many packets Unreal received, which links it saw, whether the cube was drawn.
  render-only's `objects_drawn` is empty (no cube in the packets), and physics-only's `objects_not_drawn` is `["cube"]`.
- Window mode has been run on DISPLAY :0 (`render-only/live/unreal_render-only_after35s.png`, second loop, sim_time 20.7 s),
  and no processes were left behind at the end.

## Bonus: the same Unreal, with MuJoCo as physics

`just mujoco-shots`: not a single line of Unreal changes; the physics side becomes `01-mujoco/run.py --publish`.
`out/04-gazebo-unreal/mujoco_matched_t08.20.png` (packet `source: mujoco`) and `matched_t08.20.png`
(`source: gazebo-dart`) look almost identical; `same_renderer_two_physics.png` puts them side by side. The protocol decouples physics from rendering.

## Known limitations

- Gazebo's poses come from SceneBroadcaster's `pose/info`, at about 55 Hz (not exactly 60).
- Unreal screenshots are triggered when "the packet sim_time crosses the given value", so the sim_time in the picture is ≤ 1 packet later than requested (e.g. 8.210 s).
- Unreal has only two cameras, overview / closeup, whose viewpoints differ from Gazebo's Ogre2 cameras (Unreal looks from the +y side, Gazebo from the −y side),
  so they look left-right reversed compared with `out/03-gazebo/*.png`; this is camera placement, not mirroring (the coordinate conversion is verified by `just -f unreal/Justfile probe`).
- The controller writes `gz sim`'s log to `out/03-gazebo/gz_headless.log` (decided by 03's code).
- For Unreal-side details (mesh pipeline, coordinate conversion, parameters) see `unreal/README.md`.
