#!/usr/bin/env python3
"""Start the Gazebo world only (PAUSED, arm at the home keyframe), for a separately started
controller / pose publisher. Ctrl-C stops it.

    python3 scripts/launch_world.py --scene matched|physics-only|render-only [--gui]

Scene modes (common/SPEC.md, demo 04):
  matched       cube exists in Gazebo (and in the renderer)
  physics-only  cube exists in Gazebo only -> the gripper is blocked by / lifts an invisible cube
  render-only   cube NOT spawned in Gazebo -> the gripper closes through the renderer's cube
On the Gazebo side matched and physics-only are the same world; the difference is whether the
external renderer (demo 04) draws its own cube.
"""
import argparse
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gzcommon as G  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--scene", choices=G.SCENES, default="matched")
ap.add_argument("--gui", action="store_true", help="server + Ogre2 GUI window (default: headless server)")
ap.add_argument("--control", choices=["velocity", "pid"], default="velocity")
ap.add_argument("--partition", help="gz transport partition (default $GZ_PARTITION or 'so101')")
a = ap.parse_args()
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
G.OUT.mkdir(parents=True, exist_ok=True)
log = G.OUT / f"gz_world_{a.scene}.log"
p = G.launch_server(a.scene, gui=a.gui, log_path=log, partition=a.partition, control=a.control)
print(f"[world] gz sim {'GUI' if a.gui else 'headless'} scene={a.scene} pid={p.pid} "
      f"partition={G.gz_env(a.partition)['GZ_PARTITION']} log={log}", flush=True)
print("[world] paused at t=0; start `just control` (or the GUI play button). Ctrl-C to stop.", flush=True)
try:
    while p.poll() is None:
        time.sleep(0.5)
except KeyboardInterrupt:
    pass
finally:
    G.stop_process(p)
