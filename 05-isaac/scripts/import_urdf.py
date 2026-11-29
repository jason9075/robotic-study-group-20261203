"""Step 1: URDF -> USD with the Isaac Sim URDF importer (isaacsim.asset.importer.urdf).

Input (read-only):  assets/so101/so101_new_calib.urdf + assets/so101/assets/*.stl
Output:             05-isaac/model/so101/...usd   (link prim names == URDF link names)

The importer output is used as-is for visuals, links, joints and mass properties. Physics tweaks
(drive gains, jaw collision pads, solver settings) are applied at run time in run.py, so this
file only needs re-running if the URDF changes.
"""
import argparse
import os
import shutil
import sys
from pathlib import Path

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.app  # noqa: E402

em = omni.kit.app.get_app().get_extension_manager()
for ext in ("omni.scene.optimizer.core", "isaacsim.robot.schema", "isaacsim.asset.importer.urdf"):
    em.set_extension_enabled_immediate(ext, True)

from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig  # noqa: E402

HERE = Path(__file__).resolve().parent.parent
ROOT = HERE.parent
ap = argparse.ArgumentParser()
ap.add_argument("--urdf", default=str(ROOT / "assets/so101/so101_new_calib.urdf"))
ap.add_argument("--out", default=str(HERE / "model/so101"))
args, _ = ap.parse_known_args()

out = Path(args.out)
if out.exists():
    shutil.rmtree(out)
out.mkdir(parents=True)

cfg = URDFImporterConfig()
cfg.urdf_path = args.urdf
cfg.usd_path = str(out)
cfg.fix_base = True                 # arm is bolted to the table
cfg.merge_fixed_joints = False      # keep gripper_frame_link (and every URDF link name)
cfg.allow_self_collision = False
cfg.joint_drive_type = "force"
cfg.joint_target_type = "position"
print("config:", cfg)
try:
    usd = URDFImporter(cfg).import_urdf()
    print("IMPORTED:", usd)
    # the importer leaves the absolute build path in a doc string; keep the committed files path-free
    for f in out.rglob("*.usda"):
        txt = f.read_text()
        if str(ROOT) in txt:
            f.write_text(txt.replace(str(ROOT), "<repo>"))
    rc = 0 if usd else 1
except Exception as e:  # noqa: BLE001
    import traceback

    traceback.print_exc()
    rc = 1
app.close()
sys.exit(rc)
