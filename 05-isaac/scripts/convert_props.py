"""Convert the sim2real props (assets/props/<id>/model.glb) to USD for 05-isaac.

    scripts/isaac-python.sh scripts/convert_props.py [--force]

Uses Kit's asset converter (omni.kit.asset_converter, Assimp backend) and caches the result next to
the glb as assets/props/<id>/model.usd (assets/props/ is git-ignored, see common/SPEC.md). Already
converted props are skipped unless the glb is newer or --force is given. The converter keeps the glTF frame (+Y up, metres,
origin at the bottom-centre); run.py reads the layer's upAxis / metersPerUnit and applies the
glTF -> world rotation itself, so nothing here depends on converter flags that differ by version.
Missing glb files are skipped with a warning (the dressing contract says props are optional).
"""
from __future__ import annotations

import argparse
import asyncio
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ap = argparse.ArgumentParser()
ap.add_argument("--force", action="store_true", help="re-convert even if model.usd exists")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "MinimalRendering", "disable_viewport_updates": True,
                     "extra_args": ["--enable", "omni.kit.asset_converter"]})

import omni.kit.app  # noqa: E402
import omni.kit.asset_converter as conv  # noqa: E402
import yaml  # noqa: E402
from pxr import Usd, UsdGeom  # noqa: E402

TAG = "[05-isaac props]"
dressing = yaml.safe_load(open(ROOT / "common/scene.yaml")).get("dressing", {})
assets_root = ROOT / dressing.get("assets_root", "assets/props")


async def convert_one(src: Path, dst: Path) -> bool:
    ctx = conv.AssetConverterContext()
    ctx.ignore_animations = True
    ctx.ignore_camera = True
    ctx.ignore_light = True
    ctx.embed_textures = True
    ctx.export_preview_surface = False      # MDL (OmniPBR) materials for RTX
    task = conv.get_instance().create_converter_task(str(src), str(dst), None, ctx)
    ok = await task.wait_until_finished()
    if not ok:
        print(f"{TAG} FAILED {src}: {task.get_status()} {task.get_error_message()}")
    return bool(ok)


def describe(path: Path) -> dict:
    st = Usd.Stage.Open(str(path))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    rng = cache.ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedRange()
    return {"upAxis": str(UsdGeom.GetStageUpAxis(st)), "metersPerUnit": UsdGeom.GetStageMetersPerUnit(st),
            "bbox_min": [round(v, 4) for v in rng.GetMin()], "bbox_max": [round(v, 4) for v in rng.GetMax()]}


async def main():
    seen = set()
    for prop in dressing.get("props", []):
        src = assets_root / prop["asset"]
        if src in seen:
            continue
        seen.add(src)
        dst = src.with_suffix(".usd")
        if not src.exists():
            print(f"{TAG} skip {prop['name']}: {src} missing (run 'just props')")
            continue
        if dst.exists() and dst.stat().st_mtime >= src.stat().st_mtime and not args.force:
            print(f"{TAG} cached {dst.relative_to(ROOT)}")
            continue
        print(f"{TAG} converting {src.relative_to(ROOT)} -> {dst.name}")
        if await convert_one(src, dst):
            print(f"{TAG}   {json.dumps(describe(dst))}")


fut = asyncio.ensure_future(main())
while not fut.done():
    app.update()
fut.result()
app.close()
