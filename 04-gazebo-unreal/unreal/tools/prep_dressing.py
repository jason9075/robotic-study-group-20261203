# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy>=1.26", "pyyaml>=6"]
# ///
"""Resolve the sim2real dressing (common/scene.yaml -> dressing:) into an Unreal import plan.

Plain Python, CPU only; runs before tools/ue_import_assets.py (scripts/import_assets.sh).

Reads (never edits):  common/scene.yaml, assets/props/** (downloaded by `just props`, git-ignored)
Writes:               04-gazebo-unreal/unreal/SimArm/Robot/dressing_plan.json   (git-ignored)

The plan holds absolute paths of the files that EXIST and a `missing` list for those that do not, so
the Unreal side never has to guess: a missing prop is skipped, a missing texture becomes the plain
`roughness` / `base_color_srgb` numbers, a missing HDRI keeps the template's sky (SPEC "Fallback").

HDRI calibration. Unreal reads the HDR values as luminance (cd/m^2) and the key light as lux, both
through one auto exposure. Poly Haven HDRIs are not absolutely calibrated, so the plan scales the
HDRI (sky light AND visible backdrop, the same factor) such that its irradiance on the desk top
equals FILL_RATIO x the key light's, times scene.yaml `hdri.intensity`. That keeps the key/fill
ratio of an ordinary office (direct key + bright room bounce) independent of the HDRI chosen.
`exposure_ev100` is the matching manual exposure (incident-meter reading of the desk illuminance).
"""

from __future__ import annotations

import argparse
import json
import math
import struct
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DEFAULT_SCENE = REPO / "common/scene.yaml"
DEFAULT_OUT = HERE.parent / "SimArm/Robot/dressing_plan.json"
FILL_RATIO = 0.5  # HDRI irradiance on the desk / key-light irradiance on the desk


def read_hdr(path: Path) -> np.ndarray:
    """Radiance RGBE (.hdr), flat or new-style RLE, '-Y H +X W' orientation -> float32 (H, W, 3)."""
    data = path.read_bytes()
    pos = 0
    width = height = None
    while True:  # header lines up to an empty line, then the resolution line
        end = data.index(b"\n", pos)
        line = data[pos:end].decode("ascii", "replace").strip()
        pos = end + 1
        if line == "":
            end = data.index(b"\n", pos)
            parts = data[pos:end].decode().split()
            pos = end + 1
            if parts[0] != "-Y" or parts[2] != "+X":
                raise ValueError(f"unsupported HDR orientation {parts}")
            height, width = int(parts[1]), int(parts[3])
            break
    buf = np.frombuffer(data, dtype=np.uint8)
    rgbe = np.empty((height, width, 4), dtype=np.uint8)
    for y in range(height):
        if 8 <= width < 32768 and buf[pos] == 2 and buf[pos + 1] == 2 and (buf[pos + 2] & 0x80) == 0:
            pos += 4  # new-style RLE: 4 planes, each run-length coded
            for c in range(4):
                x = 0
                row = rgbe[y, :, c]
                while x < width:
                    count = int(buf[pos])
                    pos += 1
                    if count > 128:
                        count -= 128
                        row[x:x + count] = buf[pos]
                        pos += 1
                    else:
                        row[x:x + count] = buf[pos:pos + count]
                        pos += count
                    x += count
        else:  # flat scanline
            rgbe[y] = buf[pos:pos + 4 * width].reshape(width, 4)
            pos += 4 * width
    e = rgbe[..., 3].astype(np.int32)
    scale = np.where(e > 0, np.ldexp(1.0, e - 136), 0.0).astype(np.float32)  # 2^(e-128) / 256
    return rgbe[..., :3].astype(np.float32) * scale[..., None]


def horizontal_irradiance(img: np.ndarray) -> float:
    """Luminous irradiance of the upper hemisphere on an upward-facing plane (equirect, row 0 = up)."""
    h, w, _ = img.shape
    lum = 0.2126 * img[..., 0] + 0.7152 * img[..., 1] + 0.0722 * img[..., 2]
    elev = (0.5 - (np.arange(h) + 0.5) / h) * math.pi  # +pi/2 at the top row
    d_omega = (2 * math.pi / w) * (math.pi / h) * np.cos(elev)  # pixel solid angle
    cos_theta = np.clip(np.sin(elev), 0.0, None)  # angle to the zenith
    return float((lum.sum(axis=1) * d_omega * cos_theta).sum())


def glb_has_normals(path: Path) -> bool:
    """True if every primitive carries NORMAL. The YCB scans do not: Unreal's glTF importer then makes
    flat (faceted) normals, so the import script asks it to recompute smooth ones instead."""
    data = path.read_bytes()
    (json_len,) = struct.unpack_from("<I", data, 12)
    gltf = json.loads(data[20:20 + json_len])
    return all("NORMAL" in p["attributes"] for m in gltf.get("meshes", []) for p in m["primitives"])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()

    dressing = (yaml.safe_load(args.scene.read_text()) or {}).get("dressing")
    plan: dict = {"schema": "simarm-dressing-plan-v1", "present": False, "missing": []}
    if not dressing:
        plan["missing"].append("scene.yaml has no dressing: section")
    else:
        root = (REPO / dressing["assets_root"]).resolve()
        plan["assets_root"] = str(root)
        missing = plan["missing"]

        def existing(rel: str) -> str | None:
            p = root / rel
            if p.is_file():
                return str(p)
            missing.append(str(Path(dressing["assets_root"]) / rel))
            return None

        props = []
        for prop in dressing.get("props", []):
            glb = existing(prop["asset"])
            if glb is None:
                continue
            asset_id = Path(prop["asset"]).parts[0]
            meta_path = root / asset_id / "meta.json"
            meta = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
            props.append({**prop, "id": asset_id, "glb": glb, "bbox_size_zup": meta.get("bbox_size_zup"),
                          "has_normals": glb_has_normals(Path(glb))})
        plan["props"] = props

        key = dressing["key_light"]
        d = np.asarray(key["direction"], dtype=float)
        key_on_desk = key["illuminance_lux"] * max(0.0, -d[2] / np.linalg.norm(d))

        hdri = dict(dressing["hdri"])
        hdri_file = existing(hdri["file"])
        if hdri_file:
            e_hdri = horizontal_irradiance(read_hdr(Path(hdri_file)))
            hdri.update({
                "path": hdri_file,
                "raw_desk_irradiance": e_hdri,
                "fill_ratio": FILL_RATIO,
                # Unreal sky-light intensity and backdrop emissive multiplier (same number)
                "unreal_scale": hdri["intensity"] * FILL_RATIO * key_on_desk / max(e_hdri, 1e-9),
            })
        plan["hdri"] = hdri if hdri_file else None
        plan["key_light"] = {**key, "desk_illuminance_lux": key_on_desk}
        # Manual exposure = what an incident light meter reads on the desk: EV100 = log2(E / 2.5)
        # (calibration constant C = 250). E = key + HDRI fill; ~2700 lux -> EV100 ~ 10.1.
        desk_lux = key_on_desk * (1.0 + (FILL_RATIO * hdri["intensity"] if hdri_file else 0.0))
        plan["desk_illuminance_lux"] = desk_lux
        plan["exposure_ev100"] = math.log2(desk_lux / 2.5)

        def texture_set(spec: dict, maps: list[str]) -> dict:
            out = {}
            for m in maps:
                out[m] = existing(f"{spec['dir']}/{spec['id']}_{m}_1k.jpg")
            return out

        tv = dict(dressing["table_visual"])
        tv["maps"] = texture_set(tv["texture"], ["diff", "nor_dx", "rough"])  # nor_dx: Unreal's convention
        plan["table_visual"] = tv
        cm = dict(dressing["cube_material"])
        cm["maps"] = texture_set(cm["texture"], ["nor_dx", "rough"])  # paint covers the wood's diff
        plan["cube_material"] = cm
        plan["camera"] = dressing["camera"]
        plan["present"] = bool(props) or hdri_file is not None

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(plan, indent=2) + "\n")
    n_props = len(plan.get("props", []))
    total = len((dressing or {}).get("props", []))
    hd = plan.get("hdri")
    print(f"dressing plan: {n_props}/{total} props, hdri {'scale %.4g' % hd['unreal_scale'] if hd else 'MISSING'}, "
          f"{len(plan['missing'])} missing file(s) -> {args.out}")
    if plan["missing"]:
        print("dressing: " + ("assets/props missing (run 'just props'); using the bare scene" if not plan["present"]
                              else f"{len(plan['missing'])} file(s) missing (run 'just props'): " + ", ".join(plan["missing"][:4])))


if __name__ == "__main__":
    main()
