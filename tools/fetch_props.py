#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["trimesh>=4.4", "numpy", "pillow", "requests", "pyyaml"]
# ///
"""Download and normalise the "dressing" (sim2real) assets listed in common/scene.yaml.

Usage:
    uv run tools/fetch_props.py              # download what is missing (idempotent)
    uv run tools/fetch_props.py --check      # only verify that every file exists (exit 1 if not)
    uv run tools/fetch_props.py --force      # rebuild everything
    uv run tools/fetch_props.py --update-lock  # re-resolve Poly Haven URLs/md5 into tools/props_lock.json

Everything lands in assets/props/ (git-ignored). Sources (see assets/PROPS_ATTRIBUTION.md):
  - YCB object set, Google 16k scans (CC BY 4.0), fixed S3 URLs, md5 pinned in the lock file.
  - Poly Haven models / HDRI / textures (CC0), URLs + md5 pinned in tools/props_lock.json
    (resolved once from https://api.polyhaven.com/files/<id>).

Output layout (the contract is in common/SPEC.md, section "Dressing"):

  assets/props/<id>/model.glb       binary glTF 2.0, textures embedded, METRES, glTF axis convention
                                    (+Y up, +Z "front", right-handed). Origin = bottom-centre of the
                                    object's bounding box: the object rests on the plane up=0 and is
                                    centred on its footprint. To place it in the Z-up world frame,
                                    first rotate +90 deg about X (glTF (x, y, z) -> world (x, -z, y)),
                                    then apply the scene.yaml pose. Most glTF importers (Bevy, Unreal,
                                    Isaac/USD asset converter) do that rotation for you.
  assets/props/<id>/original/       the untouched source files (YCB: textured.obj/.mtl +
                                    texture_map.png, Z-up, arbitrary scan origin; Poly Haven: .gltf +
                                    .bin + textures/, Y-up).
  assets/props/<id>/meta.json       bbox size (Z-up world axes), the translation that maps the
                                    original into the normalised frame, licence, source URL.
  assets/props/hdri/<id>_2k.hdr     equirectangular HDRI.
  assets/props/textures/<id>/       PBR texture set: <id>_{diff,nor_gl,nor_dx,rough,arm}_1k.jpg
  assets/props/manifest.json        everything above in one file (written last; its presence plus
                                    `--check` passing means the set is complete).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import tarfile
import tempfile
from pathlib import Path

import numpy as np
import requests
import yaml

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "assets/props"
LOCK = REPO / "tools/props_lock.json"
SCENE = REPO / "common/scene.yaml"

YCB_URL = "http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com/data/google/{id}_google_16k.tgz"
PH_API = "https://api.polyhaven.com/files/{id}"
PH_INFO = "https://api.polyhaven.com/info/{id}"

# glTF roughness for the YCB scans (they ship only a colour texture). Scanned, so no normal map.
YCB_ROUGHNESS = {"025_mug": 0.35, "005_tomato_soup_can": 0.4, "006_mustard_bottle": 0.45,
                 "003_cracker_box": 0.7, "011_banana": 0.6, "013_apple": 0.45}
TEX_MAPS = ["diff", "nor_gl", "nor_dx", "rough", "arm"]


def log(msg: str) -> None:
    print(f"[props] {msg}", flush=True)


def md5(path: Path) -> str:
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def download(url: str, dest: Path, want_md5: str | None = None) -> str:
    """Download url -> dest (atomic). Skips if dest exists with the expected md5. Returns md5."""
    if dest.exists() and (want_md5 is None or md5(dest) == want_md5):
        return md5(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    log(f"GET {url}")
    with requests.get(url, stream=True, timeout=120, headers={"User-Agent": "props-fetcher/1.0"}) as r:
        r.raise_for_status()
        tmp = dest.with_suffix(dest.suffix + ".part")
        with tmp.open("wb") as f:
            for chunk in r.iter_content(1 << 20):
                f.write(chunk)
    got = md5(tmp)
    if want_md5 and got != want_md5:
        tmp.unlink()
        raise RuntimeError(f"md5 mismatch for {url}: got {got}, want {want_md5}")
    tmp.replace(dest)
    return got


# ---------------------------------------------------------------------------------------------
# lock file: pinned URLs + md5 so a re-run fetches exactly the same bytes


def load_lock() -> dict:
    return json.loads(LOCK.read_text()) if LOCK.exists() else {}


def save_lock(lock: dict) -> None:
    LOCK.write_text(json.dumps(lock, indent=1, sort_keys=True) + "\n")


def ph_resolve(asset_id: str, kind: str) -> dict:
    """Resolve pinned Poly Haven file URLs (+ md5) and authors for one asset."""
    files = requests.get(PH_API.format(id=asset_id), timeout=60).json()
    info = requests.get(PH_INFO.format(id=asset_id), timeout=60).json()
    entry: dict = {"source": "polyhaven", "kind": kind, "page": f"https://polyhaven.com/a/{asset_id}",
                   "name": info.get("name"), "authors": info.get("authors", {}), "license": "CC0-1.0",
                   "files": {}}
    if kind == "model":
        g = files["gltf"]["1k"]["gltf"]
        entry["files"][f"{asset_id}.gltf"] = {"url": g["url"], "md5": g["md5"]}
        for rel, f in g["include"].items():
            entry["files"][rel] = {"url": f["url"], "md5": f["md5"]}
    elif kind == "hdri":
        f = files["hdri"]["2k"]["hdr"]
        entry["files"][f"{asset_id}_2k.hdr"] = {"url": f["url"], "md5": f["md5"]}
    elif kind == "texture":
        key = {"diff": "Diffuse", "nor_gl": "nor_gl", "nor_dx": "nor_dx", "rough": "Rough", "arm": "arm"}
        for m in TEX_MAPS:
            f = files[key[m]]["1k"]["jpg"]
            entry["files"][f"{asset_id}_{m}_1k.jpg"] = {"url": f["url"], "md5": f["md5"]}
        dims = info.get("dimensions")  # mm, real-world size of one texture tile
        if dims:
            entry["tile_size_m"] = [round(d / 1000.0, 4) for d in dims]
    return entry


# ---------------------------------------------------------------------------------------------
# what to fetch: derived from common/scene.yaml `dressing` (single source of truth)


def wanted_from_scene() -> tuple[list[dict], dict]:
    scene = yaml.safe_load(SCENE.read_text())
    d = scene.get("dressing")
    if not d:
        sys.exit("common/scene.yaml has no `dressing` section")
    items: list[dict] = []
    for p in d.get("props", []):
        items.append({"id": p["asset"].split("/")[0], "kind": "model", "source": p["source"]})
    items.append({"id": d["hdri"]["id"], "kind": "hdri", "source": "polyhaven"})
    for key in ("table_visual", "cube_material"):
        tex = (d.get(key) or {}).get("texture")
        if tex:
            items.append({"id": tex["id"], "kind": "texture", "source": "polyhaven"})
    return items, d


# ---------------------------------------------------------------------------------------------
# normalisation

# Z-up (world) -> Y-up (glTF): rotate -90 deg about X:  (x, y, z) -> (x, z, -y)
ZUP_TO_YUP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)


def build_ycb(item: dict, lock: dict, force: bool) -> dict:
    import trimesh
    from PIL import Image

    aid = item["id"]
    d = OUT / aid
    glb, meta_p = d / "model.glb", d / "meta.json"
    if glb.exists() and meta_p.exists() and not force:
        return json.loads(meta_p.read_text())
    url = YCB_URL.format(id=aid)
    entry = lock.setdefault(aid, {"source": "ycb", "kind": "model", "license": "CC-BY-4.0",
                                  "page": "https://www.ycbbenchmarks.com/", "files": {}})
    want = entry["files"].get("tgz", {}).get("md5")
    with tempfile.TemporaryDirectory() as td:
        tgz = Path(td) / f"{aid}.tgz"
        got = download(url, tgz, want)
        entry["files"]["tgz"] = {"url": url, "md5": got}
        orig = d / "original"
        if orig.exists():
            shutil.rmtree(orig)
        orig.mkdir(parents=True)
        with tarfile.open(tgz) as tf:
            for name in ("textured.obj", "textured.mtl", "texture_map.png"):
                member = tf.getmember(f"{aid}/google_16k/{name}")
                src = tf.extractfile(member)
                assert src is not None
                (orig / name).write_bytes(src.read())

    mesh = trimesh.load(orig / "textured.obj", force="mesh", process=False)
    lo, hi = mesh.bounds
    offset = np.array([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])  # Z-up: bottom-centre
    mesh.apply_translation(offset)
    size = (hi - lo).tolist()
    img = Image.open(orig / "texture_map.png").convert("RGB")
    img.thumbnail((2048, 2048))  # 4k scan texture -> 2k in the glb (VRAM); original/ keeps the 4k
    mesh.visual = trimesh.visual.TextureVisuals(
        uv=mesh.visual.uv,
        material=trimesh.visual.material.PBRMaterial(
            name=aid, baseColorTexture=img, metallicFactor=0.0,
            roughnessFactor=YCB_ROUGHNESS.get(aid, 0.6)))
    mesh.apply_transform(ZUP_TO_YUP)
    glb.write_bytes(trimesh.exchange.gltf.export_glb(trimesh.Scene(mesh)))
    meta = {"id": aid, "source": "ycb", "license": "CC-BY-4.0", "url": url,
            "glb": "model.glb", "glb_axes": "glTF: +Y up, metres, origin bottom-centre",
            "original": "original/textured.obj", "original_axes": "Z-up, metres, scan origin",
            "original_to_model_translation_zup": [round(v, 6) for v in offset.tolist()],
            "bbox_size_zup": [round(v, 5) for v in size]}
    meta_p.write_text(json.dumps(meta, indent=1) + "\n")
    log(f"built {glb.relative_to(REPO)}  size(x,y,z)={np.round(size, 3).tolist()}")
    return meta


def pack_glb(gltf_path: Path, out: Path, root_name: str, translation) -> None:
    """Pack a .gltf (+ external .bin buffers and images) into one .glb with a new root node."""
    import struct

    g = json.loads(gltf_path.read_text())
    base = gltf_path.parent
    blob = bytearray()

    def append(data: bytes) -> int:
        while len(blob) % 4:
            blob.append(0)
        off = len(blob)
        blob.extend(data)
        return off

    # buffers -> one blob; rebase every bufferView onto it
    offsets = [append((base / b["uri"]).read_bytes()) for b in g.get("buffers", [])]
    for bv in g.get("bufferViews", []):
        bv["byteOffset"] = bv.get("byteOffset", 0) + offsets[bv["buffer"]]
        bv["buffer"] = 0
    # images -> bufferViews in the same blob
    for img in g.get("images", []):
        if "uri" in img and not img["uri"].startswith("data:"):
            data = (base / img.pop("uri")).read_bytes()
            g.setdefault("bufferViews", []).append({"buffer": 0, "byteOffset": append(data), "byteLength": len(data)})
            img["bufferView"] = len(g["bufferViews"]) - 1
            img.setdefault("mimeType", "image/png" if data[:4] == b"\x89PNG" else "image/jpeg")
    while len(blob) % 4:
        blob.append(0)
    g["buffers"] = [{"byteLength": len(blob)}]
    scene = g["scenes"][g.get("scene", 0)]
    g["nodes"].append({"name": root_name, "translation": [float(v) for v in translation],
                       "children": list(scene["nodes"])})
    scene["nodes"] = [len(g["nodes"]) - 1]
    js = json.dumps(g, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    body = struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(blob), 0x004E4942) + bytes(blob)
    out.write_bytes(struct.pack("<III", 0x46546C67, 2, 12 + len(body)) + body)


def build_ph_model(item: dict, lock: dict, force: bool) -> dict:
    import trimesh

    aid = item["id"]
    d = OUT / aid
    glb, meta_p = d / "model.glb", d / "meta.json"
    if glb.exists() and meta_p.exists() and not force:
        return json.loads(meta_p.read_text())
    if aid not in lock:
        lock[aid] = ph_resolve(aid, "model")
    entry = lock[aid]
    orig = d / "original"
    for rel, f in entry["files"].items():
        download(f["url"], orig / rel, f["md5"])
    gltf_path = orig / f"{aid}.gltf"

    # bounds in glTF (Y-up) coordinates, with node transforms applied
    sc = trimesh.load(gltf_path, force="scene")
    lo, hi = sc.bounds
    t = [-(lo[0] + hi[0]) / 2, -lo[1], -(lo[2] + hi[2]) / 2]  # Y-up: bottom-centre

    # Pack into a single .glb WITHOUT re-encoding meshes/materials (keeps normal/ARM maps intact),
    # wrapping the original roots in one node that carries the recentring translation.
    pack_glb(gltf_path, glb, root_name=f"{aid}_root", translation=t)

    size_yup = (hi - lo)
    size = [float(size_yup[0]), float(size_yup[2]), float(size_yup[1])]  # -> Z-up world axes
    meta = {"id": aid, "source": "polyhaven", "license": "CC0-1.0", "url": entry["page"],
            "authors": entry.get("authors", {}), "glb": "model.glb",
            "glb_axes": "glTF: +Y up, metres, origin bottom-centre",
            "original": f"original/{aid}.gltf", "original_axes": "glTF Y-up, metres",
            "original_to_model_translation_yup": [round(v, 6) for v in t],
            "bbox_size_zup": [round(v, 5) for v in size]}
    meta_p.write_text(json.dumps(meta, indent=1) + "\n")
    log(f"built {glb.relative_to(REPO)}  size(x,y,z)={np.round(size, 3).tolist()}")
    return meta


def build_files(item: dict, lock: dict, subdir: str) -> dict:
    aid = item["id"]
    if aid not in lock:
        lock[aid] = ph_resolve(aid, item["kind"])
    entry = lock[aid]
    d = OUT / subdir if subdir == "hdri" else OUT / subdir / aid
    for rel, f in entry["files"].items():
        download(f["url"], d / rel, f["md5"])
    out = {"id": aid, "source": "polyhaven", "license": "CC0-1.0", "url": entry["page"],
           "authors": entry.get("authors", {}),
           "files": [str((d / rel).relative_to(OUT)) for rel in entry["files"]]}
    if "tile_size_m" in entry:
        out["tile_size_m"] = entry["tile_size_m"]
    return out


def expected_files(items: list[dict], lock: dict) -> list[Path]:
    paths: list[Path] = []
    for it in items:
        if it["kind"] == "model":
            paths += [OUT / it["id"] / "model.glb", OUT / it["id"] / "meta.json"]
        elif it["id"] in lock:
            base = OUT / "hdri" if it["kind"] == "hdri" else OUT / "textures" / it["id"]
            paths += [base / rel for rel in lock[it["id"]]["files"]]
        else:
            paths.append(OUT / f"<unresolved:{it['id']}>")
    return paths + [OUT / "manifest.json"]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="only verify the files exist")
    ap.add_argument("--force", action="store_true", help="rebuild every model.glb")
    ap.add_argument("--update-lock", action="store_true", help="re-resolve Poly Haven URLs")
    args = ap.parse_args()

    items, _ = wanted_from_scene()
    lock = load_lock()
    if args.check:
        missing = [p for p in expected_files(items, lock) if not p.exists()]
        for p in missing:
            print(f"missing: {p.relative_to(REPO)}")
        print("props: OK" if not missing else f"props: {len(missing)} file(s) missing; run `just props`")
        return 1 if missing else 0
    if args.update_lock:
        for it in items:
            if it["source"] == "polyhaven":
                lock[it["id"]] = ph_resolve(it["id"], it["kind"])

    OUT.mkdir(parents=True, exist_ok=True)
    manifest: dict = {"schema": "props-manifest-v1", "models": {}, "hdri": {}, "textures": {}}
    try:
        for it in items:
            if it["kind"] == "model":
                fn = build_ycb if it["source"] == "ycb" else build_ph_model
                manifest["models"][it["id"]] = fn(it, lock, args.force)
            elif it["kind"] == "hdri":
                manifest["hdri"][it["id"]] = build_files(it, lock, "hdri")
            else:
                manifest["textures"][it["id"]] = build_files(it, lock, "textures")
    finally:
        save_lock(lock)
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")

    missing = [p for p in expected_files(items, lock) if not p.exists()]
    if missing:
        for p in missing:
            print(f"missing: {p.relative_to(REPO)}")
        return 1
    total = sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file())
    log(f"OK: {len(manifest['models'])} models, {len(manifest['hdri'])} hdri, "
        f"{len(manifest['textures'])} texture sets in {OUT.relative_to(REPO)} ({total / 1e6:.0f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
