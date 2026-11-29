# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy>=1.26", "pyyaml>=6"]
# ///
"""Derive Unreal-ready inputs from the shared sources (step 1 of the mesh pipeline, plain Python).

Reads (never edits):  assets/so101/so101_new_calib.urdf, assets/so101/assets/*.stl, common/scene.yaml
Writes (git-ignored): 04-gazebo-unreal/unreal/SimArm/Robot/
    so101.urdf              verbatim copy; the renderer reads links + <visual> origins from it at runtime
    meshes/<stem>.glb       one glTF binary per STL, metres, smooth-ish normals
    scene.json              common/scene.yaml as JSON (Unreal's C++ has a JSON parser, not YAML)
    expected_bounds.json    per mesh: the AABB Unreal MUST report after import, in Unreal cm

Axis handling (the only subtle part):
    STL/URDF mesh frame:  right-handed, Z up, metres          v = (x, y, z)
    glTF spec:            right-handed, Y up, metres          we write g = (x, z, -y)   (rotate -90 deg about X)
    Unreal glTF import:   UE = 100 * (g.x, g.z, g.y)          (Interchange GLTFCore ConvertVec3)
                        = 100 * (x, -y, z)                    == SimArm::ToUnreal applied to v
So an imported mesh's local space is exactly the mirrored URDF mesh frame, and the URDF visual origin
can go through the same ToUnreal() as the packet poses. step 2 (tools/ue_import_assets.py) checks the
imported bounds against expected_bounds.json, so a different importer convention would be caught.
"""

from __future__ import annotations

import argparse
import json
import shutil
import struct
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DEFAULT_URDF = REPO / "assets/so101/so101_new_calib.urdf"
DEFAULT_SCENE = REPO / "common/scene.yaml"
DEFAULT_OUT = HERE.parent / "SimArm/Robot"
SMOOTH_ANGLE_DEG = 35.0  # corners whose face normal deviates more than this keep a flat normal


def read_stl(path: Path) -> np.ndarray:
    """Returns (F, 3, 3) float64 triangle corners. Handles binary and ASCII STL."""
    data = path.read_bytes()
    if len(data) >= 84:
        (count,) = struct.unpack_from("<I", data, 80)
        if 84 + count * 50 == len(data):
            rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            return np.frombuffer(data, dtype=rec, count=count, offset=84)["v"].astype(np.float64)
    verts = [list(map(float, line.split()[1:4])) for line in data.decode().splitlines() if line.strip().startswith("vertex")]
    return np.asarray(verts, dtype=np.float64).reshape(-1, 3, 3)


def build_mesh(tri: np.ndarray):
    """Welds positions, computes area-weighted vertex normals with a crease angle, dedupes corners."""
    e1 = tri[:, 1] - tri[:, 0]
    e2 = tri[:, 2] - tri[:, 0]
    fn = np.cross(e1, e2)  # length = 2 * area
    area2 = np.linalg.norm(fn, axis=1)
    keep = area2 > 1e-14
    tri, fn, area2 = tri[keep], fn[keep], area2[keep]
    fn_unit = fn / area2[:, None]

    corners = tri.reshape(-1, 3)
    key = np.round(corners / 1e-7).astype(np.int64)  # weld at 0.1 um
    _, vid = np.unique(key, axis=0, return_inverse=True)
    vid = vid.reshape(-1)
    acc = np.zeros((vid.max() + 1, 3))
    np.add.at(acc, vid, np.repeat(fn, 3, axis=0))  # area weighted
    vn = acc / np.maximum(np.linalg.norm(acc, axis=1, keepdims=True), 1e-20)

    corner_fn = np.repeat(fn_unit, 3, axis=0)
    smooth = vn[vid]
    use_smooth = np.einsum("ij,ij->i", smooth, corner_fn) >= np.cos(np.radians(SMOOTH_ANGLE_DEG))
    normals = np.where(use_smooth[:, None], smooth, corner_fn)

    rows = np.concatenate([corners, np.round(normals, 5)], axis=1)
    uniq, inverse = np.unique(np.round(rows, 9), axis=0, return_inverse=True)
    pos = uniq[:, :3]
    nrm = uniq[:, 3:]
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-20)
    return pos, nrm, inverse.reshape(-1).astype(np.uint32), len(tri)


def to_gltf_axes(v: np.ndarray) -> np.ndarray:
    """URDF/STL (x, y, z) Z-up  ->  glTF (x, z, -y) Y-up. A proper rotation, so winding is preserved."""
    return np.stack([v[:, 0], v[:, 2], -v[:, 1]], axis=1)


def write_glb(path: Path, name: str, pos: np.ndarray, nrm: np.ndarray, idx: np.ndarray) -> None:
    gpos = to_gltf_axes(pos).astype(np.float32)
    gnrm = to_gltf_axes(nrm).astype(np.float32)
    blobs = [gpos.tobytes(), gnrm.tobytes(), idx.astype(np.uint32).tobytes()]
    offsets, buf = [], b""
    for b in blobs:
        offsets.append(len(buf))
        buf += b + b"\0" * ((-len(b)) % 4)
    gltf = {
        "asset": {"version": "2.0", "generator": "study-group-20261203 stl_to_gltf.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": name, "mesh": 0}],
        "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "indices": 2, "mode": 4}]}],
        "buffers": [{"byteLength": len(buf)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": offsets[0], "byteLength": len(blobs[0]), "target": 34962},
            {"buffer": 0, "byteOffset": offsets[1], "byteLength": len(blobs[1]), "target": 34962},
            {"buffer": 0, "byteOffset": offsets[2], "byteLength": len(blobs[2]), "target": 34963},
        ],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": len(gpos), "type": "VEC3",
             "min": gpos.min(axis=0).tolist(), "max": gpos.max(axis=0).tolist()},
            {"bufferView": 1, "componentType": 5126, "count": len(gnrm), "type": "VEC3"},
            {"bufferView": 2, "componentType": 5125, "count": len(idx), "type": "SCALAR"},
        ],
    }
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(buf))
    out += struct.pack("<II", len(js), 0x4E4F534A) + js
    out += struct.pack("<II", len(buf), 0x004E4942) + buf
    path.write_bytes(out)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    ap.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()

    mesh_dir = args.out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(args.urdf, args.out / "so101.urdf")

    scene = yaml.safe_load(args.scene.read_text())
    (args.out / "scene.json").write_text(json.dumps(scene, indent=2) + "\n")

    bounds = {}
    for stl in sorted((args.urdf.parent / "assets").glob("*.stl")):
        tri = read_stl(stl)
        pos, nrm, idx, faces = build_mesh(tri)
        write_glb(mesh_dir / f"{stl.stem}.glb", stl.stem, pos, nrm, idx)
        ue = np.stack([pos[:, 0], -pos[:, 1], pos[:, 2]], axis=1) * 100.0  # == ToUnreal on vertices
        bounds[stl.stem] = {"min_cm": ue.min(axis=0).round(4).tolist(), "max_cm": ue.max(axis=0).round(4).tolist(),
                            "triangles": int(faces), "vertices": int(len(pos))}
        print(f"  {stl.stem:36s} {faces:6d} tris -> {len(pos):6d} verts  size {np.ptp(ue, axis=0).round(2)} cm")
    (args.out / "expected_bounds.json").write_text(json.dumps(bounds, indent=2) + "\n")
    print(f"wrote {len(bounds)} glb + so101.urdf + scene.json + expected_bounds.json to {args.out}")


if __name__ == "__main__":
    main()
