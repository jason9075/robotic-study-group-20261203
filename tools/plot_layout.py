#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["trimesh>=4.4", "numpy", "scipy", "matplotlib", "pyyaml", "pillow"]
# ///
"""Sanity check + preview of the `dressing` section of common/scene.yaml.

    uv run tools/plot_layout.py [-o out/sim2real/layout.png]

Left: top-down view of the physics table, the visual table, the arm's swept footprint (all URDF
visual meshes over the whole recorded trajectory common/recordings/so101_pick.jsonl), cube
start/target, every prop footprint and the "real camera" frustum.
Right: what the real camera (pinhole, scene.yaml dressing.camera) sees, as projected points.

It also CHECKS the contract and exits 1 if any prop footprint
  - leaves the 0.8 x 0.8 physics table,
  - violates the keep-out rule (entirely beyond keepout.radius OR entirely at x < keepout.behind_x),
  - comes closer than 2 cm to the arm's swept footprint,
  - overlaps another prop, or is outside the camera image.
Footprints come from assets/props/<id>/model.glb when downloaded, else from the prop's
collision box (`half_extents`), so the check also runs without the assets.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
import yaml
from scipy.spatial import ConvexHull

REPO = Path(__file__).resolve().parents[1]
YUP_TO_ZUP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)  # glTF (x,y,z) -> (x,-z,y)


def quat_to_mat(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


# ---------------------------------------------------------------------------------------------


def prop_points(prop: dict, root: Path) -> tuple[np.ndarray, str]:
    """World-frame 3D points of a prop (mesh vertices if downloaded, else its collision box)."""
    R, p, s = quat_to_mat(prop["q"]), np.array(prop["p"], float), float(prop.get("scale", 1.0))
    glb = root / prop["asset"]
    if glb.exists():
        sc = trimesh.load(glb, force="scene")
        v = np.vstack([g.vertices for g in sc.dump()]) if hasattr(sc, "dump") else sc.vertices
        v = v[:: max(1, len(v) // 4000)] @ YUP_TO_ZUP.T * s
        src = "mesh"
    else:
        he = np.array(prop["half_extents"], float)
        c = np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1).T * he + [0, 0, he[2]]
        v, src = c, "box"
    return v @ R.T + p, src


def arm_sweep(urdf: Path, rec: Path, step: int = 6) -> tuple[np.ndarray, np.ndarray]:
    """World points of all URDF visual meshes over the recording; also one mid-trajectory pose."""
    tree = ET.parse(urdf)
    visuals: dict[str, list[np.ndarray]] = {}
    cache: dict[str, np.ndarray] = {}
    for link in tree.getroot().findall("link"):
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            fn = mesh.get("filename")
            if fn not in cache:
                m = trimesh.load(urdf.parent / fn, force="mesh")
                v = m.vertices * float((mesh.get("scale") or "1").split()[0])
                cache[fn] = v[:: max(1, len(v) // 1500)]
            o = vis.find("origin")
            xyz = [float(a) for a in (o.get("xyz") if o is not None else "0 0 0").split()]
            rpy = [float(a) for a in (o.get("rpy") if o is not None else "0 0 0").split()]
            visuals.setdefault(link.get("name"), []).append(cache[fn] @ rpy_to_mat(*rpy).T + xyz)
    lines = rec.read_text().splitlines()
    pts, mid = [], None
    for i, line in enumerate(lines[::step]):
        pk = json.loads(line)
        frame = []
        for name, vs in visuals.items():
            lp = pk["links"].get(name)
            if lp is None:
                continue
            R, t = quat_to_mat(lp["q"]), np.array(lp["p"])
            frame += [v @ R.T + t for v in vs]
        frame = np.vstack(frame)
        pts.append(frame)
        if i == int(len(lines) / step * 0.33):
            mid = frame
    return np.vstack(pts), mid


class Camera:
    def __init__(self, c: dict):
        self.w, self.h = c["resolution"]
        self.eye = np.array(c["position"], float)
        fwd = np.array(c["look_at"], float) - self.eye
        self.fwd = fwd / np.linalg.norm(fwd)
        right = np.cross(self.fwd, [0, 0, 1])
        self.right = right / np.linalg.norm(right)
        self.up = np.cross(self.right, self.fwd)
        self.fx = (self.w / 2) / math.tan(math.radians(c["hfov_deg"]) / 2)
        self.vfov = 2 * math.degrees(math.atan((self.h / 2) / self.fx))

    def project(self, P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        d = P - self.eye
        z = d @ self.fwd
        u = self.w / 2 + self.fx * (d @ self.right) / z
        v = self.h / 2 - self.fx * (d @ self.up) / z
        return np.stack([u, v], 1), z


def hull2d(P: np.ndarray) -> np.ndarray:
    h = ConvexHull(P[:, :2])
    return P[h.vertices, :2]


def poly_dist(a: np.ndarray, b: np.ndarray) -> float:
    """Distance between two convex polygons (0 if they overlap)."""
    from matplotlib.path import Path as MPath

    if MPath(a).contains_points(b).any() or MPath(b).contains_points(a).any():
        return 0.0

    def seg_pt(p, s0, s1):
        d = s1 - s0
        t = np.clip(((p - s0) @ d) / max(d @ d, 1e-12), 0, 1)
        return np.linalg.norm(p - (s0 + t * d))

    best = math.inf
    for P, Q in ((a, b), (b, a)):
        for i in range(len(Q)):
            s0, s1 = Q[i], Q[(i + 1) % len(Q)]
            best = min(best, min(seg_pt(p, s0, s1) for p in P))
    return best


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--out", type=Path, default=REPO / "out/sim2real/layout.png")
    ap.add_argument("--scene", type=Path, default=REPO / "common/scene.yaml")
    args = ap.parse_args()

    scene = yaml.safe_load(args.scene.read_text())
    d = scene["dressing"]
    root = REPO / d["assets_root"]
    tab, cube, tgt = scene["table"], scene["cube"], scene["place_target"]
    cx, cy = tab["center_xy"]
    sx, sy = tab["size_xy"]
    tminx, tmaxx, tminy, tmaxy = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    ko_r, ko_x = d["keepout"]["radius"], d["keepout"]["behind_x"]
    cam = Camera(d["camera"])

    arm_pts, arm_mid = arm_sweep(REPO / "assets/so101/so101_new_calib.urdf",
                                 REPO / "common/recordings/so101_pick.jsonl")
    arm_hull = hull2d(arm_pts)
    print(f"arm swept footprint: max radius {np.linalg.norm(arm_pts[:, :2], axis=1).max():.3f} m, "
          f"x in [{arm_pts[:, 0].min():.3f}, {arm_pts[:, 0].max():.3f}]")

    errors: list[str] = []
    warnings: list[str] = []
    props = []
    for pr in d["props"]:
        P, src = prop_points(pr, root)
        fp = hull2d(P)
        props.append((pr, P, fp, src))
        r_min = np.linalg.norm(fp, axis=1).min() if not (fp[:, 0].max() < ko_x) else None
        # min radius of the polygon = distance from origin to polygon
        rmin_poly = poly_dist(fp, np.zeros((1, 2)) + 1e-9) if r_min is not None else None
        ok_ko = fp[:, 0].max() < ko_x or (rmin_poly is not None and rmin_poly > ko_r)
        on_table = (fp[:, 0].min() >= tminx and fp[:, 0].max() <= tmaxx and
                    fp[:, 1].min() >= tminy and fp[:, 1].max() <= tmaxy)
        dist_arm = poly_dist(fp, arm_hull)
        uv, z = cam.project(P)
        in_img = (z > 0).all() and (uv[:, 0] >= 0).all() and (uv[:, 0] <= cam.w).all() and \
            (uv[:, 1] >= 0).all() and (uv[:, 1] <= cam.h).all()
        size = P.max(0) - P.min(0)
        print(f"  {pr['name']:13s} [{src}] size {np.round(size, 3).tolist()}  "
              f"x[{fp[:, 0].min():+.3f},{fp[:, 0].max():+.3f}] y[{fp[:, 1].min():+.3f},{fp[:, 1].max():+.3f}]  "
              f"r_min {('%.3f' % rmin_poly) if rmin_poly is not None else 'behind'}  "
              f"arm gap {dist_arm:.3f}  in-image {in_img}")
        # Without the mesh the footprint is the (rotated) bounding box, which is conservative:
        # report its findings as warnings only; the authoritative check needs `just props`.
        sink = errors if src == "mesh" else warnings
        if not on_table:
            sink.append(f"{pr['name']}: footprint leaves the physics table")
        if not ok_ko:
            sink.append(f"{pr['name']}: violates keep-out (r>{ko_r} or x<{ko_x})")
        if dist_arm < 0.02:
            errors.append(f"{pr['name']}: only {dist_arm * 100:.1f} cm from the arm's swept footprint")
        if not in_img:
            sink.append(f"{pr['name']}: not fully inside the camera image")
    for i in range(len(props)):
        for j in range(i + 1, len(props)):
            if poly_dist(props[i][2], props[j][2]) < 0.005:
                (errors if props[i][3] == props[j][3] == "mesh" else warnings).append(f"{props[i][0]['name']} and {props[j][0]['name']} overlap")

    # ---------------- plot
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 7.2), gridspec_kw={"width_ratios": [1, 1.25]})
    tv = d.get("table_visual", {})
    if "size_xy" in tv:
        vcx, vcy = tv.get("center_xy", [cx, cy])
        vsx, vsy = tv["size_xy"]
        a1.add_patch(plt.Rectangle((vcx - vsx / 2, vcy - vsy / 2), vsx, vsy, fc="#efe2c8", ec="#b59a6a",
                                   ls="--", label="visual table (render only)"))
    a1.add_patch(plt.Rectangle((tminx, tminy), sx, sy, fc="#d9c39a", ec="k", lw=1.5, label="physics table 0.8x0.8"))
    a1.add_patch(plt.Circle((0, 0), ko_r, fc="none", ec="#c0392b", ls="--", label=f"keep-out r={ko_r}"))
    a1.axvline(ko_x, color="#c0392b", ls=":", lw=1, label=f"keep-out x<{ko_x} allowed")
    a1.add_patch(plt.Polygon(arm_hull, fc="#7f8c8d", alpha=0.45, ec="#2c3e50", label="arm swept footprint"))
    h = cube["size"] / 2
    a1.add_patch(plt.Rectangle((cube["start"]["p"][0] - h, cube["start"]["p"][1] - h), 2 * h, 2 * h, fc="#d62728", label="cube start"))
    a1.add_patch(plt.Rectangle((tgt["p"][0] - h, tgt["p"][1] - h), 2 * h, 2 * h, fc="#2ca02c", alpha=0.6, label="place target"))
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    for k, (pr, P, fp, src) in enumerate(props):
        a1.add_patch(plt.Polygon(fp, fc=colors[k % 10], alpha=0.8, ec="k", lw=0.6))
        c = fp.mean(0)
        a1.annotate(pr["name"], c, fontsize=8, ha="center", va="center", weight="bold")
    # camera frustum (ground footprint of the horizontal FOV)
    e = cam.eye
    for sgn in (-1, 1):
        dirv = cam.fwd * 1.0 + cam.right * sgn * math.tan(math.radians(d["camera"]["hfov_deg"] / 2))
        a1.plot([e[0], e[0] + dirv[0] * 1.3], [e[1], e[1] + dirv[1] * 1.3], color="#1f77b4", lw=1)
    a1.plot([e[0], d["camera"]["look_at"][0]], [e[1], d["camera"]["look_at"][1]], color="#1f77b4", ls=":", lw=1)
    a1.plot(*e[:2], "s", color="#1f77b4", ms=9, label=f"real camera (z={e[2]:.2f} m)")
    a1.set_aspect("equal")
    a1.set_xlim(-0.55, 1.15)
    a1.set_ylim(-0.65, 0.65)
    a1.invert_xaxis()  # camera side on the left, like standing behind the camera
    a1.set_xlabel("world x [m]")
    a1.set_ylabel("world y [m]")
    a1.set_title("Top-down layout (world frame, x axis flipped: camera side on the left)")
    a1.legend(loc="lower right", fontsize=7)
    a1.grid(alpha=0.3)

    # camera view
    def proj_plot(P, **kw):
        uv, z = cam.project(P)
        m = z > 0
        a2.scatter(uv[m, 0], uv[m, 1], **kw)

    corners = np.array([[x, y, 0] for x, y in ((tminx, tminy), (tmaxx, tminy), (tmaxx, tmaxy), (tminx, tmaxy), (tminx, tminy))])
    uv, _ = cam.project(np.array([corners[0] + (corners[1] - corners[0]) * t for t in np.linspace(0, 1, 50)] +
                                 [corners[1] + (corners[2] - corners[1]) * t for t in np.linspace(0, 1, 50)] +
                                 [corners[2] + (corners[3] - corners[2]) * t for t in np.linspace(0, 1, 50)] +
                                 [corners[3] + (corners[0] - corners[3]) * t for t in np.linspace(0, 1, 50)]))
    a2.plot(uv[:, 0], uv[:, 1], color="#8b6d3f", lw=1.5, label="physics table edge")
    if arm_mid is not None:
        proj_plot(arm_mid, s=1.5, color="#2c3e50", alpha=0.6, label="arm (t~1/3)")
    for k, (pr, P, fp, src) in enumerate(props):
        proj_plot(P, s=1.2, color=colors[k % 10], label=pr["name"])
    for p0, col in ((cube["start"]["p"], "#d62728"), (tgt["p"], "#2ca02c")):
        c = np.array(np.meshgrid(*[[-h, h]] * 3)).reshape(3, -1).T + p0
        proj_plot(c, s=12, color=col)
    a2.add_patch(plt.Rectangle((0, 0), cam.w, cam.h, fc="none", ec="k", lw=2))
    a2.set_xlim(-60, cam.w + 60)
    a2.set_ylim(cam.h + 60, -60)
    a2.set_aspect("equal")
    c = d["camera"]
    a2.set_title(f"Real camera view {cam.w}x{cam.h}, HFOV {c['hfov_deg']} deg (VFOV {cam.vfov:.1f}), "
                 f"eye {c['position']} -> {c['look_at']}", fontsize=9)
    a2.legend(loc="upper right", fontsize=6, markerscale=6, ncol=2)
    status = "OK" if not errors else f"{len(errors)} PROBLEM(S)"
    fig.suptitle(f"SO-101 sim2real dressing layout - common/scene.yaml - check: {status}", fontsize=12)
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print(f"wrote {args.out}")
    for w_ in warnings:
        print("WARNING (bounding-box footprint, assets not downloaded):", w_)
    for e_ in errors:
        print("ERROR:", e_)
    print("layout check:", status)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
