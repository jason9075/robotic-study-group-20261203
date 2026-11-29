#!/usr/bin/env python3
"""Compose the sim2real renderer comparison: the three "real" webcam stills side by side.

    python3 tools/sim2real_side_by_side.py BEVY.png UNREAL.png ISAAC.png -o out.png [--t 8.2]

Each input is a 1280x720 frame from the shared `real` camera (common/scene.yaml, dressing.camera)
at the same trajectory time. The output keeps full resolution and adds a label bar per panel.
Only Pillow is needed (no project environment).
"""
import argparse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

LABELS = [
    ("02  Bevy 0.20", "wgpu rasteriser, HDRI IBL + SSAO/TAA  |  physics: MuJoCo"),
    ("04  Unreal Engine 5.8", "Lumen, sky light + HDRI  |  physics: Gazebo DART (props render-only)"),
    ("05  Isaac Sim RTX", "RTX real-time, dome light  |  physics: PhysX"),
]
FONT_DIRS = ["/usr/share/fonts/truetype/dejavu", "/usr/share/fonts/TTF", "/usr/share/fonts/dejavu"]


def font(name, size):
    for d in FONT_DIRS:
        p = Path(d) / name
        if p.is_file():
            return ImageFont.truetype(str(p), size)
    return ImageFont.load_default()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("images", nargs=3, type=Path, help="Bevy, Unreal, Isaac stills (camera real)")
    ap.add_argument("-o", "--out", type=Path, required=True)
    ap.add_argument("--t", type=float, default=8.2, help="trajectory time of the stills, for the title")
    ap.add_argument("--width", type=int, default=1280, help="panel width in px (stills are resized to it)")
    a = ap.parse_args()

    panels = []
    for p in a.images:
        im = Image.open(p).convert("RGB")
        h = round(im.height * a.width / im.width)
        panels.append(im.resize((a.width, h), Image.LANCZOS) if im.width != a.width else im)
    ph = max(im.height for im in panels)
    gap, title_h, label_h = 12, 122, 84
    W = len(panels) * a.width + (len(panels) + 1) * gap
    H = title_h + ph + label_h + gap
    bg, fg, dim = (24, 24, 27), (240, 240, 240), (165, 165, 170)
    out = Image.new("RGB", (W, H), bg)
    d = ImageDraw.Draw(out)
    d.text((gap + 4, 16), "Same webcam camera, same scene contract, same trajectory "
           f"(t = {a.t:.1f} s): three renderers", font=font("DejaVuSans-Bold.ttf", 40), fill=fg)
    d.text((gap + 4, 62), "Desk, YCB / Poly Haven props, HDRI and cube material all come from "
           "common/scene.yaml (dressing). Arm poses come from each demo's own physics engine.",
           font=font("DejaVuSans.ttf", 22), fill=dim)
    # Measured from the run.csv files (see docs/04-gazebo-unreal.md): not a timing bug, servo physics.
    d.text((gap + 4, 90), "MuJoCo and PhysX position servos (PD) trail the trajectory by ~38 ms; Gazebo's "
           "velocity servo tracks it with ~0 lag, so the 04 arm is ~1.4 deg further along the carry.",
           font=font("DejaVuSans.ttf", 22), fill=dim)
    for i, im in enumerate(panels):
        x = gap + i * (a.width + gap)
        out.paste(im, (x, title_h))
        name, sub = LABELS[i]
        d.text((x + 4, title_h + ph + 10), name, font=font("DejaVuSans-Bold.ttf", 34), fill=fg)
        d.text((x + 4, title_h + ph + 52), sub, font=font("DejaVuSans.ttf", 22), fill=dim)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    out.save(a.out, optimize=True)
    print(f"saved {a.out} ({W}x{H})")


if __name__ == "__main__":
    main()
