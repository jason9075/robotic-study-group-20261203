"""Compose the SO-101 x Mini Jenga runs of several engines into one side-by-side video.

Each panel is a frame directory (frame_%05d.png at common/jenga.yaml camera.fps, index = sim time
x fps) plus the blocks.csv of the same run. The overlay shows, at that sim time, how far the target
block has been pushed and how far the top of the tower has drifted, computed from the CSV.

  python3 tools/jenga_side_by_side.py                      # out/jenga/{mujoco,gazebo} -> out/jenga/side_by_side.mp4
  python3 tools/jenga_side_by_side.py --panel "MuJoCo" out/jenga/mujoco --panel "DART (pgs)" out/jenga/gazebo_pgs -o x.mp4
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jenga_scene as J  # noqa: E402

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
PANEL_W, PANEL_H = 960, 540
HEAD, FOOT = 56, 64
PHYSICS = (232, 136, 60)   # orange label: these panels differ only in physics


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


class Panel:
    def __init__(self, label: str, run_dir: Path, cfg: dict):
        self.label = label
        self.frames = run_dir / "frames"
        files = sorted(self.frames.glob("frame_*.png"))
        if not files:
            raise SystemExit(f"no frames in {self.frames}")
        self.index = sorted(int(p.stem.split("_")[1]) for p in files)
        header, rows = J.read_csv(run_dir / "blocks.csv")
        col = {h: i for i, h in enumerate(header)}
        start = J.blocks(cfg)
        tgt = J.target_name(cfg)
        top = [n for n, b in start.items() if b["layer"] == cfg["tower"]["layers"] - 1]
        self.t = [r[0] for r in rows]
        self.push_mm, self.drift_mm, self.fallen = [], [], []
        for r in rows:
            self.push_mm.append(1000 * (r[col[f"{tgt}_x"]] - start[tgt]["p"][0]))
            self.drift_mm.append(1000 * sum(math.dist([r[col[f"{n}_x"]], r[col[f"{n}_y"]]], start[n]["p"][:2])
                                            for n in top) / len(top))
            self.fallen.append(sum(r[col[f"{n}_z"]] < b["p"][2] - J.FALLEN_M for n, b in start.items() if n != tgt))
        res = run_dir / "result.json"
        self.engine = json.loads(res.read_text()).get("engine", "") if res.exists() else ""
        self.last = None

    def frame(self, k: int) -> Image.Image:
        """Frame k, or the latest earlier one (a renderer may skip a frame)."""
        i = bisect.bisect_right(self.index, k) - 1
        p = self.frames / f"frame_{self.index[max(i, 0)]:05d}.png"
        if self.last is None or self.last[0] != p:
            self.last = (p, Image.open(p).convert("RGB").resize((PANEL_W, PANEL_H), Image.LANCZOS))
        return self.last[1]

    def stats(self, t: float):
        i = max(0, bisect.bisect_right(self.t, t + 1e-6) - 1)
        return self.push_mm[i], self.drift_mm[i], self.fallen[i]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--panel", nargs=2, action="append", metavar=("LABEL", "RUN_DIR"),
                    help="label and run directory (frames/ + blocks.csv); repeat per engine")
    ap.add_argument("-o", "--output", type=Path, default=J.OUT / "side_by_side.mp4")
    ap.add_argument("--still", type=float, default=None, metavar="T", help="also save a PNG at sim time T")
    ap.add_argument("--slow", nargs=3, type=float, metavar=("T0", "T1", "N"),
                    help="play sim time [T0, T1) N times slower (each frame repeated N times)")
    args = ap.parse_args()
    cfg = J.load()
    fps = cfg["camera"]["fps"]
    spec = args.panel or [["MuJoCo", str(J.OUT / "mujoco")], ["Gazebo Harmonic · DART", str(J.OUT / "gazebo")]]
    panels = [Panel(label, Path(d), cfg) for label, d in spec]
    n_frames = max(p.index[-1] for p in panels) + 1
    W, H = PANEL_W * len(panels), HEAD + PANEL_H + FOOT
    f_head, f_small, f_mono = font(FONT, 30), font(FONT, 18), font(MONO, 22)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{W}x{H}", "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                           "-crf", "18", str(args.output)], stdin=subprocess.PIPE)
    still_k = None if args.still is None else round(args.still * fps)
    slow = args.slow
    written = 0
    for k in range(n_frames):
        t = k / fps
        reps = int(slow[2]) if slow and slow[0] <= t < slow[1] else 1
        canvas = Image.new("RGB", (W, H), (18, 20, 24))
        d = ImageDraw.Draw(canvas)
        for i, p in enumerate(panels):
            x0 = i * PANEL_W
            canvas.paste(p.frame(k), (x0, HEAD))
            d.text((x0 + 18, 12), p.label, font=f_head, fill=PHYSICS)
            d.text((x0 + PANEL_W - 18, 22), p.engine, font=f_small, fill=(150, 155, 165), anchor="ra")
            push, drift, fallen = p.stats(t)
            d.text((x0 + 18, HEAD + PANEL_H + 18),
                   f"red pushed {push:5.1f} mm  top drift {drift:5.1f} mm  fallen {fallen:2d}",
                   font=f_mono, fill=(225, 228, 232))
            d.text((x0 + PANEL_W - 18, HEAD + PANEL_H + 18), f"t = {t:5.2f} s", font=f_mono,
                   fill=(150, 155, 165), anchor="ra")
            if i:
                d.line([(x0, 0), (x0, H)], fill=(60, 64, 72), width=2)
        if reps > 1:
            d.text((W // 2, HEAD + 16), f"slow motion  1/{reps}", font=f_mono, fill=(255, 220, 90),
                   anchor="ma", stroke_width=3, stroke_fill=(0, 0, 0))
        data = canvas.tobytes()
        for _ in range(reps):
            ff.stdin.write(data)
        written += reps
        if k == still_k:
            canvas.save(args.output.with_suffix(".png"))
    ff.stdin.close()
    ff.wait()
    print(f"wrote {args.output} ({written} frames, {written / fps:.1f} s)")


if __name__ == "__main__":
    main()
