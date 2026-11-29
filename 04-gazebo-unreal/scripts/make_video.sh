#!/usr/bin/env bash
# Demo 04 video: Gazebo-DART physics -> link-pose-v1 -> Unreal, one full pick-and-place per scene mode.
#
#   scripts/make_video.sh [matched|render-only|physics-only]
#       Two headless runs (`run_demo.sh frames`, overview then closeup camera), then ffmpeg puts the
#       closeup in a corner inset of the overview -> out/04-gazebo-unreal/<mode>.mp4
#   scripts/make_video.sh side-by-side
#       hstack of the three existing <mode>.mp4 -> out/04-gazebo-unreal/modes_side_by_side.mp4
#
# Both runs take their frames on the same sim-time grid, so the inset is in step with the overview
# even though they come from two separate Gazebo runs. Env: FPS (default 20), RTF (see run_demo.sh),
# INSET=0 (overview only, one run), REUSE=1 (skip the runs, re-encode the frames already on disk).
set -Eeuo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
root="$(cd "$here/.." && pwd -P)"
out="$root/out/04-gazebo-unreal"
fps=${FPS:-20}
mode=${1:-matched}; mode=${mode#scene=}

if [[ "$mode" == side-by-side ]]; then
  ins=(); for m in matched render-only physics-only; do
    [[ -f "$out/$m.mp4" ]] || { echo "missing $out/$m.mp4 (run: just video $m)" >&2; exit 1; }
    ins+=(-i "$out/$m.mp4")
  done
  # each 1280x720 input -> 640x360, then side by side (1920x360)
  ffmpeg -y -loglevel error "${ins[@]}" -filter_complex \
    "[0:v]scale=640:-2[a];[1:v]scale=640:-2[b];[2:v]scale=640:-2[c];[a][b][c]hstack=inputs=3[v]" \
    -map "[v]" -c:v libx264 -pix_fmt yuv420p -crf 20 -movflags +faststart "$out/modes_side_by_side.mp4"
  echo "-> $out/modes_side_by_side.mp4"
  exit 0
fi
case "$mode" in matched|render-only|physics-only) ;; *) echo "bad scene '$mode' (matched|render-only|physics-only|side-by-side)" >&2; exit 2 ;; esac

cams=(overview); [[ "${INSET:-1}" == 1 ]] && cams+=(closeup)
for cam in "${cams[@]}"; do
  # one GPU program at a time: the runs are strictly sequential
  [[ "${REUSE:-0}" == 1 ]] || FPS=$fps bash "$here/scripts/run_demo.sh" frames "$mode" "$cam"
  # Frames are named unreal_<mode>_t<sim_time>.png. Lay them out on the fixed sim-time grid as
  # seq_NNNN.png symlinks; a grid slot with no frame of its own (renderer was slower than the grid)
  # repeats the latest earlier frame, so the video always runs at true speed.
  python3 - "$out/$mode/video_$cam" "$fps" <<'EOF'
import glob, os, re, sys
d, fps = sys.argv[1], int(sys.argv[2])
frames = sorted((float(re.search(r"_t([0-9.]+)\.png$", f).group(1)), f)
                for f in glob.glob(os.path.join(d, "unreal_*_t*.png")))
if not frames:
    sys.exit(f"no frames in {d}")
for old in glob.glob(os.path.join(d, "seq_*.png")):
    os.remove(old)
j, filled = 0, 0
for k in range(1, 15 * fps):
    t = k / fps
    while j + 1 < len(frames) and frames[j + 1][0] <= t + 1e-6:
        j += 1
    filled += frames[j][0] < t - 1e-6
    os.symlink(os.path.basename(frames[j][1]), os.path.join(d, f"seq_{k - 1:04d}.png"))
print(f"[video] {d}: {len(frames)} frames, {filled} grid slots repeated")
EOF
done

ov="$out/$mode/video_overview/seq_%04d.png"
if [[ "${INSET:-1}" == 1 ]]; then
  # closeup at 1/3 width, bottom-right with a thin white border
  ffmpeg -y -loglevel error -framerate "$fps" -i "$ov" -framerate "$fps" -i "$out/$mode/video_closeup/seq_%04d.png" \
    -filter_complex "[1:v]scale=iw/3:-2,pad=iw+6:ih+6:3:3:white[ins];[0:v][ins]overlay=W-w-16:H-h-16[v]" \
    -map "[v]" -c:v libx264 -pix_fmt yuv420p -crf 20 -movflags +faststart "$out/$mode.mp4"
else
  ffmpeg -y -loglevel error -framerate "$fps" -i "$ov" \
    -c:v libx264 -pix_fmt yuv420p -crf 20 -movflags +faststart "$out/$mode.mp4"
fi
ffprobe -v error -select_streams v:0 -show_entries stream=width,height,r_frame_rate:format=duration -of csv=p=0 "$out/$mode.mp4"
echo "-> $out/$mode.mp4"
