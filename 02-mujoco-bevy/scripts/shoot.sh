#!/usr/bin/env bash
# Headless verification: start the Bevy renderer offscreen, feed it link-pose-v1, collect screenshots.
#   scripts/shoot.sh replay <out_subdir> <camera>   # feed = committed recording (no physics running)
#   scripts/shoot.sh live   <out_subdir> <camera>   # feed = 01-mujoco --publish (real MuJoCo physics)
# Extra args after the camera go to the renderer (e.g. --size 1920x1080, or drop --offscreen with WINDOW=1).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
root="$(dirname "$here")"
feed="${1:-replay}"; sub="${2:-$feed}"; cam="${3:-overview}"; shift $(( $# < 3 ? $# : 3 ))
out="$root/out/02-mujoco-bevy/$sub"
port="${PORT:-15700}"
mkdir -p "$out"
bin="$here/target/debug/so101-bevy-viewer"
cargo build --quiet --manifest-path "$here/Cargo.toml"

mode=(--offscreen); [[ "${WINDOW:-0}" == 1 ]] && mode=()
# sim times that cover home, approach, grasp, lift, carry, place, release, return (trajectory is 15 s)
shots="${SHOTS:-0.5,3.0,5.0,6.5,8.0,10.0,11.5,13.0,14.9}"
"$bin" "${mode[@]}" --listen "127.0.0.1:$port" --camera "$cam" --out "$out" \
    --shot-at "$shots" --exit-when-done --timeout 60 "$@" >"$out/renderer.log" 2>&1 &
rpid=$!
# Give the renderer time to compile its pipelines and load the dressing (HDRI, props) before the
# feed starts: with the live feed (no loop) the first ~0.3 s of sim time otherwise came out black.
sleep "${WARMUP:-5}"
kill -0 $rpid 2>/dev/null || { echo "renderer died:"; tail "$out/renderer.log"; exit 1; }

case "$feed" in
  replay)
    python3 "$root/tools/link_pose_replay.py" "$root/common/recordings/so101_pick.jsonl" \
        --target "127.0.0.1:$port" --loop --quiet &
    fpid=$! ;;
  live)
    # Prime the renderer with the home pose (first recorded packet, sim_time 0, below every shot
    # time) for 2 s: the link meshes are hidden until the first packet, and their first visible
    # frames (pipeline specialisation, empty TAA history) came out as dark silhouettes.
    python3 - "$root/common/recordings/so101_pick.jsonl" "$port" <<'PY'
import socket, sys, time
pkt = open(sys.argv[1]).readline().encode()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for _ in range(120):
    s.sendto(pkt, ("127.0.0.1", int(sys.argv[2])))
    time.sleep(1 / 60)
PY
    # real MuJoCo physics, no MuJoCo rendering at all; streams link-pose-v1 in real time
    # PUBLISH_ARGS: extra run.py flags, e.g. "--failure jitter" (common/failures.yaml)
    (cd "$root/01-mujoco" && exec uv run --quiet python run.py --publish "127.0.0.1:$port" --loop --no-render ${PUBLISH_ARGS:-}) \
        >"$out/publisher.log" 2>&1 &
    fpid=$! ;;
  *) echo "feed must be replay|live"; kill $rpid; exit 2 ;;
esac

status=0
wait $rpid || status=$?
kill $fpid 2>/dev/null || true; pkill -P $fpid 2>/dev/null || true; wait $fpid 2>/dev/null || true
echo "renderer exit=$status  ->  $out"
ls "$out"/*.png 2>/dev/null | sed 's/^/  /'
python3 -c 'import json,sys; s=json.load(open(sys.argv[1])); print("  source=%s packets=%d mean_rate=%.1f pkt/s fps=%.1f shots=%d/%d" % (s["source"], s["packets_received"], s["mean_rate_pkt_s"], s["mean_fps"], s["screenshots_saved"], len(s["screenshots"])))' "$out/stats.json"
exit $status
