#!/usr/bin/env bash
# Demo 04 orchestration: Gazebo (03-gazebo, DART physics, no window) -> link-pose-v1 UDP -> Unreal 5.8 renderer.
#
#   scripts/run_demo.sh live   [matched|render-only|physics-only] [overview|closeup]
#       gz headless + trajectory controller (loops) + pose publisher + Unreal WINDOWED (the talk).
#   scripts/run_demo.sh verify [matched|render-only|physics-only] [overview|closeup]
#       Unreal OFFSCREEN first (waits until it is ready), then ONE Gazebo run that logs run.csv and
#       publishes poses; Unreal takes PNGs when the packet sim_time crosses SHOTS, then everything stops.
#       -> out/04-gazebo-unreal/<mode>/run.csv, out/04-gazebo-unreal/<mode>_[<camera>_]tXX.XX.png
#
# The mode argument also accepts "scene=<mode>" (so `just run scene=render-only` works).
# Env: SHOT_AFTER / QUIT_AFTER (live only: wall seconds after Unreal starts ticking), PORT (default 15700 live / 15704 verify), GZ_PARTITION (default so101_04),
#      SHOTS (default 2.6,5.7,8.2,11.8,14.9), UE_ROOT.
set -Eeuo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
root="$(cd "$here/.." && pwd -P)"
gz="$root/03-gazebo/scripts"
ue="$here/unreal/scripts"
out="$root/out/04-gazebo-unreal"

action=${1:-live}; mode=${2:-matched}; camera=${3:-overview}
mode=${mode#scene=}; camera=${camera#camera=}
case "$mode" in matched|render-only|physics-only) ;; *) echo "bad scene '$mode' (matched|render-only|physics-only)" >&2; exit 2 ;; esac
case "$camera" in overview|closeup) ;; *) echo "bad camera '$camera' (overview|closeup)" >&2; exit 2 ;; esac
export GZ_PARTITION=${GZ_PARTITION:-so101_04}

pids=()
cleanup() {
  # SIGINT first: controller.py then stops its own gz sim server (own session, so it would outlive us).
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  for _ in $(seq 20); do
    alive=0; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    ((alive)) || break; sleep 0.5
  done
  for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done
  # Background jobs of a non-interactive shell ignore SIGINT, so the controller may not have stopped
  # its gz server. Stop any gz process left on OUR partition only (other demos use other partitions).
  local gp
  for gp in $(pgrep -f "gz sim" || true); do
    tr '\0' '\n' <"/proc/$gp/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" || continue
    kill -INT "$gp" 2>/dev/null || true; sleep 2; kill -KILL "$gp" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

wait_ready() {  # wait until the Unreal bridge has started (log line from AArmRenderBridge::BeginPlay)
  local log=$1 deadline=$((SECONDS + ${2:-400}))
  until grep -q "ArmRenderBridge: mode=" "$log" 2>/dev/null; do
    ((SECONDS < deadline)) || { echo "[demo04] Unreal not ready after timeout; see $log" >&2; return 1; }
    kill -0 "${pids[0]}" 2>/dev/null || { echo "[demo04] Unreal exited early; see $log" >&2; return 1; }
    sleep 2
  done
}

mkdir -p "$out/$mode"
if [[ "$action" == live ]]; then
  port=${PORT:-15700}
  echo "[demo04] live: scene=$mode camera=$camera udp:$port GZ_PARTITION=$GZ_PARTITION"
  extra=()   # optional, for testing the windowed path unattended: SHOT_AFTER=40 QUIT_AFTER=60
  [[ -n "${SHOT_AFTER:-}" ]] && extra+=(--shot-after "$SHOT_AFTER" --shot-dir "$out/$mode/live")
  [[ -n "${QUIT_AFTER:-}" ]] && extra+=(--quit-after "$QUIT_AFTER")
  bash "$ue/run_renderer.sh" --mode "$mode" --camera "$camera" --port "$port" "${extra[@]}" \
    >"$out/$mode/renderer_live.log" 2>&1 &
  pids+=($!)
  wait_ready "$out/$mode/renderer_live.log"
  echo "[demo04] Unreal ready; starting Gazebo (headless, DART) + controller + pose publisher"
  python3 "$gz/controller.py" --launch headless --scene "$mode" --loop --publish "127.0.0.1:$port" &
  pids+=($!)
  wait "${pids[0]}" || true      # closing the Unreal window ends the demo
  exit 0
fi

[[ "$action" == verify ]] || { echo "unknown action '$action' (live|verify)" >&2; exit 2; }
port=${PORT:-15704}
shots=${SHOTS:-2.6,5.7,8.2,11.8,14.9}
shot_dir="$out/$mode/unreal_$camera"
rm -rf "$shot_dir"; mkdir -p "$shot_dir"
echo "[demo04] verify: scene=$mode camera=$camera udp:$port shots=$shots"
bash "$ue/run_renderer.sh" --mode "$mode" --camera "$camera" --port "$port" --offscreen \
  --shots "$shots" --shot-dir "$shot_dir" --quit-after "${SIMARM_TIMEOUT:-400}" >"$shot_dir/renderer.log" 2>&1 &
pids+=($!)
wait_ready "$shot_dir/renderer.log"
sleep "${WARMUP:-8}"   # let the first frames (shader warm-up) pass before physics starts
echo "[demo04] Unreal ready; one Gazebo run"
csv_args=()
[[ "$camera" == overview ]] && csv_args=(--csv "$out/$mode/run.csv")   # one CSV per mode is enough
python3 "$gz/controller.py" --launch headless --scene "$mode" --publish "127.0.0.1:$port" "${csv_args[@]}" \
  2>&1 | tee "$out/$mode/controller_$camera.log"
# Unreal quits by itself after the last shot (-QuitAfterShots); give it a moment.
for _ in $(seq 30); do kill -0 "${pids[0]}" 2>/dev/null || break; sleep 1; done
suffix=$([[ "$camera" == overview ]] && echo "" || echo "${camera}_")
for f in "$shot_dir"/unreal_"$mode"_t*.png; do
  [[ -e "$f" ]] || continue
  t=${f##*_t}; cp "$f" "$out/${mode}_${suffix}t${t}"
done
ls -1 "$out/${mode}_${suffix}"t*.png 2>/dev/null || echo "[demo04] no screenshots; see $shot_dir/renderer.log" >&2
[[ -f "$out/$mode/run.csv" ]] && python3 "$here/scripts/summarize.py" "$mode"
