#!/usr/bin/env bash
# Demo 04 orchestration: Gazebo (03-gazebo, DART physics, no window) -> link-pose-v1 UDP -> Unreal 5.8 renderer.
#
#   scripts/run_demo.sh live   [matched|render-only|physics-only] [overview|closeup|real|gripper] [sim2real|bare] [hud=off]
#       gz headless + trajectory controller (loops) + pose publisher + Unreal WINDOWED (the talk).
#   scripts/run_demo.sh verify [matched|render-only|physics-only] [overview|closeup|real|gripper] [sim2real|bare] [hud=off]
#       Unreal OFFSCREEN first (waits until it is ready), then ONE Gazebo run that logs run.csv and
#       publishes poses; Unreal takes PNGs when the packet sim_time crosses SHOTS, then everything stops.
#       -> out/04-gazebo-unreal/<mode>/run.csv, out/04-gazebo-unreal/<mode>_[<camera>_]tXX.XX.png
#   scripts/run_demo.sh frames [matched|render-only|physics-only] [overview|closeup|real|gripper] [sim2real|bare] [hud=off]
#       Like verify, but SHOTS defaults to a dense sim-time grid (FPS, default 20) over the whole 15 s
#       run and the PNGs stay in out/04-gazebo-unreal/<mode>/video_<camera>/ (no run.csv, no copies);
#       scripts/make_video.sh turns them into an mp4. Offscreen Unreal reaches only ~6 fps while it
#       writes a PNG every frame, so Gazebo is slowed to RTF (default 0.2) for this run: the physics is
#       unchanged (same 2 ms steps, trajectory keyed to sim time), only wall-clock pacing differs.
#
# Words after the action are order-free and also accept key=value: scene=<mode>, camera=<cam>,
# dressing=sim2real|bare (render-side set dressing, default sim2real when `just assets` imported it;
# Gazebo never sees it), hud=on|off. Camera "real" is the shared webcam viewpoint, "gripper" the camera on the gripper (SPEC "Dressing").
# Env: SHOT_AFTER / QUIT_AFTER (live only: wall seconds after Unreal starts ticking), PORT (default 15700 live / 15704 verify), GZ_PARTITION (default so101_04),
#      SHOTS (default 2.6,5.7,8.2,11.8,14.9), FPS and RTF (frames only, defaults 20 and 0.2), UE_ROOT.
set -Eeuo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
root="$(cd "$here/.." && pwd -P)"
gz="$root/03-gazebo/scripts"
ue="$here/unreal/scripts"
out="$root/out/04-gazebo-unreal"

action=${1:-live}; shift || true
mode=matched camera=overview dressing=sim2real hud=on
for word in "$@"; do   # order-free words, so `just unreal real dressing=bare render-only` works
  case "$word" in
    scene=*) mode=${word#scene=} ;;
    matched|render-only|physics-only) mode=$word ;;
    camera=*) camera=${word#camera=} ;;
    overview|closeup|real|gripper) camera=$word ;;
    dressing=*) dressing=${word#dressing=} ;;
    sim2real|bare) dressing=$word ;;
    hud=*) hud=${word#hud=} ;;
    *) echo "unknown word '$word' (scene=matched|render-only|physics-only, camera=overview|closeup|real|gripper, dressing=sim2real|bare, hud=on|off)" >&2; exit 2 ;;
  esac
done
case "$mode" in matched|render-only|physics-only) ;; *) echo "bad scene '$mode' (matched|render-only|physics-only)" >&2; exit 2 ;; esac
case "$camera" in overview|closeup|real|gripper) ;; *) echo "bad camera '$camera' (overview|closeup|real|gripper)" >&2; exit 2 ;; esac
case "$dressing" in sim2real|bare) ;; *) echo "bad dressing '$dressing' (sim2real|bare)" >&2; exit 2 ;; esac
case "$hud" in on|off) ;; *) echo "bad hud '$hud' (on|off)" >&2; exit 2 ;; esac
look=(--dressing "$dressing")
[[ "$hud" == off ]] && look+=(--no-hud)
[[ "$camera" == gripper ]] && look+=(--res 640x480)   # SPEC dressing.gripper_camera resolution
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
  echo "[demo04] live: scene=$mode camera=$camera dressing=$dressing udp:$port GZ_PARTITION=$GZ_PARTITION"
  extra=()   # optional, for testing the windowed path unattended: SHOT_AFTER=40 QUIT_AFTER=60
  [[ -n "${SHOT_AFTER:-}" ]] && extra+=(--shot-after "$SHOT_AFTER" --shot-dir "$out/$mode/live")
  [[ -n "${QUIT_AFTER:-}" ]] && extra+=(--quit-after "$QUIT_AFTER")
  bash "$ue/run_renderer.sh" --mode "$mode" --camera "$camera" --port "$port" "${look[@]}" "${extra[@]}" \
    >"$out/$mode/renderer_live.log" 2>&1 &
  pids+=($!)
  wait_ready "$out/$mode/renderer_live.log"
  echo "[demo04] Unreal ready; starting Gazebo (headless, DART) + controller + pose publisher"
  python3 "$gz/controller.py" --launch headless --scene "$mode" --loop --publish "127.0.0.1:$port" &
  pids+=($!)
  wait "${pids[0]}" || true      # closing the Unreal window ends the demo
  exit 0
fi

[[ "$action" == verify || "$action" == frames ]] || { echo "unknown action '$action' (live|verify|frames)" >&2; exit 2; }
port=${PORT:-15704}
if [[ "$action" == frames ]]; then
  # one shot every 1/FPS s of sim time, stopping one frame short of the 15 s end so the last shot is
  # always crossed (Unreal then quits by itself)
  shots=${SHOTS:-$(python3 -c 'import sys; f=int(sys.argv[1]); print(",".join("%.2f" % (i / f) for i in range(1, 15 * f)))' "${FPS:-20}")}
  shot_dir="$out/$mode/video_$camera"
else
  shots=${SHOTS:-2.6,5.7,8.2,11.8,14.9}
  shot_dir="$out/$mode/unreal_$camera"
fi
rm -rf "$shot_dir"; mkdir -p "$shot_dir"
echo "[demo04] $action: scene=$mode camera=$camera dressing=$dressing udp:$port shots=$(tr ',' '\n' <<<"$shots" | wc -l)"
bash "$ue/run_renderer.sh" --mode "$mode" --camera "$camera" --port "$port" "${look[@]}" --offscreen \
  --shots "$shots" --shot-dir "$shot_dir" --quit-after "${SIMARM_TIMEOUT:-400}" >"$shot_dir/renderer.log" 2>&1 &
pids+=($!)
wait_ready "$shot_dir/renderer.log"
sleep "${WARMUP:-8}"   # let the first frames (shader warm-up) pass before physics starts
echo "[demo04] Unreal ready; one Gazebo run"
if [[ "$action" == frames ]]; then
  # Once the (still paused) world is up, lower its real-time factor. The controller waits 3 s after
  # the world appears before it unpauses, which leaves time for this request.
  (
    for _ in $(seq 120); do gz service -l 2>/dev/null | grep -qx /world/so101_pick/set_physics && break; sleep 0.5; done
    step=$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["physics"]["timestep"])' "$root/common/scene.yaml")
    gz service -s /world/so101_pick/set_physics --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean \
      --timeout 5000 --req "max_step_size: $step, real_time_factor: ${RTF:-0.2}" >/dev/null &&
      echo "[demo04] Gazebo real-time factor set to ${RTF:-0.2} (step $step s)"
  ) &
fi
csv_args=()
[[ "$camera" != closeup && "$action" == verify ]] && csv_args=(--csv "$out/$mode/run.csv")   # one CSV per mode is enough
python3 "$gz/controller.py" --launch headless --scene "$mode" --publish "127.0.0.1:$port" "${csv_args[@]}" \
  2>&1 | tee "$out/$mode/controller_$([[ $action == frames ]] && echo video_)$camera.log"
# Unreal quits by itself after the last shot (-QuitAfterShots); give it a moment.
for _ in $(seq 30); do kill -0 "${pids[0]}" 2>/dev/null || break; sleep 1; done
if [[ "$action" == frames ]]; then
  echo "[demo04] $(ls "$shot_dir"/*.png 2>/dev/null | wc -l) frames -> $shot_dir"
  exit 0
fi
suffix=$([[ "$camera" == overview ]] && echo "" || echo "${camera}_")$([[ "$dressing" == bare ]] && echo "bare_" || echo "")
for f in "$shot_dir"/unreal_"$mode"_t*.png; do
  [[ -e "$f" ]] || continue
  t=${f##*_t}; cp "$f" "$out/${mode}_${suffix}t${t}"
done
ls -1 "$out/${mode}_${suffix}"t*.png 2>/dev/null || echo "[demo04] no screenshots; see $shot_dir/renderer.log" >&2
[[ -f "$out/$mode/run.csv" ]] && python3 "$here/scripts/summarize.py" "$mode"
