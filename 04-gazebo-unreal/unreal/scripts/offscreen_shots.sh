#!/usr/bin/env bash
# Headless end-to-end check: a link-pose-v1 sender + the Unreal renderer offscreen, screenshots keyed
# to sim_time, then both stop.  Usage:
#   scripts/offscreen_shots.sh [MODE] [SENDER...]
# MODE defaults to matched. SENDER defaults to replaying common/recordings/so101_pick.jsonl (MuJoCo);
# for the real demo 04 pass the Gazebo publisher command instead (it must send to 127.0.0.1:$PORT).
# Uses the GPU: do not run while another GPU-heavy job (Isaac Sim) is busy.
set -Eeuo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/engine_env.sh"
mode=${1:-matched}; shift || true
port=${SIMARM_PORT:-15700}
shots=${SIMARM_SHOTS:-0.5,3.0,5.5,7.5,10.0,12.5,14.9}
shot_dir="$SIMARM_OUT/unreal_$mode"
rm -rf "$shot_dir"; mkdir -p "$shot_dir"
if (($#)); then sender=("$@"); else
  sender=(python3 "$SIMARM_REPO_ROOT/tools/link_pose_replay.py" "$SIMARM_REPO_ROOT/common/recordings/so101_pick.jsonl"
          --loop --pause 3 --target "127.0.0.1:$port" --quiet)
fi
cleanup() { [[ -n "${sender_pid:-}" ]] && kill "$sender_pid" 2>/dev/null || true; }
trap cleanup EXIT
# Start the renderer first; the sender loops, so shots are taken on the first full pass after load.
"$SIMARM_UNREAL_DIR/scripts/run_renderer.sh" --mode "$mode" --port "$port" --offscreen \
  --shots "$shots" --shot-dir "$shot_dir" --quit-after "${SIMARM_TIMEOUT:-180}" >"$shot_dir/renderer.log" 2>&1 &
renderer_pid=$!
"${sender[@]}" & sender_pid=$!
wait "$renderer_pid" || true
ls -1 "$shot_dir"/*.png 2>/dev/null || printf 'no screenshots written; see %s/renderer.log\n' "$shot_dir" >&2
[[ -f "$shot_dir/unreal_status.json" ]] && cat "$shot_dir/unreal_status.json" && echo
