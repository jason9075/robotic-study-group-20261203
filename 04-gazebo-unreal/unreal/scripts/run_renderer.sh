#!/usr/bin/env bash
# Launch SimArm as a pure renderer (UnrealEditor -game on the ArmStage map).
#   scripts/run_renderer.sh [--mode matched|render-only|physics-only] [--port 15700] [--camera overview|closeup|real|gripper]
#                           [--dressing sim2real|bare] [--no-hud]
#                           [--offscreen] [--shots 1,4,8] [--shot-dir DIR] [--shot-after SEC] [--quit-after SEC]
#                           [--res 1280x720] [--dry-run]
# Windowed by default (live talk). --offscreen renders without a window (-RenderOffscreen) and is meant
# for screenshots: --shots takes one PNG each time the packet sim_time passes a value, then quits.
set -Eeuo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/engine_env.sh"

mode=matched port=15700 camera=overview dressing=sim2real nohud=0 offscreen=0 shots="" shot_dir="" shot_after="" quit_after="" res=1280x720 dry=0
while (($#)); do
  case "$1" in
    --mode) mode=$2; shift 2 ;;
    --port) port=$2; shift 2 ;;
    --camera) camera=$2; shift 2 ;;
    --offscreen) offscreen=1; shift ;;
    --shots) shots=$2; shift 2 ;;
    --shot-dir) shot_dir=$2; shift 2 ;;
    --shot-after) shot_after=$2; shift 2 ;;
    --quit-after) quit_after=$2; shift 2 ;;
    --res) res=$2; shift 2 ;;
    --dry-run) dry=1; shift ;;
    --dressing) dressing=$2; shift 2 ;;
    --no-hud) nohud=1; shift ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
  esac
done
case "$mode" in matched|render-only|physics-only) ;; *) printf 'bad --mode %s\n' "$mode" >&2; exit 2 ;; esac
case "$dressing" in sim2real|bare) ;; *) printf 'bad --dressing %s (sim2real|bare)\n' "$dressing" >&2; exit 2 ;; esac
[[ "$res" =~ ^([0-9]+)x([0-9]+)$ ]] || { printf 'bad --res %s\n' "$res" >&2; exit 2; }
resx=${BASH_REMATCH[1]} resy=${BASH_REMATCH[2]}
content="$(dirname "$SIMARM_PROJECT")/Content"
[[ -f "$content/SimArm/Maps/ArmStage.umap" ]] || { printf 'no level yet: run `just assets` first\n' >&2; exit 2; }
[[ -f "$(dirname "$SIMARM_PROJECT")/Binaries/Linux/libUnrealEditor-SimArm.so" ]] || { printf 'not built: run `just build` first\n' >&2; exit 2; }

[[ -z "$shot_dir" ]] && shot_dir="$SIMARM_OUT/unreal_$mode"
args=("$SIMARM_PROJECT" /Game/SimArm/Maps/ArmStage -game
      "-SceneMode=$mode" "-PosePort=$port" "-Camera=$camera" "-Dressing=$dressing"
      "-ResX=$resx" "-ResY=$resy" -nosound -NoLiveCoding "-log=SimArm_$mode.log")
if [[ -n "$shots" || -n "$shot_after" ]]; then
  mkdir -p "$shot_dir"
  args+=("-ShotDir=$shot_dir")
  [[ -n "$shots" ]] && args+=("-ShotSimTimes=$shots")
  [[ -n "$shot_after" ]] && args+=("-ShotAfter=$shot_after")
  [[ "$offscreen" == 1 ]] && args+=(-QuitAfterShots)
fi
[[ -n "$quit_after" ]] && args+=("-QuitAfter=$quit_after")
[[ "$nohud" == 1 ]] && args+=(-NoOverlay)
if [[ "$offscreen" == 1 ]]; then
  args+=(-RenderOffscreen -unattended -ForceRes -stdout)
else
  args+=(-windowed)
fi
printf '[simarm] renderer mode=%s udp:%s camera=%s dressing=%s %s shots=%s -> %s\n' \
  "$mode" "$port" "$camera" "$dressing" "$([[ $offscreen == 1 ]] && echo offscreen || echo windowed)" "${shots:-none}" "$shot_dir"
if [[ "$dry" == 1 ]]; then printf "%q " "$UE_EDITOR" "${args[@]}"; echo; exit 0; fi
exec "$UE_EDITOR" "${args[@]}"
