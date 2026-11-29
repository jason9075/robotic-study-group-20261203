#!/usr/bin/env bash
# CPU-only checks of the renderer's logic (no window, no GPU): conversion math, URDF parse, mesh assets,
# a recorded link-pose-v1 stream, and optionally live UDP.  Usage:
#   scripts/probe.sh                 self-test + common/recordings/so101_pick.jsonl
#   scripts/probe.sh --listen 4      ... plus listen on udp:15700 for 4 s (start a sender first)
set -Eeuo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/engine_env.sh"
mkdir -p "$SIMARM_OUT"
extra=()
port=15700
while (($#)); do
  case "$1" in
    --listen) extra+=("-Listen=$2"); shift 2 ;;
    --port) port=$2; shift 2 ;;
    *) printf 'unknown option %s\n' "$1" >&2; exit 2 ;;
  esac
done
report="$SIMARM_OUT/probe_report.json"
log="$SIMARM_OUT/probe.log"
rm -f "$report"
status=0
"$UE_EDITOR_CMD" "$SIMARM_PROJECT" -run=LinkPoseProbe -SelfTest \
  -Recording="$SIMARM_REPO_ROOT/common/recordings/so101_pick.jsonl" "-PosePort=$port" "${extra[@]}" \
  -Out="$report" -nullrhi -unattended -nosplash -nosound -stdout >"$log" 2>&1 || status=$?
grep -E 'LogLinkPoseProbe' "$log" | sed 's/^.*LogLinkPoseProbe: \(Display: \)\?/  /'
[[ -f "$report" ]] || { printf 'probe did not write %s (exit %s); see %s\n' "$report" "$status" "$log" >&2; exit 1; }
exit "$status"
