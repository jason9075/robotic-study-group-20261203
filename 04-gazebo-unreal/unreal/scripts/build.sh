#!/usr/bin/env bash
# Compile the SimArm editor target (CPU only, no window). Usage: scripts/build.sh [Development|DebugGame]
set -Eeuo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/engine_env.sh"
config=${1:-Development}
mkdir -p "$SIMARM_OUT"
log="$SIMARM_OUT/build_editor.log"
printf '[simarm] building SimArmEditor %s with %s (log: %s)\n' "$config" "$UE_ROOT" "$log"
set +e
"$UE_BUILD" SimArmEditor Linux "$config" -Project="$SIMARM_PROJECT" -WaitMutex -NoHotReloadFromIDE 2>&1 | tee "$log"
status=${PIPESTATUS[0]}
set -e
if [[ $status -ne 0 ]]; then
  printf '[simarm] build FAILED (exit %s); see %s\n' "$status" "$log" >&2
  exit "$status"
fi
ls -la "$(dirname "$SIMARM_PROJECT")/Binaries/Linux/"libUnrealEditor-SimArm*.so
printf '[simarm] build OK\n'
