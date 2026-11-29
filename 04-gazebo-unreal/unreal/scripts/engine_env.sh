#!/usr/bin/env bash
# Sourced by the other scripts. Resolves the engine and project without touching anyone's .env:
#   UE_ROOT (env)  ->  ~/Downloads/UnrealEngine  ->  /opt/UnrealEngine
SIMARM_UNREAL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
SIMARM_REPO_ROOT="$(cd "$SIMARM_UNREAL_DIR/../.." && pwd -P)"
SIMARM_PROJECT="${SIMARM_PROJECT:-$SIMARM_UNREAL_DIR/SimArm/SimArm.uproject}"
SIMARM_OUT="${SIMARM_OUT:-$SIMARM_REPO_ROOT/out/04-gazebo-unreal}"

if [[ -z "${UE_ROOT:-}" ]]; then
  for candidate in "$HOME/Downloads/UnrealEngine" /opt/UnrealEngine; do
    if [[ -x "$candidate/Engine/Binaries/Linux/UnrealEditor" ]]; then
      UE_ROOT=$candidate
      break
    fi
  done
fi
if [[ -z "${UE_ROOT:-}" || ! -x "$UE_ROOT/Engine/Binaries/Linux/UnrealEditor" ]]; then
  printf 'Unreal Engine 5.8 not found; set UE_ROOT\n' >&2
  return 2 2>/dev/null || exit 2
fi
export UE_ROOT
UE_EDITOR="$UE_ROOT/Engine/Binaries/Linux/UnrealEditor"
UE_EDITOR_CMD="$UE_ROOT/Engine/Binaries/Linux/UnrealEditor-Cmd"
UE_BUILD="$UE_ROOT/Engine/Build/BatchFiles/Linux/Build.sh"
