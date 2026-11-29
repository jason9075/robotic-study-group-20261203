#!/usr/bin/env bash
# The only Python entry point of this demo: runs a script with Isaac Sim's bundled Python.
# ISAACSIM_ROOT defaults to ~/isaacsim (ISAACSIM_PATH is accepted too); override it for another install.
set -euo pipefail
: "${ISAACSIM_ROOT:=${ISAACSIM_PATH:-$HOME/isaacsim}}"
if [[ ! -x "$ISAACSIM_ROOT/python.sh" ]]; then
  echo "Isaac Sim not found at ISAACSIM_ROOT=$ISAACSIM_ROOT (set ISAACSIM_ROOT)" >&2
  exit 2
fi
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONNOUSERSITE=1      # keep ~/.local packages out of Kit's numpy world
export PYTHONUNBUFFERED=1
exec "$ISAACSIM_ROOT/python.sh" "$@"
