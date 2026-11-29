#!/usr/bin/env bash
# Mesh pipeline, fully headless (CPU only, -nullrhi; no window, no GPU):
#   1. tools/stl_to_gltf.py      STL -> glTF (+ URDF copy, scene.json, expected bounds)   [uv, plain Python]
#   2. tools/ue_import_assets.py glTF -> StaticMesh assets, bounds check, build the level  [Unreal Python]
set -Eeuo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/engine_env.sh"
mkdir -p "$SIMARM_OUT"
robot_dir="$(dirname "$SIMARM_PROJECT")/Robot"

uv run --script "$SIMARM_UNREAL_DIR/tools/stl_to_gltf.py" --out "$robot_dir"

report="$SIMARM_OUT/import_report.json"
rm -f "$report"
export SIMARM_ROBOT_DIR="$robot_dir" SIMARM_IMPORT_REPORT="$report"
log="$SIMARM_OUT/import_assets.log"
printf '[simarm] importing into Unreal (headless editor, -nullrhi); log: %s\n' "$log"
# Start on the engine's Entry map so the script may delete/rebuild our own map.
status=0
"$UE_EDITOR_CMD" "$SIMARM_PROJECT" /Engine/Maps/Entry \
  -ExecutePythonScript="$SIMARM_UNREAL_DIR/tools/ue_import_assets.py" \
  -unattended -nosplash -nullrhi -nosound -stdout -NoLiveCoding >"$log" 2>&1 || status=$?

# quit_editor() often exits non-zero; trust only the report the script writes at the very end.
if [[ ! -f "$report" ]]; then
  printf '[simarm] import did not finish (editor exit %s); see %s\n' "$status" "$log" >&2
  exit 1
fi
python3 - "$report" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
for stem, m in sorted(r["meshes"].items()):
    print(f"  {stem:36s} {'ok ' if 'error' not in m else 'ERR'} bounds err {m.get('bounds_err_cm', float('nan')):.4f} cm  {m.get('error', '')}")
if r.get("level"):
    print(f"  level {r['level']['path']}: {len(r['level']['actors'])} actors")
for e in r["errors"]:
    print("  !", e.strip().splitlines()[-1])
print("[simarm] import", "OK" if r["ok"] else "FAILED")
sys.exit(0 if r["ok"] else 1)
PY
