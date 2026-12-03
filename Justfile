# Robotics Simulator: Physics & Rendering — root Justfile
#
# Each demo directory owns its own Justfile; this file only delegates, so it never becomes a
# second source of truth for launch flags. Pass any demo recipe through, e.g.:
#
#   just mujoco viewer          # 01: MuJoCo physics + MuJoCo viewer
#   just bevy live              # 02: MuJoCo physics + Bevy renderer
#   just gazebo run             # 03: DART physics + Ogre2 (gz sim GUI)
#   just unreal scene=render-only  # 04: DART physics + Unreal, scene matched|render-only|physics-only
#   just isaac run              # 05: PhysX + RTX
#   just mujoco                 # with no recipe: list that demo's recipes
#
# GPU rule for the live talk: never run Isaac Sim and Unreal at the same time (12 GB VRAM).

set shell := ["bash", "-uc"]

out := justfile_directory() / "out"
# shared GPU mutex between agents/scripts: Unreal and Isaac steps run under `flock` on it
gpu_lock := "/tmp/study-group-gpu.lock"

# list recipes
default:
    @just --list --unsorted

# --- demos (delegation) ------------------------------------------------------

# 01 MuJoCo physics + MuJoCo native viewer
mujoco *args:
    cd 01-mujoco && just {{args}}

# 02 MuJoCo physics + Bevy renderer (swap #1: same physics, new renderer)
bevy *args:
    cd 02-mujoco-bevy && just {{args}}

# 03 Gazebo Harmonic: DART physics + Ogre2 renderer
gazebo *args:
    cd 03-gazebo && just {{args}}

#   just unreal                          -> live talk, scene=matched, overview camera
#   just unreal scene=render-only        -> or: just unreal render-only closeup
#   just unreal real                     -> webcam viewpoint; dressing=bare for the plain stage
#   just unreal verify physics-only      -> any other word is passed through as a 04 recipe
# 04 Gazebo DART + Unreal renderer (swap #2); scene=matched|render-only|physics-only, camera=overview|closeup|real, dressing=sim2real|bare
unreal *args:
    #!/usr/bin/env bash
    set -euo pipefail
    cd 04-gazebo-unreal
    set -- {{args}}
    case "${1:-}" in
      ""|scene=*|matched|render-only|physics-only|camera=*|overview|closeup|real|dressing=*|sim2real|bare|hud=*) exec just run "$@" ;;
      *) exec just "$@" ;;
    esac

# 05 Isaac Sim: PhysX + RTX
isaac *args:
    cd 05-isaac && just {{args}}

# --- talk slides ---------------------------------------------------------------

# copy demo videos from out/ into slides/media, then serve the HTML deck (P = presenter view, N = notes)
slides port="8123":
    -slides/collect_media.sh
    @echo "deck: http://127.0.0.1:{{port}}/  (file://{{justfile_directory()}}/slides/index.html also works)"
    python3 -m http.server {{port}} --bind 127.0.0.1 -d slides

# serve the deck and synced speaker notes on the local network
dev port="8123":
    -slides/collect_media.sh
    python3 slides/serve.py {{port}}

# --- whole project -------------------------------------------------------------

# one-time environment setup for the demos that have a setup step
setup:
    just props || echo "warning: just props failed (offline?); demos fall back to the bare scene"
    just mujoco setup
    just gazebo setup
    just bevy build

# headless verification of every demo, one at a time (GPU-heavy ones never overlap)
verify-all:
    #!/usr/bin/env bash
    set -uo pipefail
    status=0
    for demo in mujoco bevy gazebo isaac; do
      echo "=== $demo"
      just "$demo" verify || { echo "FAIL: $demo"; status=1; }
    done
    echo "=== unreal (3 scene modes)"
    (cd 04-gazebo-unreal && just verify-all) || { echo "FAIL: unreal"; status=1; }
    just compare || status=1
    exit $status

#   01 out/01-mujoco/so101_pick.mp4         03 out/03-gazebo/so101_pick_gazebo.mp4
#   02 out/02-mujoco-bevy/demo.mp4          04 out/04-gazebo-unreal/{matched,render-only,physics-only,modes_side_by_side}.mp4
#   05 out/05-isaac/so101_pick.mp4
# (sim2real dressing by default in 02/04/05; the Unreal and Isaac steps take /tmp/study-group-gpu.lock)
# regenerate all five demos' videos, one GPU program at a time (~35 min)
videos:
    just mujoco headless
    just bevy video
    just gazebo headless
    cd 04-gazebo-unreal && flock {{gpu_lock}} just video-all
    flock {{gpu_lock}} just isaac headless
    just stop

# overlay the physics logs (01, 03, 04-matched, 05) -> out/compare/compare.png + summary.md
compare *csvs="":
    #!/usr/bin/env bash
    set -euo pipefail
    mkdir -p {{out}}/compare
    if [[ -n "{{csvs}}" ]]; then
      exec uv run tools/compare.py {{csvs}} -o {{out}}/compare/compare.png --md {{out}}/compare/summary.md
    fi
    files=(); labels=()
    add() { [[ -f "$1" ]] && { files+=("$1"); labels+=("$2"); } || echo "skip (missing): $1" >&2; }
    add {{out}}/01-mujoco/run.csv             "01 MuJoCo"
    add {{out}}/03-gazebo/run.csv             "03 Gazebo-DART"
    add {{out}}/04-gazebo-unreal/matched/run.csv "04 DART->Unreal"
    add {{out}}/05-isaac/run.csv              "05 Isaac-PhysX"
    (( ${#files[@]} )) || { echo "no run.csv yet; run 'just verify-all' first" >&2; exit 1; }
    uv run tools/compare.py "${files[@]}" --labels "${labels[@]}" \
        -o {{out}}/compare/compare.png --md {{out}}/compare/summary.md

#   cfg = common/jenga_precarious.yaml (default: a late-game tower that must fall when the arm
#   pushes a block out), common/jenga.yaml, common/jenga_short.yaml. Both engines read the same
#   file; outputs in out/<cfg stem>/. Re-compose only: just jenga-compose
# SO-101 x Mini Jenga: same tower, same poke, MuJoCo vs Gazebo-DART side by side
jenga cfg="common/jenga_precarious.yaml":
    just mujoco jenga {{cfg}}
    just gazebo jenga {{cfg}}
    just jenga-compose {{cfg}}

# compose out/<cfg stem>/{mujoco,gazebo} into side_by_side.mp4; extra args go to the tool (e.g. --slow 8 12 4)
jenga-compose cfg="common/jenga_precarious.yaml" *args="--still 10":
    JENGA_CONFIG={{cfg}} python3 tools/jenga_side_by_side.py {{args}}

# download the sim2real dressing assets (YCB + Poly Haven) into assets/props/ (git-ignored, idempotent)
props *args:
    uv run tools/fetch_props.py {{args}}

# check the dressing layout (keep-out, table, camera) and draw out/sim2real/layout.png
props-layout:
    mkdir -p {{out}}/sim2real
    uv run tools/plot_layout.py -o {{out}}/sim2real/layout.png

#   -> out/sim2real/renderers_side_by_side.png (+ src/{bevy,unreal,isaac_rtx,isaac_pt}.png); ~5 min, GPU
# the three "real" webcam stills (Bevy / Unreal / Isaac RTX) at the same trajectory time, side by side
sim2real t="8.2":
    #!/usr/bin/env bash
    set -euo pipefail
    d={{out}}/sim2real; mkdir -p "$d/src"
    tt=$(printf '%05.2f' {{t}})
    (cd 02-mujoco-bevy && PORT=15797 SHOTS={{t}} scripts/shoot.sh replay ../../out/sim2real/_bevy real --no-overlay --dressing sim2real)
    cp "$d/_bevy/shot_00_t$tt.png" "$d/src/bevy.png"
    (cd 04-gazebo-unreal && SHOTS={{t}} flock /tmp/study-group-gpu.lock bash scripts/run_demo.sh verify matched real hud=off; just stop >/dev/null 2>&1 || true)
    cp "{{out}}/04-gazebo-unreal/matched/unreal_real/unreal_matched_t$tt.png" "$d/src/unreal.png"
    (cd 05-isaac && flock /tmp/study-group-gpu.lock just props-usd && flock /tmp/study-group-gpu.lock scripts/isaac-python.sh run.py --headless --dressing sim2real \
        --out "$d/_isaac" --frames 0 --still-t {{t}} --pt-spp 512; just stop >/dev/null 2>&1 || true)
    cp "$d/_isaac/real_cam.png" "$d/src/isaac_rtx.png"; cp "$d/_isaac/real_cam_pt.png" "$d/src/isaac_pt.png"
    python3 tools/sim2real_side_by_side.py "$d/src/bevy.png" "$d/src/unreal.png" "$d/src/isaac_rtx.png" \
        -o "$d/renderers_side_by_side.png" --t {{t}}

# replay the committed link-pose-v1 recording to a renderer (no physics anywhere)
replay target="127.0.0.1:15700":
    uv run tools/link_pose_replay.py common/recordings/so101_pick.jsonl --target {{target}} --loop

# stop anything a demo may have left running
stop:
    -just gazebo stop
    -just isaac stop
    # [U]/[t] bracket: the pattern must not match this recipe's own `bash -c` command line
    -pkill -f '[U]nrealEditor.*SimArm' 2>/dev/null; true
    -pkill -f '[t]ools/link_pose_replay.py' 2>/dev/null; true

# post a progress line to the Discord webhook in .env
notify msg:
    tools/notify.sh "{{msg}}"

# upload a file (video/screenshot) to the Discord webhook in .env
notify-file file msg="":
    tools/notify_file.sh "{{file}}" "{{msg}}"
