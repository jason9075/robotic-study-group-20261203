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

# --- whole project -------------------------------------------------------------

# one-time environment setup for the demos that have a setup step
setup:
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
# regenerate all five demos' videos, one GPU program at a time (~20 min)
videos:
    just mujoco headless
    just bevy video
    just gazebo headless
    cd 04-gazebo-unreal && just video-all
    just isaac headless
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

# download the sim2real dressing assets (YCB + Poly Haven) into assets/props/ (git-ignored, idempotent)
props *args:
    uv run tools/fetch_props.py {{args}}

# check the dressing layout (keep-out, table, camera) and draw out/sim2real/layout.png
props-layout:
    mkdir -p {{out}}/sim2real
    uv run tools/plot_layout.py -o {{out}}/sim2real/layout.png

# replay the committed link-pose-v1 recording to a renderer (no physics anywhere)
replay target="127.0.0.1:15700":
    uv run tools/link_pose_replay.py common/recordings/so101_pick.jsonl --target {{target}} --loop

# stop anything a demo may have left running
stop:
    -just gazebo stop
    -just isaac stop
    -pkill -f 'UnrealEditor.*SimArm' 2>/dev/null
    -pkill -f 'tools/link_pose_replay.py' 2>/dev/null

# post a progress line to the Discord webhook in .env
notify msg:
    tools/notify.sh "{{msg}}"

# upload a file (video/screenshot) to the Discord webhook in .env
notify-file file msg="":
    tools/notify_file.sh "{{file}}" "{{msg}}"
