# Robotics Simulator: Physics & Rendering — root Justfile
#
# Each demo directory owns its own Justfile; this file only delegates, so it never becomes a
# second source of truth for launch flags. Pass any demo recipe through, e.g.:
#
#   just mujoco viewer          # 01: MuJoCo physics + MuJoCo viewer
#   just bevy live              # 02: MuJoCo physics + Bevy renderer
#   just gazebo run             # 03: DART physics + Ogre2 (gz sim GUI)
#   just unreal run             # 04: DART physics + Unreal (see 04-gazebo-unreal/Justfile)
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

# 04 Gazebo DART physics + Unreal renderer (swap #2, asset-correspondence modes)
unreal *args:
    cd 04-gazebo-unreal && just {{args}}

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
    for demo in mujoco bevy gazebo unreal isaac; do
      echo "=== $demo"
      just "$demo" verify || { echo "FAIL: $demo"; status=1; }
    done
    exit $status

# overlay every run.csv that exists -> out/compare/compare.png
compare *csvs="":
    #!/usr/bin/env bash
    set -euo pipefail
    csvs="{{csvs}}"
    if [[ -z "$csvs" ]]; then
      csvs=$(ls {{out}}/01-mujoco/run.csv {{out}}/03-gazebo/run.csv \
                {{out}}/04-gazebo-unreal/matched/run.csv {{out}}/05-isaac/run.csv 2>/dev/null | tr '\n' ' ')
    fi
    [[ -n "$csvs" ]] || { echo "no run.csv yet; run 'just verify-all' first" >&2; exit 1; }
    mkdir -p {{out}}/compare
    uv run tools/compare.py $csvs -o {{out}}/compare/compare.png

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
