#!/usr/bin/env bash
# Copy the demo recordings and figures the deck uses from out/ into slides/media/ (committed with the deck).
# Run after regenerating any demo video. Missing sources are reported, and the deck shows a
# placeholder for them instead of a broken video.
set -uo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"
out="$root/out"
media="$here/media"
mkdir -p "$media"

missing=0

# copy <source relative to out/> <name in media/>
copy() {
    if [[ -f "$out/$1" ]]; then
        cp -f "$out/$1" "$media/$2"
        echo "ok      $2"
    else
        echo "MISSING out/$1"
        missing=1
    fi
}

# still <source relative to out/> <name in media/> <width>: downscale a large PNG to a JPEG
still() {
    if [[ -f "$out/$1" ]]; then
        ffmpeg -loglevel error -y -i "$out/$1" -vf "scale='min($3,iw)':-2" -q:v 3 "$media/$2"
        echo "ok      $2"
    else
        echo "MISSING out/$1"
        missing=1
    fi
}

# Chapter 2: failure modes, MuJoCo physics + Bevy (just bevy failure explosion|jitter)
copy 02-mujoco-bevy/failure/explosion.mp4     failure_explosion.mp4
copy 02-mujoco-bevy/failure/jitter.mp4        failure_jitter.mp4

# Chapter 3: render-pipeline stages of one Bevy frame (just bevy stages)
for st in wireframe mesh color lighting tonemap; do
    copy 02-mujoco-bevy/stages/$st.jpg        stage_$st.jpg
done

# Chapter 6: the five SO-101 demos
copy 01-mujoco/so101_pick.mp4                 d01_mujoco.mp4
copy 03-gazebo/so101_pick_gazebo.mp4          d02_gazebo.mp4
copy 04-gazebo-unreal/matched.mp4             d03_unreal_matched.mp4
copy 04-gazebo-unreal/modes_side_by_side.mp4  d03_unreal_modes.mp4
copy 05-isaac/so101_pick.mp4                  d04_isaac.mp4
copy 05-isaac/sim2real/so101_pick.mp4         d04_isaac_sim2real.mp4
copy 04-gazebo-unreal/matched_real.mp4        d03_unreal_real.mp4
copy 02-mujoco-bevy/demo.mp4                  d05_bevy.mp4
copy 02-mujoco-bevy/sim2real/real_cam.mp4     d05_bevy_real_cam.mp4

# Chapter 3: the camera on the gripper (SPEC dressing.gripper_camera), next to each webcam video above
copy 04-gazebo-unreal/matched_gripper.mp4     d03_unreal_gripper.mp4
copy 05-isaac/sim2real_gripper/so101_pick.mp4 d04_isaac_gripper.mp4
copy 02-mujoco-bevy/sim2real/gripper_cam.mp4  d05_bevy_gripper.mp4

# Chapter 6: block wall (contact-rich) in three renderers
copy 02-mujoco-bevy/wall/wall.mp4             wall_bevy.mp4
copy 04-gazebo-unreal/wall/unreal-wall.mp4    wall_unreal.mp4
copy 05-isaac/wall/so101_wall.mp4             wall_isaac.mp4

# Chapter 3: SO-101 x Mini Jenga, MuJoCo vs Gazebo-DART (just jenga)
copy jenga_precarious/side_by_side.mp4        jenga_side_by_side.mp4

# Chapter 6: same scene contract, three renderers; same renderer, two physics engines
still sim2real/renderers_side_by_side.png             sim2real_renderers.jpg 2400
still 04-gazebo-unreal/same_renderer_two_physics.png  unreal_two_physics.jpg 2000
still compare/compare.png                             compare_so101.jpg 1800

# Chapter 5 / 7: Husky A300 (husky-outdoor branch)
still compare/husky.png                               compare_husky.jpg 1800
copy 01-mujoco/husky/husky.mp4                husky_mujoco.mp4
copy husky-field/renderers.mp4                husky_renderers.mp4
copy husky-field/no_collider/physics/husky.mp4 husky_no_collider.mp4
copy 04-gazebo-unreal/husky-mismatch/husky.mp4  husky_unreal_mismatch.mp4
copy 04-gazebo-unreal/husky-aligned/husky.mp4   husky_unreal_aligned.mp4

du -sh "$media"
exit $missing
