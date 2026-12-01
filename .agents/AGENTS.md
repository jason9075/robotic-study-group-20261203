# Repository Guidelines

## Project Structure

The five numbered directories are runnable robotics demos. Bevy (`02-mujoco-bevy/`) renders poses from `01-mujoco/`. Unreal (`04-gazebo-unreal/`) renders poses from `03-gazebo/`. Isaac Sim (`05-isaac/`) runs its own physics and renderer. Each demo owns its launch recipes and documents its prerequisites in its README.

Keep robot models and meshes in `assets/`, shared scene and trajectory definitions in `common/`, and cross-demo comparison and replay scripts in `tools/`. Write run logs, frames, and videos to the ignored `out/<demo>/` directory.

## Setup, Build, and Local Runs

Run these commands from the repository root.

- `just setup` fetches scene props, prepares the MuJoCo and Gazebo environments, and builds the Bevy viewer.
- `just bevy build` rebuilds the Rust viewer after changes to `02-mujoco-bevy/src/`.
- `just mujoco viewer` opens the native viewer and loops the pick-and-place task.
- `just bevy live` runs the same physics with Bevy rendering.

## Coding Style and Shared Formats

Use four-space indentation and `snake_case` for Python and Rust functions. Keep engine-specific launch flags in the demo’s Justfile. Before changing units, quaternion order, pose packets, or CSV columns, read `common/SPEC.md` and update each affected consumer. Perform Unreal’s coordinate and unit conversions at its renderer boundary.

## Verification

Run the affected demo’s verification recipe. For example, `just mujoco verify` runs headlessly, then invokes `scripts/check_run.py` inside the demo to check cube lift and final placement against `run.csv`. For shared contract changes, run `just verify-all` on a machine with all engines installed. It verifies the demos sequentially and compares their logs.

## Commits and Pull Requests

Follow the short, descriptive subjects in Git history. Use an imperative for a feature or prefix a scoped change with its demo or area, such as `05-isaac:` or `docs:`. In a pull request, identify the affected demos and report the verification commands and results. Include a screenshot for rendering changes or the relevant comparison metrics for physics changes.
