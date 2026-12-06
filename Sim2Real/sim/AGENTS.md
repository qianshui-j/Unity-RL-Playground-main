# Repository Guidelines

## Project Structure & Module Organization

This repository runs a prebuilt Unity Player (`build/`) with ROS 2 Humble examples (`example/`). The Unity Editor project tree has been removed; restore it from backup only if you need to rebuild the Player or edit scenes.

- `build/Linux/` or `build/Windows/`: portable Player used at runtime (Zenoh bridge embedded).
- `example/dds/`: CycloneDDS loopback configs for host and Docker ROS.
- `example/ros2_ws/src/`: three flat packages for the complete flow: aimdk_msgs, x2_grasp and eldercare_delivery. Navigation messages/actions, implementation, maps and launch composition belong to eldercare_delivery.
- `example/ros2_ws/src/x2_grasp/`: the only production `x2_grasp`; verify its source manifest.
- `eldercare_delivery` uses ament_cmake to generate its msg/action interfaces and install navigation/workflow/safety/operator/perception/runtime Python subpackages and grouped configuration. It uses SDK IK and Unity Player feedback, without ROS whole-body collision prediction or a MoveIt dependency.
- `x2_grasp/urdf/simulation/` owns optional geometry snapshots; `SIMULATION_SOURCE_SHA256.json` verifies them separately from the unchanged 105-file SDK baseline.
- `example/ros2_ws/{build,install,log}`: standard colcon outputs. Build and load only this one workspace.
- `example/setup.bash`, `example/build.bash`, `example/ros2_humble.bash`: the three repository-level environment/build entrypoints.
- `docs/`: current manuals and interface contracts. Do not leave runtime scratch directories such as `validation/` or `.diagnostics/` inside the repo; keep full runtime outputs outside the repo (default `E:\X02Run\` on Windows or WSL local validation dirs) and archive lightweight reports to `../../test-reports/runs/` per root `../../AGENTS.md`. Required source records belong with their owning modules.
- Root `build/`, `release/`, and ROS `build/install/log`: generated or local files; exclude from commits.

## Build, Test, and Development Commands

Use the prebuilt Player at `build/Linux/X02ElderCareSimulator` (or the Windows portable build). Do not require Unity Hub/Editor to run the delivery flow.

Navigation, grasp planning and task completion run in external ROS; the Player keeps physical gait, joint/gripper execution, telemetry, practice scoring and safety guards. Build ROS with `colcon build` from `example/ros2_ws`, then source its `install/setup.bash`. Keep the currently used x2_grasp/x2_arm implementation and its 105-file integrity check. Run services.launch, the external Player, then delivery.launch. Current instructions live in `docs/getting-started.md`; historical plans are not startup instructions.

## Coding Style & Naming Conventions

ROS Python conventions and Ruff 0.11.13 configuration live in `example/ros2_ws/{README.md,pyproject.toml,.editorconfig}`. Use snake_case modules/functions, PascalCase classes, four-space indentation, single quotes and a 100-column target. Run `ruff check .` and `ruff format --check .` from the workspace. Preserve the deployed `src/x2_grasp` bytes and SDK/AimDK external names; it is excluded from formatting.

## Testing Guidelines

Prefer ROS workspace tests under `example/ros2_ws` and end-to-end Player runs. For task changes, exercise all four targets through navigation, grasp, return, and release; also check repeated input and failure recovery. Report observed runtime results separately from unit checks. Keep temporary builds, helper scripts, and raw `events.jsonl` outside the repository and archive only lightweight JSON reports/logs to `../../test-reports/runs/` (see root `../../AGENTS.md`).

### Linux Player screenshots

Capture the actual X11/XWayland Player window by ID. Desktop-coordinate capture can return black images on this desktop even when the Player is visible. Query the current window ID after every launch; do not reuse an old ID or assume a fixed display number.

```sh
printenv DISPLAY
xwininfo -root -tree | rg '灵犀X2护理任务仿真|UnityEnvironment|X02ElderCareSimulator'
# Replace the example hexadecimal ID with the Player ID returned above.
PLAYER_WINDOW_ID=0x2400008
ffmpeg -hide_banner -loglevel error -f x11grab \
 -window_id "$((PLAYER_WINDOW_ID))" -i "$DISPLAY" \
 -frames:v 1 -y /tmp/x02-player.png
```

Open and inspect the resulting PNG; a successful capture command or build alone does not prove correct rendering. Check text, controls, settings, and layout at 1600x900 and 1280x720 when changing the operator UI.

After interactive checks, restore the shared Player to its default layout (sidebars visible, event history collapsed, settings closed). Do not leave the user's window in a temporary test layout.

## Commit & Pull Request Guidelines

Use concise imperative subjects, such as `Fix grasp failure propagation`, with focused commits. PRs should describe behavior changes, validation, platform limitations, and related issues; attach screenshots or video for visible or physical behavior changes.

## Security & Configuration

Do not publish ASR credentials or tokens. Externalize secrets before distribution. Offline Sherpa speech currently supports Linux x86_64 only; verify platform-specific plugins before claiming portability.
