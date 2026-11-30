# CLAUDE.md — petctl project instructions

## Project Overview

**Read `docs/PET_PURPOSE.md` first: it states what PET is for (the owner's own statement) and a decision guide derived from it. Use it when choosing between options.**

petctl is the control framework for PET, a robotic art installation exploring embodiment, affect, and AI through human-robot touch interaction. PET is an 11-module snake-like robot (head + 9 middle + tail; 10 joints) with triangular prism body segments. The length of 11 modules was chosen by the owner for the rebuilt robot (2026-11-26); the earlier build had 8 modules. Each module has 3 sensor faces (left, right, middle) with touch and pressure sensors, and a single-axis revolute joint (Z-axis).

**PET is a twist chain** (an oblique swivel joint chain with Rubik's Snake geometry), **not a pitch/yaw snake robot.** Each joint axis is at 45° to the chain and neighbouring axes are 90° apart, so no joint bends the body in a single plane on its own: a single joint twists everything downstream, and bending comes from combining neighbouring joints. Do not apply pitch/yaw snake-robot assumptions (planar serpenoid waves, per-joint "horizontal"/"vertical" roles, single-joint bending) without checking them against this geometry. The CPG in `petctl/rl/cpg.py` works in joint-pair coordinates for this reason.

## Architecture

```
Controller
├── RobotBackend       RobotBackend (real robot) | MockBackend (offline)
├── ControlScheme      KeyboardControlScheme | BehaviorEngine | custom
└── Visualizer         RerunVisualizer (3D pose + sensor charts)
```

Components are swappable ABCs. Control schemes never touch the backend directly — they only see `RobotState` and emit `ServoCommand` objects.

## Key Technical Facts

- **Module 0 is the head — no servo.** Servo IDs are 1–10 on the 11-module build (modules 1–10 each have one joint); the earlier 8-module build used 1–7. (The 11-module IDs follow the same convention; verify on the rebuilt hardware.)
- **Odd modules have left/right sensors swapped** for body-frame consistency (handled in RobotBackend.\_read_sensors, transparent to everything above)
- **m0 and all odd modules**: top-row pad order is front↔rear reversed (index 0↔2 swapped) on both side faces — corrected in `_parse_sensor_response`. m0 additionally has its middle pads fully reversed.
- **All joints are single-axis Z revolute** — positive angle = one direction, negative = the other, muli-turn
- **Motor hardware:** SteadyWin GIM3505-8 (8:1 planetary BLDC) motors in MIT mode over CAN bus (1 Mbps). Data and measurements: `docs/plans/MOTOR_GIM3505.md`. The driver profile in `petctl/motors/gl40.py` is still the old CubeMars GL40 II profile (same MIT frame layout, different encoding ranges and current model) until a GIM3505-8 profile is written.
- **Position units:** radians (`0.0` = software home offset per motor)
- **Protocol:** SLCAN text frames over WebSocket (`t{id:03X}8...`), no binary WS frames
- **Robot hostname:** pet-robot.local:8080
- **Control loop:** 30Hz async

## Code Conventions

- Python 3.10+, type hints everywhere
- Dataclasses for data types, ABCs for plugin interfaces
- `from __future__ import annotations` in all files
- Docstrings on all public classes and methods
- Async for backend communication, sync for control schemes and behaviors
- Imports: standard library → third-party → petctl (separated by blank lines)
- No global mutable state — pass dependencies through constructors

## Running

```bash
pip install -e .
petctl run                                              # mock backend, stroke-curl, Rerun viz
petctl run --backend robot                             # real robot, stroke-curl
petctl run --backend robot --control ollama            # real robot with LLM-driven behavior
petctl run --backend robot --control neighbor-assist-drift  # specific motion pattern
petctl run --backend robot --limp                      # limp mode for calibration
petctl run --backend robot --calibrate                 # re-zero software offsets to current pose on connect
petctl run --backend mock --mode mock-sensor-sine      # animated mock sensor data
petctl info                                            # print robot status
```

`--control` selects the motion pattern; `--mode` selects the MockBackend sensor simulation mode (not related to motion).

## Safety

Import all hardware limits from `petctl/config.py` — never hardcode servo limits, torque values, or speed values in other modules. See config.py for the full set of constraints.

## Task Tracking

**Plans** live in `docs/plans/` — long-range design intent, freely revised as understanding evolves. At the start of an implementation session, read the relevant plan. Update it when decisions change; don't preserve outdated intent.

Unchecked `[ ]` items in a plan are the backlog of implied upcoming tasks. When work is about to start on an item, create a GitHub issue and link it inline. When done, check off `[x]` and close the issue.

**GitHub issues** (https://github.com/nsted/pet-control/issues) are created just-in-time — not all at once from a plan. Issues should be concrete enough to close within a session or two. If a plan changes, update the plan doc; don't retroactively edit closed issues.

**Always ask the user before creating, closing, or commenting on any GitHub issue.**

**RL curriculum sessions (credit budget):** read `docs/plans/CURRICULUM_STATE.md` first (current state, next action, token-cost rules); don't read `docs/plans/archive/` or the whole `CURRICULUM_LOG.md`. Monitor training with `scripts/rl/event_watch.sh` (via Monitor), not a polling cron. Follow written stop rules without consulting the expert; keep log entries to ≤ 5 lines.

## Design Reference

See `docs/design/` for architecture sketches and the staged implementation plan.

**These files are DESIGN REFERENCE** — read them for intent, patterns, and interfaces, but implement fresh following the existing code conventions in petctl/. Do not copy-paste from sketches.

- `docs/design/IMPLEMENTATION_PLAN.md` — staged build plan with prompts
- `docs/design/config.py` — safety limits (implement first as petctl/config.py)
- `docs/design/*_sketch.py` — behavior engine, nestle, recoil, undulate, posture, touch events, demo

### Behavior System (being implemented)

- Behaviors produce angle CONTRIBUTIONS (degrees), not absolute positions
- BehaviorEngine sums weighted contributions from all active behaviors
- Valence is continuous (-1 to +1), not discrete behavior switching
- Reflexes are short-duration overrides that fade back to valence-driven behavior
- Gain/spread/falloff values in sketches are initial guesses — will be tuned on real hardware

## Testing

```bash
pip install -e ".[dev]"
pytest
```

Tests are not yet written — add them as you implement new modules.

## Dependencies

- rerun-sdk: 3D visualization
- pynput: keyboard capture
- typer: CLI
- numpy: rotation math
- websockets: asyncio WebSocket transport for SLCAN/API text frames
- Optional: torch (for future ML control schemes)

## Vendor / reference trees

If `docs/vendor/` contains third-party snapshots (e.g. historical servo SDKs),
treat them as **read-only** archival reference; do not modify. CubeMars MIT and
the live robot protocol are implemented in `petctl/backends/robot.py` and
firmware docs outside this repo unless vendored here.

## Permissions

- You have my permission to do whatever you need to complete the task with the following exceptions:
- Do not delete any files or directories outside of the working folder without explicitly asking permission
- Do not do any operations at root level without explicitly asking permission
- Do not move the robot without explicitly asking permission
- Do not install any software or files from the internet without explicitly asking permission

## Preferences

- Work independently and iteratively as much as possible without user intervention to complete tasks
- Run programs independently to validate changes before assuming they are successful and complete
- Use logging to assist validation, and read the results
- Look through codebase and documentation to answer questions and only if you don't find an answer then ask the user
- **Videos (standing rule, owner 2026-11-30: "I don't want to continuously ask"):** every trial / run that produces a result gets a video of its BEST output, made without being asked. Render it when the run ends (scripts are `scripts/selfmodel/video_*.py`; copy one), compare against the baseline or the library where there is one (same terrain / start / seed, labelled), caption what is shown (stage, parameters, measured numbers, true state marked as privileged), look at several frames before reporting it, and register it in `docs/plans/VIDEOS.md` (run, script, path, what it shows). Negative results get a video of the best candidate when that is cheap. Check the opening frames (no overlapping starts) and create the renderer AFTER writing a terrain (the heightfield is uploaded at renderer creation). Videos and media are never committed (`docs/media/` is git-ignored). Report the path in the run's summary message.
- **Rugged terrain (owner 2026-11-30):** rugged-terrain work has NO flat starting point: use `generate_rugged(amp, seed, flat_start=False)` (the whole ground is rugged, the robot starts on rugged ground). Raise the relief only as the robot proves itself (curriculum), and compare with the CMA-ES gaits at matched amplitudes (`docs/plans/ROUGH_TERRAIN_GAITS.md`).
