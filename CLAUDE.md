# SortBots — working notes for Claude

Multi-robot warehouse logistics on XLeRobot. Two independent sim tracks:
**Isaac Sim + ROS 2 Jazzy** (mobility, SLAM, Nav2 — the active one) and
**ManiSkill** (arm manipulation, conda env `lerobot`). They share no code and
must never share a shell.

## To run the sim, use the `sim-run` skill

Don't reverse-engineer the launch files. `scripts/sim_ctl.sh` is the entry
point, and the `sim-run` skill has the runbook, exit codes, and failure modes.

```bash
scripts/sim_ctl.sh status        # is anything running? (exit 4 = no session, 3 = no console)
scripts/sim_ctl.sh console start # bring the dashboard up, detached
scripts/sim_ctl.sh start explore_fresh && scripts/sim_ctl.sh wait running --timeout 420
scripts/sim_ctl.sh stop
```

## The real robot (Jetson Orin Nano + RealSense D435)

A third track: the same dashboard, driving hardware. It runs in a **Jazzy
container** (`docker/jetson/`) because JetPack 6 is Ubuntu 22.04/Humble. Never
source the Jetson host's `/opt/ros/humble` for SortBots. `scripts/jetson.sh
console` starts `run_console.sh --platform real` in the container, and `platform:
real` scenarios run `scripts/run_robot.sh` → `sortbots_bringup.launch.py
platform:=real`. Runbook: `docs/real-robot.md`.

- The real stack uses `use_sim_time:=false`, RTAB-Map visual odometry, and no IMU
  (a plain D435 has none, so `wait_imu_to_init` must be false). Nav2, the
  explorer and task_manager run only with `run_robot.sh --nav` (`real_explore`,
  `real_nav`); `nodes/base_driver.py` drives the wheels from `cmd_vel`.
- `/etc/nv_tegra_release` isn't visible inside the container, so
  `SORTBOTS_PLATFORM=real` has to be set there. `scripts/jetson.sh` sets it.
- The container's DDS is localhost-only on purpose, so a desktop sim on the LAN
  can't cross-talk with `/robot_0/*`.
- Driving it by hand and its one-button pick and place need no ROS: the operator
  view's **Robot** view, `serve.py --drive` on the machine the robot is plugged
  into (`docs/drive.md`). The arm's own tools (`scripts/arm.sh`, `handeye pick`)
  run in the `lerobot` env; one process owns a servo board or the D435 at a time.
- A second real robot, the **support** UGV (`robot_1`, its own Jetson `orin3`/`ugv-orin`, a
  CSI colour camera but no depth): `robots.yaml` `role`/`hosts` decide which robot a Jetson's
  console is, and `run_robot.sh --sensors color` is its depth-less stack (the camera is
  captured on the host, `jetson.sh cam`, and published by `nodes/csi_camera.py`). Its base is
  the Waveshare ESP32 board (`nodes/ugv_base.py`). Runbook: `docs/real-robot.md`, "The
  support robot".
- The arm's calibration is in the repo (`configs/calibration/`), not only in
  `~/.cache`: `scripts/calibration.sh install` on a new machine, `save` and commit
  after recalibrating. On the Jetson the Robot view runs on the host (miniforge's
  lerobot env) with the ROS console stopped, reached by SSH tunnel
  (`docs/real-robot.md`).
- `scripts/jetson.sh record start|stop` (or the launch form's **record bag** on a real run)
  writes a full recording: raw RGB-D, every topic, parameters/QoS, system load, host specs.
  `scripts/recording.py info|export|replay` uses it offline (`docs/recording.md`).
- A package task (nav → pick into the basket → nav → Unload) is task_manager with
  `--platform real` talking to `arm_driver` (`pick_request` with a `task_id` is
  answered on `/pick_result`), with a head-down zone survey at each stage pose
  (`nodes/zone_survey.py`, `zone_grid.py`). The pick leaves the robot in manip
  mode; task_manager asks for nav before driving again (`docs/real-robot.md`,
  "A package task").

## Layout

This is **not a colcon workspace** — there is no `src/`, no `package.xml`, no
`setup.py`. Everything is loose scripts referenced by path.

| | |
|---|---|
| `nodes/` | rclpy nodes (`explorer.py`, `task_manager.py`, …), run via `python3 <path>` |
| `launch/` | `ros2 launch ./launch/<file>` — by path, not package |
| `webui/` | dashboard (vanilla JS, no build step) + `serve.py` + `session.py` |
| `scripts/` | Isaac Sim entry points, `run_demo.sh`, `run_console.sh`, `sim_ctl.sh` |
| `configs/` | tuning YAML, `scenarios/` presets |
| `simtest/` | scored-test layer: `configs/worlds/` (props + scripted movers + graspable packages), `configs/tests/` (goals + metrics), probe, versioned metrics — `docs/testing.md`. `simtest/magnet.py` is the magnet's capture rule, shared by Isaac, the pick controller and the tests |
| `hardware/` | the real magnet end effector's CAD (`magnet_effector/`, CadQuery in its own `hardware/.venv`, never the sim/ROS/lerobot envs); `params.py` is the source of truth for the TCP offset `simtest/magnet.py` uses. `magnet_pcb/`: the ESP32 + IRLZ44N driver board, generated from `design.py` by `build.sh` (KiCad flatpak + Freerouting), not hand-drawn — `docs/magnet.md` |
| pick and place | `nodes/{package_detector,package_vision,box_geometry,magnet_pick,pick_planner,arm_kin}.py`: camera → plate pose → dock → IK, numpy only (no torch in the stack). The `pick_*` tests, `--perception oracle`, the envelope numbers and what is not yet verified live: `docs/manipulation.md` |
| movers | `nodes/mover_predict.py` (a moving track's few weighted futures) and `nodes/speed_plan.py` (go / slow / yield / clear / brake along Nav2's path), numpy only, shared by `nodes/speed_planner.py` (the live gate between the controller and velocity_smoother, off unless `speed_plan`; not yet run live, 2026-12-25) and fleetsim's `nav.local: speed_plan`. Tuning `configs/speed_planner.yaml`; tests `crossing_sweep` and the `*_plan` variants (`docs/testing.md`) |
| `maps/` | saved map library — named, committed snapshots of explored maps |
| `splat/` | optional Gaussian-splat reconstruction of saved maps; runs on the WORKSTATION in its own env (conda `splat`, or a uv venv where there is no conda; `scripts/install_splat.sh`), never on the Jetson; no ROS needed (`splat/rtabmap_db.py`). Built with `scripts/splat.sh`; the operator view draws one only as the Reconstruction's optional Splat look (2026-12-12, `docs/real-robot.md`). The same worker builds the clean voxel model + flat surfaces behind 3D cloud → Reconstruction (`splat/dropmodel.py`, a `kind: "drop"` job, no GPU; called Drop point before) |
| `commsim/` | fleet comms simulation (mesh, Zenoh, task auction), system python3 only; `core/protocol.py` is the allocator `nodes/fleet_tasks.py` runs, `viz/demo.py` the model behind the operator's Comms overlay (`docs/commsim.md`) |
| `fleetsim/` | headless many-robot sim, system python3 only: each robot plans on its OWN map, shares map patches and runs the real `FleetTasks` auction over an ideal or radio network; scored by simtest's metrics; replayed in the operator view's Tests tab (`fleetsim/replay.py`, `webui/operator_replay.js`) (`docs/fleetsim.md`) |
| `docs/` | the project docs, one page per topic; `README.md` indexes them |

No custom `.msg`/`.srv`: inter-node protocol is `std_msgs/String` carrying JSON.
Node tuning is plain YAML loaded by the node itself, not ROS params. Nodes take
`--robot-id` and prefix topics by f-string, not `PushRosNamespace`.

### One GUI: the operator view

`webui/operator.html` (served by `webui/serve.py`) is the ONLY user-facing GUI.
New UI is a view, panel or popover inside it, built on its CSS tokens, its
light/dark theme and `webui/tests/operator_test.mjs`. Never a new standalone HTML
page, a second HTTP server, or another port. A backend feature exposes `/api/...`
routes on serve.py or ROS topics over rosbridge, and the operator view renders
it. The fleet hub (`serve.py --hub` on nucbox, `scripts/hub.sh`, `webui/hub.py`) serves the same
page for every real robot at http://nucbox.tail0d28f9.ts.net:8081/: one rosbridge per robot,
routed by topic prefix in `operator.js` (`docs/real-robot.md`, "The fleet hub"). The old
per-robot dashboard (`index.html` + `app.js`) was deleted 2026-10-23;
don't bring a second page back. A tool that shipped its own page gets folded into the operator view, not kept
beside it: commsim's live demo became the Comms overlay (2026-10-23).

## Invariants that cost the most time when violated

- **Never `source /opt/ros/...` in a shell that will launch the sim.** Isaac's
  venv and system ROS 2 must stay separate; `run_demo.sh` and
  `activate_isaac.sh` both exit 1 if `AMENT_PREFIX_PATH` is set. Source ROS
  inside a dedicated `bash -c` subshell instead.
- **conda's `python3` leads PATH even in a "clean" shell.** Anything with a
  `#!/usr/bin/env python3` shebang that needs rclpy (rosbridge, `ros2`) breaks
  with `ModuleNotFoundError: rclpy._rclpy_pybind11`. Prepend
  `/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin` in that subshell.
- **`run_demo.sh` exiting 0 means it launched, not that the run ended.** It
  `setsid`s Isaac and the bringup and returns. Liveness is
  `pgrep -f spawn_warehouse.py`, never that pid.
- **Every `/snapshot` request needs `qos_profile=sensor_data`**, including
  ad-hoc `curl`. A RELIABLE image subscriber kills Isaac's image writers at
  around sim-t=100–140 s.
- **Measure robot speed in sim time, not wall clock** — and don't trust one
  real-time factor. It depends almost entirely on how many camera render
  products are in the scene: ~0.47× for a 2-robot run, ~0.33× once a chase cam
  is added, ~0.25× with the full ROS stack alongside. `scripts/bench_sim.sh`
  measures it, and its header carries the table. Rendering is ~85% of the cost,
  and what helps depends on which wall the machine hits: CPU-bound (16-core
  desktop) — only fewer render products help, rendering less often doesn't;
  GPU-bound (RTX 4070 laptop) — `render_every=2` + `lite_render=true` took a
  full `explore_fleet` 0.38× → 0.81×. Both are scenario overrides and launch
  form Advanced settings; measure before assuming which machine you're on.
- **A ROS timer follows `use_sim_time`.** `create_timer` runs off the node
  clock, so enabling sim time silently stretches every control period by the
  real-time factor — a 2 s explorer tick became 11 s of wall clock and looked
  like a hang. Deadlines that stand for distance belong on sim time; the tick
  rate that keeps a node responsive does not (pass an explicit `STEADY_TIME`
  clock, as `nodes/explorer.py` does).
- **A saved map is loaded by COPY, never in place.** RTAB-Map opens its sqlite
  file read-write even under `--localize` (`Mem/IncrementalMemory=false` stops
  it *learning*, not *writing*), so `run_demo.sh` copies any `--map` path under
  `maps/` to `~/.ros/sortbots_<robot_id>.db` first. Don't "simplify" that away —
  without it every demo dirties a tracked git-lfs object. Saving is the mirror
  problem: the grid needs the stack UP, a safe DB copy needs it DOWN, which is
  why `scripts/maps.sh save` is idempotent and can legitimately exit 5
  ("pending"). Use `scripts/sim_ctl.sh stop --save-map NAME` for both halves.
- **Nav2 costmap `map_topic` must be absolute.** A relative one resolves into
  the costmap sub-namespace and silently gets no map.
- **In params YAML under a namespace, use `/**/<node_name>:`** — a bare
  top-level node-name key silently no-ops.

## Testing

Prefer offline: no GPU, no display, no ROS.

**After a change, run only the tests that cover it.** The full pytest suite is
~2000 tests and minutes of wall clock (6-10 min in CI); CI runs all of it on
every PR, so running it locally too buys nothing. `scripts/test_changed.py`
picks the test files that mention what you changed (vs `origin/main`, plus
uncommitted files) and runs those:

```bash
scripts/test_changed.py                 # the tests for what this branch changed
scripts/test_changed.py nodes/explorer.py --list   # which tests cover a file
/usr/bin/python3 -m pytest tests/explorer_test.py -k stop   # one file / one test
make test                               # the whole suite, only when asked or a shared helper changed
```

Other offline checks, seconds each:

```bash
python3 webui/session.py --list       # scenario validation
scripts/simtest.py validate           # scored test cases (configs/tests/) resolve
python3 -m fleetsim run delivery_smoke  # headless fleet sim (docs/fleetsim.md)
node webui/tests/operator_test.mjs    # operator view, fake ROSLIB — the user runs this one
```

Scored live tests — a world of props and scripted movers
(`configs/worlds/`), a scenario, goals and pass criteria — run with
`scripts/simtest.py run NAME`; metrics are versioned and re-scorable from
recorded events without a sim. See `docs/testing.md`.

`tests/*_test.py` needs the SYSTEM python3 (`/usr/bin/python3 -m pytest`), not
conda's — conda's base env doesn't have pytest, and this is the same
PATH-ordering gotcha as the rclpy one above, just for a different package.

### CI is yours to fix

`main` requires the `offline` check (`make ci`) to pass before a PR merges.
A red check on your PR is your job, even when the failing test looks
unrelated to your change: until it's fixed, nobody's PR can merge.

```bash
scripts/ci_failures.sh        # latest run on this branch: failing test ids + first traceback + rerun line
scripts/ci_failures.sh 86     # latest run of PR #86
```

(`gh run view --log-failed` shows only the step list for this repo, not the
test names; use the script.) Rerun the failing ids locally, fix, push, and check
again: a PR isn't done until its check is green. If the same test also fails on
`main`, main is broken: fix it in its own PR first and say so, rather than
calling it unrelated. A test that fails only sometimes is a bug in the test
(wall-clock ids, ordering, timing), so fix it rather than rerunning until it passes.

Never point a browser at a live sim to test the dashboard — record a bag, build
a fixture, replay it offline.

## Multi-user workflow (Jetson shared machine)

This Jetson is shared by multiple team members (andre, gilbert, liam, natalie,
silas). All users access the same `/home/andre/SortBots` directory via symlink.

- **Never work directly on `main`.** Always create a branch:
  `git checkout -b <username>/<feature-name>`
- **Commit often** — uncommitted changes are invisible to git and can be
  overwritten by another user.
- **Pull before branching** — `git pull && git checkout -b <your-branch>`
- **Don't leave uncommitted changes** in shared files. Stash or commit before
  walking away.

### Per-user ROS 2 build directories

The `ros2_ws` workspace at `/home/andre/ros2_ws` uses per-user build artifacts
so builds don't collide. Source `/etc/profile.d/sortbots-env.sh` or start a new
shell — it sets `COLCON_BUILD_BASE`, `COLCON_INSTALL_BASE`, and `COLCON_LOG_BASE`
to `build_$USER`, `install_$USER`, and `log_$USER` respectively.

When building or sourcing the workspace:

```bash
cd ~/ros2_ws
colcon build                    # uses build_$USER/ and install_$USER/ automatically
source install_$USER/setup.bash # source YOUR install space
```

When running `colcon build` on behalf of a user, always verify that
`COLCON_BUILD_BASE` is set (or pass `--build-base build_$USER --install-base
install_$USER` explicitly). Never use the bare `build/` or `install/` dirs.

## Conventions

- Commit messages: short, terse, lowercase, no body. No Co-Authored-By trailer,
  no "Generated with Claude Code".
- **Never attribute Claude anywhere**: commits, PR titles/descriptions, code
  comments, docs. `.claude/settings.json` sets `attribution` off so the tool's
  defaults agree; don't add it back by hand either.
- Comments in this repo carry *rationale* — most non-obvious lines explain the
  failure mode they prevent, often with the date it was diagnosed live. Match
  that when editing; don't strip it.
