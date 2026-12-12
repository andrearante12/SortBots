# Surface place: bring-up on the robot

The runbook for taking branch `andre/surface-place` from "passes offline" to "works on the
robot". It is written for whoever does that next, a person or an agent. What the feature is
and how it works: `docs/head_camera.md` ("Setting it down on a table") and `docs/real-robot.md`
("Drop tasks").

## What the branch adds

The branch is `subsystem/manipulation` plus these commits, in order:

| Milestone | What | Where |
|---|---|---|
| M1 | Unload sets the package down on a free spot of a table found in depth, contact-only; the taught table pose only if no table is seen | `scripts/surface_spot.py`, `PickCore.survey_surface` / `spot_path` / `do_place_spot`, `configs/arm_board.yaml` `unload_target` etc. |
| M2 | Wrist roll at the place turns the box's top marker (`place_marker_up`) | `PickCore.place_roll`; **off** in `arm_board.yaml` |
| M3 | `table` in the detector's vocabulary; `/<id>/surface_query` returns its mask; the plane fit uses only the mask's points | `nodes/dynamic_segment.py` `Pipeline.query`, `configs/dynamic_segment.yaml`, `pick_ros.SurfaceQuery` |
| M4 | Operator view **Drop** tool -> `dispatch_task {drop}` -> task_manager parks beside the pinned table (`/map`) -> `/<id>/arm_task` -> arm_driver turns the pin into the arm's frame (one TF lookup) and runs the place -> `pick_result {task_id, result, note}` | `webui/operator.*`, `serve.py` `/api/surface_classes`, `nodes/drop_approach.py`, `configs/drop_approach.yaml`, `nodes/task_manager.py`, `nodes/arm_driver.py` |

Not built: lining the base up at the table when the spot is out of reach (new base motion), and
named surfaces saved with the map (M5).

## Rules (from CLAUDE.md and the people using the robot)

- The Jetson is shared and `~/SortBots` is the shared, deployed checkout. **Don't edit or commit
  there.** It only ever moves by `scripts/jetson.sh update <branch>` (a fast-forward), and only
  after the user says so. Fixes go on the branch elsewhere, get pushed, and are pulled.
- **Ask the user before** pulling into the shared checkout, before any new base motion, and
  before restarting the stack. A restart drops an unsaved fresh map: say so first.
- Base motion of any kind: the user stands at the base's power switch. Keep the line-up limits
  as they are. Never back up blind.
- Keep one operator-view tab open (web_video_server deadlocks with four snapshot requests in
  flight, e.g. two tabs in Split view).
- Record a bag of every robot try (below). Commit messages: short, lowercase, no attribution.

## 0. Before the robot (any machine)

```bash
git fetch origin && git checkout andre/surface-place
git log --oneline origin/subsystem/manipulation..HEAD   # just this branch's commits
git merge-base --is-ancestor origin/subsystem/manipulation HEAD && echo "fast-forward OK"
```

If `subsystem/manipulation` moved on, rebase onto it first. Conflicts so far were always
"both sides added methods/commands at the same spot": keep both. Then rerun the offline tests
below. `unload()`'s signature is `unload(marker_id=None, look=None, want=None, cls=None)`.

Offline tests for what this branch touches (seconds to a few minutes, no ROS):

```bash
~/miniconda3/envs/lerobot/bin/python tests/pick_core_test.py      # plain script, ~2 min
PATH=$HOME/miniconda3/envs/lerobot/bin:$PATH node webui/tests/operator_test.mjs   # serve.py needs numpy
/usr/bin/python3 -m pytest tests/task_manager_test.py tests/drop_approach_test.py \
    tests/pick_ros_test.py tests/arm_driver_test.py tests/dynamic_segment_test.py
```

The pytest files need a machine with pytest (the laptop has none). On the Jetson, use a
scratch copy, never the shared checkout: `git clone ~/SortBots ~/scratch/sp && cd ~/scratch/sp
&& git checkout andre/surface-place`. At hand-off: pick_core 60/60, operator 628/628,
task_manager 34, arm_driver 29, pick_ros 12, dynamic_segment 19 (one ONNX test skipped: no
`onnx`), drop_approach 4.

Not covered offline: arm_driver's `run_node` ROS wiring (the `arm_task` handler, `lookup_once`,
the segmenter subscriptions) and dynamic_segment's ROS node. Those only got a compile and a
name check, so they are what step 2 really tests.

## 1. Deploy (after the user OKs it)

On the Jetson:

```bash
cd ~/SortBots && git status --short        # must be clean (shared machine)
scripts/jetson.sh update andre/surface-place   # or subsystem/manipulation once this is merged into it
```

The detector needs re-exporting for `table`. Until then everything works, except that the
segmenter finds no table and the place uses depth alone, saying so in the pick status:

```bash
scripts/dynamic_seg_models.sh export     # any machine with uv (CPU torch); copy models/yolo_world.onnx over
scripts/dynamic_seg_models.sh engines    # on the Jetson HOST: rebuild the TensorRT engines
scripts/jetson.sh seg stop && scripts/jetson.sh seg start
```

`dynamic_segment` warns once at start-up if the engine has fewer classes than the config
("['table'] not detected until ... export is re-run").

Restart the stack the operator view runs (say first that this drops an unsaved fresh map):

```bash
curl -s -X POST localhost:8081/api/session/stop
curl -s -X POST localhost:8081/api/session/start -H 'Content-Type: application/json' -d '{"scenario":"real_map_fresh"}'
```

Use `real_nav` on a saved map for step 3.

Record every try, in the container (`scripts/jetson.sh shell`), to the gitignored bag dir:

```bash
ros2 bag record -o /home/andre/SortBots/data/bags/surface_place_$(date +%m%d_%H%M) \
  /robot_0/pick_trace /robot_0/pick_status /robot_0/arm_state /robot_0/cmd_vel \
  /robot_0/head_state /robot_0/odom /tf /robot_0/arm_task /robot_0/pick_result \
  /robot_0/surface_query /robot_0/surface_query/result /robot_0/task_status
```

## 2. Bench test: Unload onto a free spot (no nav, no new base motion)

A package in the body, a table beside the robot on its right (where the taught table pose
is), some clutter on it. In the operator view: **Unload**.

Expect, in the pick status line, in this order:

1. The head turns to the table, then "table found -NN cm; free spot at [x y] cm". Nothing has
   been picked yet. A refusal here ("isn't level", "no free spot", "out of the arm's reach")
   leaves the box in the body.
2. The normal Unload pick from the body.
3. The arm via rest to over the spot, a slow descent, and the release on contact. The log line
   is `place: releasing N cm over the table at ... (sat on it | no contact felt ...)`.

Check and write down:

- **Spot vs reality:** where it chose vs where it put the box (cm), and how close to the clutter
  and the edge. The spot is in the arm's frame: x forward of the arm's base, y left.
- **The plane height** it reports vs a tape measure. The arm frame's z=0 is ~0.81 m off the floor.
- **Contact:** did it let go on contact, or at the floor (`place_min_pkg_m` 3 cm)? In
  `pick_trace`, the goal-vs-read lag at release. If contact isn't felt reliably (the box drops
  3+ cm, or it presses the box), look at the STS3215 `Present_Load` / position error during the
  descent in the bag. That was never measured. If neither is clean, set `place_min_pkg_m` to the
  shortest box and accept a small drop.
- **How low the arm gets:** with the 38.1 mm magnet (2026-11-29), the offline model reaches a
  table 14 cm under the arm's base only down to ~7 cm over it, so a box shorter than that falls
  the difference ("the arm reaches down only to N cm over this table" in the status). Measure
  the real table's height and the shortest box first. If that drop is too much, the robot
  needs a higher table, or a refusal threshold (not built: a `place_max_drop_m` would go in
  `survey_surface`).
- Refusals worth trying: everything covered (should say no free spot), a chair seat (should say
  too low), nothing there (should fall back to the taught table pose).

Tuning lives in `configs/arm_board.yaml` `pick:`: `surface.radius_m` (the package's footprint
round the magnet point, 8 cm), `clutter_m`, `edge_m`, `place_max_pkg_m`, `place_min_pkg_m`,
`surface_look_m` (where the head looks; default 8 cm under the taught table pose's magnet).

## 3. Drop task from a map pin (Nav2 drives: ask first)

Needs `real_nav` on a saved map with the table on it, the robot localized, and a package in
the body. In the operator view: Drop tool (toolbar or P), click the table, choose `table`,
Drop.

1. **Park:** task_status shows NAV_TO_DROPOFF, and task_manager logs `drop ...: parking at (x,
   y, yaw) beside the table edge at (x, y)`. Check the pose on the map before Nav2 gets far:
   it should stand with its **right** side to the table, its centre about 29 cm from the edge
   (`configs/drop_approach.yaml`: `bearing_deg -90`, `reach_m 0.14`, base radius 24 cm). Cancel
   from the Tasks pane if it looks wrong.
2. **Place:** PLACING. arm_driver logs `drop <id>: pin (x, y) in the map is [..] m in the arm's
   frame`. Compare that with where the pin is relative to the arm: an error here means the map
   -> camera_link -> arm composition (`pick_ros.arm_in_map`) or the localization is off.
3. **End:** `pick_result {"task_id", "result": "placed"}` -> DONE. Anything else -> FAILED with
   the arm's reason on task_status `failed.reason`.

Also try: cancelling a drop mid-place (it should stop only that run), a pin on a table with
its near side blocked (it should park on another side), and a pin on bare floor (it should fail
with "no obstacle edge").

## 4. M2 (optional, once 2 works)

Set `place_marker_up: away` in `configs/arm_board.yaml` and Unload again. The box's top marker
should end up with its top edge pointing away from the arm. The move to over the spot then
includes a wrist roll, so watch the box clear the mast.

## Hand back

Report spot accuracy, plane height, contact vs floor releases, and every refusal seen, with the
bag names. Changes go on the branch (on a machine other than the shared checkout), pushed,
then pulled with `jetson.sh update` once the user says so. When it works, the branch merges
into `subsystem/manipulation`; ask the user before opening the PR.
