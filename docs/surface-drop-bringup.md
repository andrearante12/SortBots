# Surface drop: bring-up on the robot

Branch `andre/surface-drop`, stacked on `andre/free-spot-place` (which is main plus the
free-spot Unload). Bench-test free-spot-place first (`docs/free-spot-bench.md`): this branch
only adds a way to choose the table and get the robot to it. How it works:
`docs/head_camera.md` ("Setting it down on a table") and `docs/real-robot.md` ("Drop tasks").
Delete this page once the branch is merged.

## What the branch adds

| Milestone | What | Where |
|---|---|---|
| M3 | `table` in the detector's vocabulary; `/<id>/surface_query` returns its mask; the plane fit uses only the mask's points | `nodes/dynamic_segment.py` `Pipeline.query`, `configs/dynamic_segment.yaml`, `pick_ros.SurfaceQuery`, `PickCore.survey_surface(cls=)` |
| M4 | Operator view **Drop** tool -> `dispatch_task {drop}` -> task_manager parks beside the pinned table (`/map`) -> `/<id>/arm_task` -> arm_driver turns the pin into the arm's frame (one TF lookup) and runs the place -> `pick_result {task_id, result, note}` | `webui/operator.*`, `serve.py` `/api/surface_classes`, `nodes/drop_approach.py`, `configs/drop_approach.yaml`, `nodes/task_manager.py`, `nodes/arm_driver.py` |

Beside main's package task: a drop is its own task kind on its own arm topic (`arm_task`, not
`pick_request`), answered in JSON by task id where a package task gets a bare word. Like a
package task, a drop that starts in manipulation mode asks for nav first, and a placed drop
leaves the robot in nav mode.

Not built: lining the base up at the table when the spot is out of reach (new base motion),
and named surfaces saved with the map (M5).

## Rules

- `~/SortBots` on the Jetson is the shared, deployed checkout. **Don't edit or commit there.**
  It moves only by `scripts/jetson.sh update <branch>`, after the user says so.
- **Ask the user before** pulling into the shared checkout, before Nav2 drives, before any new
  base motion, and before restarting the stack (a restart drops an unsaved fresh map).
- Record a bag of every robot try. Commit messages short, lowercase, no attribution.

## 0. Offline (any machine)

```bash
~/miniconda3/envs/lerobot/bin/python tests/pick_core_test.py
PATH=$HOME/miniconda3/envs/lerobot/bin:$PATH node webui/tests/operator_test.mjs   # serve.py needs numpy
/usr/bin/python3 -m pytest tests/task_manager_test.py tests/drop_approach_test.py \
    tests/pick_ros_test.py tests/arm_driver_test.py tests/dynamic_segment_test.py
```

The drop tests import numpy (`drop_approach`): run pytest in an env that has both. Not covered
offline: arm_driver's ROS wiring (the `arm_task` handler, `lookup_once`, the segmenter
subscriptions) and dynamic_segment's ROS node. Step 2 is their first real test.

## 1. Deploy (after the user OKs it)

```bash
cd ~/SortBots && git status --short           # must be clean
scripts/jetson.sh update andre/surface-drop
```

The detector needs re-exporting for `table`. Until then a drop still works on depth alone,
and the pick status says so:

```bash
scripts/dynamic_seg_models.sh export     # any machine with uv (CPU torch); copy models/yolo_world.onnx over
scripts/dynamic_seg_models.sh engines    # on the Jetson HOST
scripts/jetson.sh seg stop && scripts/jetson.sh seg start
```

`dynamic_segment` warns once at start-up if the engine has fewer classes than the config.
Restart the console (`scripts/jetson.sh stop`, then `console`) and start `real_nav` on a saved
map with the table on it.

Record, in the container (`scripts/jetson.sh shell`):

```bash
ros2 bag record -o /home/andre/SortBots/data/bags/surface_drop_$(date +%m%d_%H%M) \
  /robot_0/pick_trace /robot_0/pick_status /robot_0/arm_state /robot_0/cmd_vel \
  /robot_0/head_state /robot_0/odom /tf /robot_0/arm_task /robot_0/pick_result \
  /robot_0/surface_query /robot_0/surface_query/result /robot_0/task_status /robot_0/robot_mode
```

## 2. Drop task from a map pin (Nav2 drives: ask first)

The robot localized, a package in the basket. Operator view: Drop tool (toolbar or P), click
the table, choose `table`, Drop.

1. **Park:** NAV_TO_DROPOFF, and task_manager logs `drop ...: parking at (x, y, yaw) beside the
   table edge at (x, y)`. Check the pose on the map before Nav2 gets far: its **right** side to
   the table, its centre ~29 cm from the edge (`configs/drop_approach.yaml`: `bearing_deg -90`,
   `reach_m 0.14`, base radius 24 cm). Cancel from the Tasks pane if it looks wrong.
2. **Place:** PLACING. arm_driver logs `drop <id>: pin (x, y) in the map is [..] m in the arm's
   frame`. A wrong number here means the map -> camera_link -> arm composition
   (`pick_ros.arm_in_map`) or the localization is off. With no table mask the pick status says
   "the segmenter found no table (...): using the flattest surface near the spot instead".
3. **End:** `pick_result {"task_id", "result": "placed"}` -> DONE, robot back in nav mode.
   Anything else -> FAILED, the arm's reason in task_status `reason` (`brief`: "drop failed").

Also try: cancelling mid-place (stops only that run), a table with its near side blocked
(parks on another side), a pin on bare floor (fails, "no obstacle edge"), and a package task
right after a drop (no stale answer from the drop).

## Hand back

Park pose vs the table, the pin's arm-frame error, mask vs depth-only, contact vs floor
releases, every refusal, with the bag names. Fixes go on the branch elsewhere, pushed, then
`jetson.sh update`. Ask the user before opening the PR (after free-spot-place's).
