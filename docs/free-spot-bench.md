# Free-spot place: bench test

Branch `andre/free-spot-place`, off main. Unload, and a package task's PLACING step, which
runs Unload, set the package down on a free spot of the table the head camera sees, not on
the taught table pose. How it works: `docs/head_camera.md`, "Setting it down on a table".
This page is the bench test before the PR to main. Delete it once that's done.

No nav and no new base motion: the base stays where it is, as Unload always has.

## Deploy (shared Jetson: ask first)

```bash
cd ~/SortBots && git status --short           # must be clean: the checkout is shared
scripts/jetson.sh update andre/free-spot-place
```

arm_driver reads `configs/arm_board.yaml` once, at start-up. Any change, to the config or the
code, needs the console restarted (`scripts/jetson.sh stop`, then `console`), which drops an
unsaved fresh map. Say so first.

Record every try, in the container (`scripts/jetson.sh shell`):

```bash
ros2 bag record -o /home/andre/SortBots/data/bags/free_spot_$(date +%m%d_%H%M) \
  /robot_0/pick_trace /robot_0/pick_status /robot_0/arm_state /robot_0/head_state /tf
```

## The test

Put a box in the basket, a table beside the robot on its right (where the taught table pose
is), and something already on the table. In the operator view's arm panel: **Unload**.

In the pick status line, expect, in order:

1. The head turns to the table: "table found -NN cm; free spot at [x y] cm". Nothing has been
   picked yet. A refusal here ("isn't level", "no free spot", "out of the arm's reach") leaves
   the box in the basket.
2. The usual Unload pick from the basket.
3. The arm goes via rest to over the spot, descends slowly, and lets go on contact. The log
   (`scripts/jetson.sh logs`) says `place: releasing N cm over the table at ... (sat on it | no
   contact felt ...)`.

Write down:

- **Spot:** where it chose vs where the box landed (cm), and the clearance to the clutter and
  the edge. Spots are in the arm's frame: x forward from the arm's base, y to the left.
- **Plane height** it reports vs a tape measure (the arm frame's z=0 is ~0.81 m off the floor).
- **Contact:** did it let go on contact or at the floor? If it presses the box or drops it 3+
  cm, look at the goal-vs-read lag in `pick_trace` at the release.
- **How low it gets:** the offline model with the 38.1 mm magnet reaches a table 14 cm under
  the arm's base only down to ~7 cm over it. A box shorter than that falls the difference, and
  the status says "the arm reaches down only to N cm over this table". Measure the table and
  the shortest box.
- **Refusals:** a table covered in boxes (no free spot), a chair seat (too low), nothing there
  (falls back to the taught table pose), Unload all with two boxes (the second goes beside the
  first).

## Tuning (`configs/arm_board.yaml`, `pick:`)

| Key | Default | What |
|---|---|---|
| `unload_target` | `free_spot` | `table_q`: the old taught pose, always |
| `surface.radius_m` | 0.08 | the package's footprint round the magnet point |
| `surface.clutter_m` / `edge_m` | 0.02 / 0.03 | clearance to boxes on the table / the edge |
| `surface.max_tilt_deg` | 10 | steeper is refused |
| `place_max_pkg_m` | 0.12 | the tallest box: the hover clears it |
| `place_min_pkg_m` | 0.03 | the shortest: the lowest the magnet goes |
| `surface_look_m` | null | where the head looks (arm frame); null: 8 cm under the table pose's magnet |
| `place_marker_up` | null | `away`: the box's marker turned to read from the robot (untested) |

Fixes go on the branch from a machine other than the shared checkout. Push, then
`jetson.sh update` again.
