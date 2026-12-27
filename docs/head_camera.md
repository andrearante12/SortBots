# Calibration: arm, head and head camera

Picking a package means turning "the D435 on the head sees marker 10 here" into "drive the
magnet there". That needs four things right, calibrated in this order:

| Stage | What it sets | Tool | Result file (under `~/.cache/huggingface/lerobot/calibration/robots/`) |
|---|---|---|---|
| 1. Arm servos | each joint's encoder range and its 0 deg | `lerobot-calibrate` | `so_follower/sortbots_arm.json` |
| 2. Head servos | ids 7/8, pan/tilt range and 0 deg | `arm.sh head setup/calibrate` | `sortbots_head/sortbots_head.json` |
| 3. Camera + arm offsets | where the camera is for any pan/tilt; the arm's joint-zero offsets | `arm.sh head handeye capture` then `solve` | `sortbots_head/sortbots_head_camera.json`, `so_follower/sortbots_arm_kin_offsets.json` |
| 4. Verify | nothing; reads the result | `arm.sh head handeye check` | |

Everything runs in the `lerobot` conda env, on whichever machine the robot is plugged into
(the laptop, or the Jetson: see `docs/real-robot.md`), in a shell **without ROS sourced**. One
process owns the servo port at a time: quit `arm.sh pad` before any of this, and vice versa.

**You don't have to redo any of this on a new machine.** The current calibration (every file
in the table, plus the taught rest, place and flat poses and the touch samples) is committed in
`configs/calibration/robots/`. The tools still read it from `~/.cache/...`, so put it there:

```bash
scripts/calibration.sh status    # repo vs this machine: same / differs / missing
scripts/calibration.sh install   # repo -> ~/.cache/...; a differing file is backed up first
scripts/calibration.sh save      # after recalibrating anything: ~/.cache/... -> repo, then commit
```

The files describe the hardware (servo zeros, the camera's fit to the arm, the taught poses),
not the computer. Recalibrate a servo or move the camera and they change: `save` and commit,
or the next machine drives the robot on stale numbers.

**Redo stage 3 after redoing stage 1 or 2**: recalibrating a servo moves its zero, and the
camera fit and the joint offsets are relative to those zeros.

## The frames

- **`base_link`** (the arm's URDF frame) is what every answer is in: x forward along the arm's
  reach at pan 0, y left, z up, origin on the arm's mounting surface, 38.8 mm behind the
  shoulder_pan axis. "Height" in this doc means z in `base_link`, not above the table: our arm's
  base sits slightly above the table.
- **The camera's optical frame** (x right, y down, z out of the lens). The head's two servos move
  it; `scripts/head_cam.py` models `base_link <- camera` as a function of pan and tilt.
- **The magnet face** is 38.1 mm out from the wrist-roll flange along the roll axis
  (`head_cam.MAGNET_FACE_M`, from the CAD in `hardware/magnet_effector/params.py`).
- **The package target**: the magnet circle's centre is 35.68 mm left of and 47.93 mm below the
  midpoint of marker 10's top black edge, in the marker's own axes as printed
  (`head_cam.TARGET_FROM_TOP_EDGE_M`); other boxes are in `configs/packages.yaml` (below).
  Markers are `DICT_4X4_50`, 20 mm black square.

## Stage 1: arm servos

```bash
~/miniconda3/envs/lerobot/bin/lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=sortbots_arm
```

- At the first prompt **type `c`, ENTER**. A bare ENTER writes the old file onto the servos
  instead of calibrating.
- Hold the arm in the middle of its range, ENTER, then sweep shoulder_pan, shoulder_lift,
  elbow_flex and wrist_flex through their full ranges, ENTER. wrist_roll is a full-turn joint
  and isn't swept.
- The head can stay chained on the bus: this only touches ids 1-5.

lerobot puts each joint's 0 deg at **the middle of the range you swept**, and the arm model
(`scripts/so101_kin.py`, the URDF) has its own zero pose: upper arm nearly vertical, forearm
horizontal forward, wrist in line. Those disagree on joints whose sweep the table or base cuts
short. On our arm the magnet held flat on the table read z = -11 cm. Stage 3 measures that
disagreement as joint offsets; nothing in stage 1 fixes it.

## Stage 2: head servos

Covered in `docs/arm.md` ("Pan/tilt head"). In short: each new servo **alone** on the board,
`arm.sh head setup pan` (id 7) and `setup tilt` (id 8); chain everything back; `arm.sh head
scan` must list ids 1-5, 7, 8 at ~12 V; `arm.sh head calibrate` with the head looking straight
ahead and level, then sweep both.

## Stage 3: camera and arm offsets (touch calibration)

### How it works

Each **sample** is one known point seen two ways:

1. **LOOK**: the camera reads marker 10 on the package, takes the package's top-face plane from
   depth, and works out the circle centre in camera coordinates (median of 10 frames, refused if
   it jitters more than 4 mm). It also records the head's **measured** pan and tilt.
2. **TOUCH**: you put the magnet face flat on that circle centre; the arm's five joint angles
   say where the arm model thinks the magnet face is.

`solve` then finds the camera model and the arm's joint offsets that make the two agree over
all samples. A marker taped on the magnet would avoid the touch, but it gets in the way of the
magnet, so the package's own marker is used instead (`--touch`). The old magnet-marker mode
still exists without `--touch`.

### Before you start

- 12 V on, servo board on USB (`/dev/ttyACM0`), D435 on a **USB 3** port, the Flydigi pad
  plugged in. Short of ports: unplug the magnet's ESP32, calibration doesn't use it.
- The pad needs `sudo chmod 666 /dev/bus/usb/BUS/DEV` after every plug; capture prints the
  exact path if it is missing.
- One package with marker 10 on its top face, and a book or box to raise it on.

### Capture

```bash
scripts/arm.sh head handeye capture --touch --pad            # resumes the saved samples
scripts/arm.sh head handeye capture --touch --pad --fresh    # starts over
```

Open the guide **in your own browser**, not the Claude app's built-in pane (a live page there
was the likely trigger of an app crash, 2026-11-11):

```bash
xdg-open /tmp/handeye_preview/handeye_view.html
```

(If that browser won't live-reload `file://`, serve the folder:
`python3 -m http.server 8765 --bind 127.0.0.1 --directory /tmp/handeye_preview` and open
`http://127.0.0.1:8765/handeye_view.html`.) The page shows the camera with detected markers, the
step you're on, what to do, live ticks, "Ready: press B", and progress per head angle.

**Controls.** Pad: hold **RT** + sticks to drive the hand (half speed by default; d-pad changes
speed, hold **L3** for slow), **Y/A** wrist up/down, hold **RB** + right stick for the head,
**B** = LOOK or TOUCH, **BACK** = cancel a LOOK or drop the last sample, **START** = save and
quit (support the arm first: quitting turns torque off). Keyboard, in the capture terminal:
**`f`** frees the arm so you can **move it by hand** and holds it again, space = B, `u` = BACK,
`x` = START.

**One sample:**

1. Put the package somewhere the arm can reach, on the table (or raised, when asked). Move the
   arm clear of it so the camera sees marker 10. Press **B** (LOOK).
2. **Don't move the package or the head.** Get the magnet **face flat on the circle centre**,
   touching lightly. Easiest by hand: `f`, guide it, `f` to hold. Press **B** (TOUCH).
3. Lift off, move the package somewhere new.

**The plan** (the page tracks it): 6 samples at a HOME head angle (wherever the first sample is
taken: aim the head so the arm's reach fills the image), then 4 each at pan +20, pan -20,
tilt +10 and tilt -10 from home. **22 in total.** The page sends the head to each angle (RB +
right stick until both ticks are green).

**What makes a good set:**

- **Spread**: near the arm, at full reach, left and right of it, all over the image.
- **Heights**: from the fourth sample, every third package goes **up on a book or box**. All on
  one surface leaves height loosely determined (our first full set: all 22 at one height).
- **Flat touches**: tilt shifts the face centre off the circle. Our first set had the tool
  10-22 deg off vertical and fitted no better than ~11 mm.
- **Package still between LOOK and TOUCH**: a moved package is a bad sample (two of ours were
  39 mm and 115 mm off).

**The green box / reach map.** For the first three home samples there is no box: make them a
triangle on the table. With arm offsets already measured (a previous good `solve`), capture
then fits a rough camera pose and shades the spots the magnet can touch straight down; each box
is the reachable spot farthest from your earlier samples. Without offsets the map is off (an arm
model 10 cm wrong boxed unreachable spots) and the page guides by text. A box out of reach:
put the package at the nearest reachable spot instead; stages finish on sample count, not boxes.

**What capture handles for you:**

- A D435 that starts but sends no frames, or whose colour stream stalls mid-run (the preview
  froze and a LOOK read a stale frame): it resets the camera (~6 s) and carries on.
- Samples are saved after every TOUCH, to `sortbots_head/handeye_samples.json`; quit and resume
  any time. `--fresh` starts over (copy the file first if you want the old set).

### Solve

```bash
scripts/arm.sh head handeye solve
scripts/arm.sh head handeye solve --drop 3 1           # leave samples out by number
scripts/arm.sh head handeye solve --touch-z 0.046      # touched surface's height in base_link, m
```

It fits **18 numbers**: the camera model (pan frame 6, tilt axis offset and roll 2, camera on
the tilt frame 6, magnet length 1, held at 38.1 mm for touch-only sets) and, with 15+ samples,
**joint offsets for shoulder_lift, elbow_flex and wrist_flex**. It prints:

- every sample's error, flagging outliers (more than 3x the median, or over 8 mm),
- the RMS and worst error,
- where the lens is, next to the rig's measurements (lens 457 mm up, mast 127 mm from the arm),
  as a sanity check,
- the joint offsets.

It **always** saves the camera model (`sortbots_head_camera.json`). It saves the **joint
offsets only if the RMS is 8 mm or less** (or with `--save-offsets`), backing up the previous
file, because `SO101Kin` applies them everywhere: teleop, IK, `check`, picking. A 28.6 mm fit
once rewrote them; that's why the gate exists.

**Reading the result:** RMS of a few mm with no flagged samples is good. One or two flagged
samples: drop them and re-solve. RMS over 1 cm everywhere: the touches are noisy (tilted face,
package moved) or the set lacks spread or heights; re-capture rather than force it.

`--touch-z`: the touched surface's height in `base_link`. Measure the package top above the
table (camera depth gave 50.6 mm for ours) and subtract how far the arm's mounting surface sits
above the table. It helps only when all touches share one surface; raised samples help more.

### Why these choices

- **Joint offsets come from the camera, not a table touch.** Lift +d, elbow -2d, wrist +d keeps
  the magnet face flat and at the same height, so touching a flat table can't separate those.
  The camera sees the change in reach. A pan offset is a rigid turn of the whole arm, which the
  camera pose absorbs; roll doesn't move the face.
- **The magnet length can't be fitted from touches.** With the tool always pointing down, its
  length trades exactly with the camera's height. Picks approach the same way with the same
  length, so the error cancels there.
- **The face's tilt comes from depth, not the marker.** A 20 mm marker's own orientation is
  degrees off; the target is 52 mm from it, so that would be millimetres. Its in-plane rotation
  is reliable and is used. The plane is fitted between the marker and the circle, because the
  marker sits near a corner of the face.
- **Synthetic checks** (`tests/head_cam_test.py`): 22 touches with 1.5 mm noise fit at about
  2 mm RMS; offsets of 20 / -15 / 10 deg come back within half a degree.

## Stage 3b: the off-axis effector

The end effector of 2026-12-08 (`Updated_Arm_end.3mf`: horn disc, riser, a plate 25-30 mm
out) bolts the magnet on 66 mm off the wrist roll axis, face out. The kinematics used to put
the magnet face straight down the roll axis, where wrist roll moved nothing and so stayed
locked. Now the face is `(r cos a, r sin a, -length)` in the flange frame, so roll swings it
round, and the pad has roll buttons (`roll ⟲`/`roll ⟳`, keys `,` `.`). The angle `a`
depends on which of the horn's 4 holes the part went on, so it's measured, not assumed:

1. Operator view, the robot's Manip pad, `⋯` > Calibration samples: **Look** with the arm
   clear of a package marker, then put the magnet flat on its circle and **Touch**. Take
   3-6, a few at different wrist rolls.
2. On the robot (host lerobot env):

```bash
scripts/arm.sh head handeye tool --since 2026-12-08            # samples from then on only
scripts/arm.sh head handeye tool --since 2026-12-08T14:30 --drop 2
scripts/calibration.sh save                                    # then commit configs/calibration
```

It holds the head camera model and the CAD radius (66 mm; `--fit-radius` fits it too), fits
the angle and the face's length down the axis, and writes `so_follower/sortbots_tool.json`
plus the camera model's magnet length (which is what the pick reads). Restart `arm_driver` /
the robot stack to load it. With no `sortbots_tool.json` the model is the old on-axis magnet,
66 mm off where the face really is. `--since` is required because the older samples in
`handeye_samples.json` were taken with the on-axis magnet. Tests: `tests/tool_offset_test.py`.

## Stage 4: check

```bash
scripts/arm.sh head handeye check
```

Torque off. For every visible package it prints the magnet target in `base_link` cm, `up` (the
face normal's z, about +1.00 for a top face) and `d`, the magnet face's distance from the
target. Put the magnet on the circle by hand: `d` should read under about 1 cm.

## Pick: place pose

You teach the place pose by hand. While the arm holds a package:

1. Drive the package to the drop spot.
2. Press **Save place here [P]**. The pose goes to `pick_place_pose.json`.

From then on, PICK carries every package to the place pose after the pick:

1. A joint move to a few cm above the place pose, keeping the magnet's tilt.
2. Straight down onto the place pose.
3. Magnet off.
4. Back to rest.

**Place [n]** does the same for a package you are already holding. The magnet's 30 s firmware cap
is renewed during moves, so a long carry doesn't drop the package.

## Pick: rest pose and taught magnet pitch

`handeye pick` starts by moving the arm to the **rest pose**. It goes back there after
each release, and the **Go to rest [h]** button sends it there too. To change the rest
pose, put the arm where you want it and press `H` (Shift+h) on the page. The file is
`pick_rest_pose.json`.

The model's idea of "straight down" is not the real one: a magnet held flat on a
package reads a few degrees off vertical in the model (-3.6 deg on 2026-11-13). In
that case a planned pick seats the magnet on one edge. To correct it:

1. Set the magnet flat on a package by hand (**Free arm**, then seat it).
2. Press `r` on the page. The pose goes to `pick_flat_poses.json`.
3. Repeat at a few reaches.

`pick` aims for -4.7 deg (`PICK_PITCH_DEG`), set from the angles the compliant wrist settled at; the startup line shows the recorded poses' mean for comparison. Use `--pitch-deg` to override it.

### Touch samples from the pick page

The pick page can collect touch samples itself, with the head at whatever angle it is held.
Calibrating a new view does not need the capture tool:

1. With the arm clear of the marker, press **LOOK [l]**.
2. Put the magnet flat on the circle centre. Either use **Free arm** and place it by hand, or
   drive it there.
3. Press **TOUCH [t]**.

Each sample is added to `handeye_samples.json` as soon as it is taken. **Cancel look [c]**
discards a look, and **Drop last sample [z]** removes the last sample taken in this session.
Then run `scripts/arm.sh head handeye solve` and restart `pick` to load the new model.

### Packages and several at once

The boxes the pick knows are in `configs/packages.yaml` (`scripts/box_registry.py`), by the ArUco
id of the marker on their top face: box 10 (white), box 4 (brown, measured 2026-11-28) and box 6
(placed like box 10's, 2026-11-29). Each is measured with a ruler on the top face: the midpoint of
the marker's top black edge is so many mm **right** of and **above** the magnet disc's centre, in
the marker's axes as printed (negative = left / below): box 10 is 35.68 right, 47.93 above; box 4
30.95 right, 44.04 above. `head_cam` turns that into `PACKAGE_TARGETS_M` (the disc from the
marker, metres) and the locator ids into `PACKAGE_LOCATORS`.

**Add a box from the operator view**: Robot view, Manip, the arm pad's ⋯ menu → **Boxes…**: marker
id (0-49), an optional label, mm right, mm above, and any locator ids. Edit and Delete (two clicks)
are in the same list. serve.py (`/api/packages`) validates it (ids 0-49, no id used twice by two
boxes or a box and a locator, within ±150 mm) and writes the file atomically. A running pick needs
no restart: the file is re-read, if it changed, at the start of every pick
(`head_cam.refresh_packages`, from `PickCore.__init__`). The page writes the repo's copy, so commit
it to keep a box, as with the calibration. A file that is missing or doesn't validate (a hand
edit) leaves the pick on the built-in boxes (`box_registry.DEFAULT_BOXES`), the page says so, and
it won't save over it until it is fixed by hand.

Pick looks for every package listed. If it sees more than one, it takes the one nearest the arm,
then the others one after another, each set down on the last at the place pose. With
`place_hover` the place comes in from above, lowers slowly with the arm soft, and lets go when
the arm meets something (a box already there) or at the hover height (nothing there). Boxes it
didn't see together are picked one PICK at a time. Unload takes the highest box it sees, the top
of a stack.

`place_spots_cm` splits the place into spots (cm from the place pose's magnet point): on the
robot the basket's right half (the place pose) and left half (+0.8, +15.5, where a box laid out by
hand sat). Each is felt for from above in order; one where the box lands on something is taken,
and the arm rises and tries the next. With every spot taken it stacks on the last.
With `place_look` the pick first turns the head into the basket, once the package is lifted and the
arm is out over the pick (clear of the basket): a half with any marker in it is tried last. Without
a look, halves this process filled are tried last; Unload forgets them. The touch decides.

A 2 cm top marker a metre off is ~10 px and reads in some frames, not others. Markers on a box's
other faces (`head_cam.PACKAGE_LOCATORS`: 0 on box 10's front, 7 on box 4's) read from much
further. Seeing only one of those, the pick drives up to that box as it would for its top face,
then reads the top marker up close (at most twice). With `approach_any_marker` (on for the robot),
any marker that is no package's is treated the same way: drive up, look for a package's top marker
there. A package's own markers that the pick isn't after (a box already in the body) are ignored.
Unload never drives.

### Side faces (boxes standing on end)

When the marker and circle are on a vertical side, `pick` comes in sideways. Lock reads the
face's direction from depth, so this needs no setting:

- **Top face:** within 35 deg of up. The pick works as before.
- **Side face:** within 35 deg of level, and facing the arm's base within 12 deg. The arm has
  5 joints, so the magnet can only lie flat on a face whose normal is in the arm's vertical
  plane. A side turned further away is refused with the angle shown.
- **Anything in between** is refused.

A side pick:

1. Lines up on the face's normal as far back as the arm reaches (20, 16, 12, 9 or 6 cm out),
   then pushes straight out along it. (From a fixed 6 cm, the joint move swung the forearm out
   past the box and knocked packages over, 2026-11-28.)
2. Stops 3 cm from the face.
3. Switches the magnet on 10 mm from the face.
4. Presses `--side-press-mm` (default 8 mm) with the wrist soft.
5. With `side_hold_check` (on for the robot): pulls 2 cm straight back and looks. If the box
   didn't come with it, the magnet didn't grab: it backs off, switches the magnet off and doesn't
   lift (lifting against an ungrabbed standing box tipped it over, 2026-11-28).
6. Lifts 8 cm straight up.

The face has to be about 20-25 cm from the pan axis (closer at greater height).

**Lining the base up (the operator view's Pick, `align_base` in `configs/arm_board.yaml`).**
A side face that is turned away, too near or too far no longer has to be fixed by hand. The
pick works out where the shoulder_pan axis has to be: on the face's normal, at the middle of
the distances where the arm reaches that height flat (about 18-34 cm at 20 cm up). With the
arm at rest, it strafes the base there (`LINING UP` on the page), then looks and locks again.
The wheels have no feedback, so it repeats up to 3 times, until the face is within 5 deg of
square and the plan solves. It refuses a move over 60 cm (`align_max_move_m`) and any move
that backs the base up more than `align_max_back_m` (10 cm by default; 60 on the robot, until a
rear ultrasonic sensor watches behind it). With
`align_base` off (and in `handeye pick`), a turned face is refused with the way to turn the box.

With `align_turn` (on for the robot), the base first turns in place so the face ends up in front
of the arm (`align_face_pan_deg`, default straight ahead), then strafes to 3/4 of the way up the
reach band, which keeps the base further off the table. It refuses a turn over 120 deg. The turn
is about base_link's origin, and `arm_xy_m` is where the arm sits on the base (from the camera
mount and the head model, not measured), so the first move can come up a few cm short. The next
look corrects that. Without the turn, the box stayed beside the robot and the arm swung about 90
deg round with it on the way to the place pose.

A face read as pointing more than 80 deg away from the camera is refused as a misread (the
camera can't see a marker on a face turned away from it), and nothing moves. On 2026-11-28 a
misread like that, with the limits taken off, backed the robot's neck into a table.

A side pick is carried differently from a top one: after the 8 cm lift it pulls the box straight
back toward the robot by 8 cm, then makes every joint move that carries it at half speed
(`SIDE_RETRACT_M`, `SIDE_CARRY_DPS`). The side magnet pitch is `side_pitch_deg` in
`configs/arm_board.yaml` (-18, jogged flush on 2026-11-28) until side flat poses are taught.

Side-face flat poses (`r` with the magnet held flat on a side) are stored with `"face":
"side"`. Their mean is the side pitch until `--side-pitch-deg` is given. Side-face touch
samples are taken with the same LOOK/TOUCH buttons. They also let `solve` fit the magnet
length, which magnet-down touches alone cannot separate from the camera height.

### Setting it down on a table (Unload, Drop)

There are no markers at a drop station. Unload (and a Drop task, below) looks at the table with
the head camera first, with the arm at rest and the package still in the body, and chooses a
free spot on it (`scripts/surface_spot.py`, numpy only):

1. The depth frame (median of 3) goes into the arm's frame through the head model. Points more
   than 60 cm from where it looked are dropped, as are the floor and the robot's own body.
2. The height most points agree on, then a RANSAC plane through the points near it. A plane more
   than 10 deg off level is refused.
3. The largest connected patch of plane cells (2 cm) is the table. Cells with points more than
   1.5 cm above the plane are taken.
4. Free cells are at least `radius_m` + 2 cm from anything on the table, and `radius_m` + 3 cm
   from the edge or from anything the camera didn't see as plane (the shadow behind a box).
   `radius_m` (8 cm) is the held package's footprint round the magnet point.
5. Of the free cells, those in the arm's flat-down band at that height are tried, nearest the
   wanted point first (default: the middle of them). A spot counts only if the magnet reaches
   straight down to the shortest package's height there.

No box heights are known, so the touch-down is by contact. The magnet comes in over the
tallest package (`place_max_pkg_m`, 12 cm, + 4 cm) and lowers at 2 cm/s with the press joints
soft. It lets go when the arm lags its goal by 6 mm (the box sat down), the same test
`place_hover` uses, or at the shortest package's height (`place_min_pkg_m`, 3 cm) above the
plane. The STS3215 load and position-error readings were not measured for this: the lag test is
the one already used live.

It refuses, with the package left in the body, when the plane isn't level, nothing is free, or
the free part is out of reach (too low, a chair seat, or too far). With no table seen at all,
Unload falls back to the taught table pose; a Drop never does. `unload_target: table_q` brings
back the old taught pose.

`place_marker_up` (M2) turns the wrist roll at the place so the box's top marker ends up with
its top edge `away` from the arm (it reads upright from the robot, or the aisle it stands in),
`toward` it, or at a heading in degrees. The marker's direction is read at the lock and carried
in the flange's frame. It is off on the robot until tried there.

A Drop gives the survey a surface class (`table`): the segmenter's mask of it picks the plane
(`/robot_0/surface_query`, answered by `nodes/dynamic_segment.py` on
`/robot_0/surface_query/result`, the mask on `/robot_0/camera/surface_seg`), but only the mask's points on the plane count, because the masks include the legs and
bleed at the edges. With no mask (the segmenter off, or nothing detected), it uses the depth
alone and says so. From depth alone, a table packed solid with boxes of one height reads as a
table at the boxes' tops: the mask is the fix for that.

With the 38.1 mm magnet the arm reaches a table 14 cm under its base only down to ~7 cm
over it (offline model, 2026-11-29): a box shorter than that falls the difference, and the
status says so.

## Diagnostics

| Command | Use |
|---|---|
| `scripts/arm.sh fk` | torque off, move the arm by hand, live magnet face and tip position from the arm model. Rest the magnet flat on the table: `z` should read the table's height. |
| `scripts/arm.sh head scan` | which servo ids answer, with voltage and temperature |
| `scripts/arm.sh head read` | torque off, live head angles |

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| capture or `arm.sh` traceback, all servo ids missing | 12 V off, or still coming up | power on, wait a few seconds, retry |
| `Frame didn't arrive within 5000` | D435 left mid-stream by a crash | capture now resets it once; else replug |
| preview stops changing | D435 colour stream stalled | capture resets it automatically (~6 s) |
| "no GUI in this OpenCV" | lerobot ships headless OpenCV | use the browser page; don't install opencv-python beside it |
| pad: permission denied | USB node is root-only after a plug | `sudo chmod 666 /dev/bus/usb/BUS/DEV` |
| TOUCH refused: "head moved X deg" | the head shifted over 1.5 deg since the LOOK | BACK, LOOK again |
| green box out of reach | no arm offsets yet, or a bad sample in the first three | place it at the nearest reachable spot |
| `solve` RMS over 1 cm | tilted touches, moved package, all at one height | drop flagged samples; re-capture flat, spread, some raised |
| hand-space teleop feels off after a `solve` | offsets saved from a doubtful fit | move `sortbots_arm_kin_offsets.json` aside (backups sit next to it) |

## Status (2026-11-11)

- Stages 1 and 2 done; the head is ids 7/8 on the arm's bus.
- Stage 3: a first full touch set (22 samples) fitted to 10.9 mm RMS after dropping two bad
  touches, with implausible offsets (wrist ~26-43 deg depending on `--touch-z`); everything was
  at one height and the touches were 10-22 deg off flat. **No joint offsets are in use** (that
  file is set aside as `sortbots_arm_kin_offsets.rejected-*.json`). The camera model from that
  fit is saved but not trustworthy.
- Next: re-capture with flat touches (hand-guided), spread, and every third package raised,
  then `solve`, then `check` on a package.
