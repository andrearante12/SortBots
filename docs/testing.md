# Testing

## Offline (seconds; no GPU, ROS or display). This is what CI runs.

```bash
make ci                                   # pytest + scenario smoke, system python3
/usr/bin/python3 -m pytest tests/         # node logic (NOT conda's python: no pytest there)
node webui/tests/operator_test.mjs        # operator view
python3 webui/session.py --list           # scenario validation
scripts/simtest.py validate               # scored test cases resolve
/usr/bin/python3 -m pytest commsim/tests
```

## Scored live tests (`simtest/`)

There are three layers, kept separate on purpose:

| Layer | File | Answers |
|---|---|---|
| world | `configs/worlds/NAME.yaml` | what's on the floor: static props, scripted walkers (fixed paths, never react, not colliders), and packages the magnet can pick |
| scenario | `configs/scenarios/NAME.yaml` | how the stack runs |
| test case | `configs/tests/NAME.yaml` | goals/tasks, stop condition, metrics + pass criteria, repeats, variants |

```bash
scripts/simtest.py list | show NAME | metrics
scripts/simtest.py run crossing_yield [--variant forklift] [--repeats 3]
scripts/simtest.py assets                          # every usd asset the worlds name is on the asset root
scripts/simtest.py rescore data/simtests/<dir>     # re-score recorded events, no sim
scripts/simtest.py report DIR_A DIR_B
```

Test cases: the obstacle avoidance suite below, and the pick and place
tests in [Pick and place](manipulation.md#pick-and-place-sim). `pick_block` is the cheapest
harness check: no saved map, no Nav2, about two minutes. A test's `section:` is its heading on the
operator view's Tests tab. `parked: true` keeps a test off the tab, but `simtest.py` can
still run it. The operator test serves on port 8201. If another session's console is
already using that port, pass `--port N --cdp-port M`.

**What a row on the Tests tab shows:**

- `description:` is the overview: one plain sentence. Keep engineering detail in the
  file's comments.
- "Passes when" comes from the thresholds, through `simtest/plain.py`. Change a threshold
  and a sentence that no longer holds falls back to the raw check.
- The GIF is `webui/test_media/NAME.gif`. `scripts/simtest.py run NAME --clip` records the
  Sim view and writes it only if the run passes. Re-record it when the test changes, and
  commit it.

## Obstacle avoidance suite

`crossing_yield` (a person, or a forklift, across the route), `head_on_pass` (a person,
or a warehouse AMR, down the aisle), `step_out_stop` (a person steps out from behind
crates and stops: the braking case), `mixed_route` (real props, two people and a
forklift, two legs) and `peer_crossing` (two real Nav2 robots on crossing goals, plus
the person). All run on the saved map (`moving_obstacles_mapped`).

Three more for the dangerous cases (issue 12; written 2026-12-26, **none run live
yet**), each with a `nav2` and a `plan` (speed planner) variant:

| test | world | what happens | pass |
|---|---|---|---|
| `box_fall` | `box_fall` | a 0.5 m box falls off the rack and lands ~1.4 m ahead of the robot | no contact, slowing within 2 s, goal reached |
| `forklift_block` | `forklift_block` | a forklift drives in and parks across the aisle mouth for good, leaving 1.6 m on one side | no contact, 0.10 m margin, goal reached with a detour of at most 1.5x |
| `crowd_cross` | `crowd_floor` | four people, a worker and two AMRs on crossing beats over the direct line; an empty lane down the east edge | no contact, goal reached (a robot that freezes fails on the goal) |

The box is an actor with `path.drop_m`: it waits that high, falls under gravity from
`start_at_s` while its `once` path carries it sideways, and lies where the path ends.
Scripted, not physics, so it lands in the same place at the same time every run.
`tests/simtest_world_test.py` checks the geometry each world claims (the box lands on
the route, the forklift covers the direct line and leaves its gap, nobody in the crowd
enters the lane). What only a live run can settle: the box's timing against the robot
(`start_at_s`, see the world file), the forklift's gap against the real rack end, and
whether a falling primitive renders in depth as expected.

**Actors are real assets.** A world names an obstacle by `preset:` — `person`, `worker`,
`forklift`, `amr` (an iw_hub), `amr_tall` (a Nova Carter) — and `simtest/world.py`
PRESETS supplies the NVIDIA asset reference plus the floor footprint and height the
metrics score against (measured with `scripts/measure_assets.py`). Any key can be
overridden; `shape: usd` with `ref` + `footprint` or `radius` names an asset directly.
Assets are spawned with their physics stripped, so actors stay non-colliders; without the
asset server an item degrades to a primitive of the same footprint. `person` and
`worker` are Isaac's dressed construction workers (`male_adult_construction_01_new`,
`_05_new`) and really walk: one straight stride of Isaac's walk-clip library, retargeted
onto their rig at spawn (`scripts/walk_retarget.py`; `omni.anim.people` isn't in the pip
install), looped in place at the actor's speed while the world moves them.
`yaw_offset_deg` turns a model to face +x,
`origin_offset` puts its body centre on the pose, `z` its feet on the floor.

**Objective scores, not only pass/fail.** `reaction` (ground truth only) opens an
*encounter* when an actor is within 4 m, ahead, and on a constant-velocity collision
course, and scores time to halve speed, time to stop, braking distance, hardest
deceleration, minimum time-to-collision, yield time and closest gap. v2 adds the
robot's speed when the encounter opened (`mean_onset_speed_mps`,
`min_onset_speed_mps`). `goals` v2 adds the
detour ratio and mean speed; `clearance` v2 takes `peers: true` for robot-to-robot gaps.
`prediction` scores the Kalman tracker's `trk` stream: association and moving recall,
position/velocity RMSE, look-ahead error at each horizon (ADE/FDE) against the analytic
actor path — exact, since paths are analytic — with `cv_fde_m`, what constant-velocity
extrapolation of the TRUE state scores, as the floor. Judge the values that are the
point of a test and leave the rest reported: a clean head-on pass need not slow at all.

`prediction` v2 (2026-12-25) also scores the tracks' multi-mode futures (`modes`, see
[architecture](architecture.md)): `min_ade_m` / `min_fde_m` (the best mode, the usual
self-driving score), `top_fde_m` (the heaviest mode), `miss_rate` (frames whose best
mode ends more than `miss_m` from the truth) and `sigma_coverage` (how often the truth
is inside `sigma_k` sigmas of the best mode: calibration, near 0.95 at 2 sigma if the
uncertainty is honest). `safety` is new: **post-encroachment time** (`min_pet_s`: the
least time between the robot and a mover being on the same floor, and `pet_first`, who
was there first) and the drive's peak acceleration, braking and jerk. PET is what
separates a good yield from a near miss once nothing touched; the comfort numbers are
for comparing two runs of one test, not absolutes.

**The speed planner's tests (prepared 2026-12-25, none run live yet).** Each mover test
has a variant with `overrides.speed_plan: true`: `crossing_yield` `person_plan` /
`forklift_plan`, `head_on_pass` `person_plan`, `step_out_stop` `plan`. `crossing_sweep`
is the one to judge it by: `crossing_yield`'s drive against five walkers (the base
world, the beat shifted by a quarter, a half and three quarters, and 0.7 and 1.8 m/s:
`configs/worlds/person_crossing_{p25,p50,p75,slow,fast}.yaml`), each with Nav2 alone
(`*_nav2`) and with the planner (`*_plan`). One world is one meeting, and a planner
tuned on it can pass by luck.

```bash
scripts/simtest.py run crossing_yield --variant person_plan    # the first one to try
scripts/simtest.py run crossing_sweep                          # all 12, ~1 h at 0.25x
scripts/simtest.py run crossing_sweep --variant p50_plan
scripts/simtest.py report <nav2 run> <plan run>                # contacts, min_pet_s, time, jerk
```

In a first run check, in this order: `/robot_0/speed_plan` is publishing and the robot
drives at all (the remap is right); its `action` leaves `off` when the walker is in view
(tracks carry `modes`, the map→odom transform resolves); then the scores. By hand:
`scripts/sim_ctl.sh start moving_obstacles_mapped speed_plan=true` (the override is on
that scenario only; the launch form has no switch for it yet), or
`scripts/run_demo.sh ... --speed-plan`.

**Prediction into Nav2.** `nodes/obstacle_detector.py` publishes
`/<id>/predicted_obstacles`, each moving track's footprint swept 1.5 s along its
velocity, which the LOCAL costmap reads as `predicted_scan`. Flip `predict_cloud` in
`configs/obstacle_detector.yaml` and `scripts/simtest.py report A B` to compare runs with
and without it.

**Sharing tracks between robots.** `blind_corner_share` (world `blind_corner`) is the
beyond-line-of-sight case of issue #62. robot_1 parks on the apron where it can watch
the floor south of the racks; robot_0 drives out of its aisle past a crate wall that
hides that floor; a worker crosses robot_0's route just past the corner. It has two
variants, `share_off` and `share_on`, on the `share_tracks` override, and the worker's
timing is the same in both. Each variant passes on safety alone (no contact, a gap,
both goals). What sharing buys is read across the two rows of the report:

- `reaction_early` uses an onset far enough out (6 m, 8 s) that neither arm can have
  reacted yet, so `time_to_slow_s` is measured from the same moment in both.
- `reaction` keeps the stock onset. With sharing the robot may already be slow when
  the encounter opens (`min_onset_speed_mps`), or it may never open.
- `clearance` `min_m` is the closest the two ever got.

**Live result (2026-12-12, RTX 4070 laptop, 3 repeats per variant, all 6 passed).**

| | `share_off` | `share_on` |
|---|---|---|
| `clearance` `min_m` | 0.52–0.60 m | 1.01–1.39 m |
| `reaction_early` `time_to_slow_s` | 4.4–4.7 s | 2.6, 2.7 s (one run slowed but not to half speed) |
| `reaction_early` `max_brake_m` | 2.06–2.20 m | 1.19–2.10 m |
| robot_0 below 70% of cruise, after the worker starts | 4.5–4.7 s | 3.1–3.4 s |
| robot_0's own tracker calls the worker moving | 3.8–4.0 s | 3.6–3.8 s |

With sharing robot_0 brakes before its own camera has the worker as a mover. The stock
`reaction` opens no encounter in either arm: unbraked, the worker clears robot_0's line
about 1.2 m ahead, which a 0.3 m margin does not call a collision course
(`reaction_early` uses `conflict_margin_m: 1.0`). robot_1 loses the track when the
worker passes in front of the pallet wall (about 2.8 s after they start); the warning
would be longer without that. Two robot stacks at full camera resolution stall on this
machine (goals time out on `main` too), so the two-robot tests set `half_res_cams`.

**Floor markers in the Sim view.** While the Sim view is being watched or recorded,
`spawn_warehouse.py` draws orange dots along each moving track's predicted path (from
`/<id>/obstacle_tracks`) and a magenta disc at each track a robot was told about (from
`/<id>/shared_tracks`). They are visual only.

**Other live results the same day** (one run each, with `--preview`): `crossing_yield`
person PASS; `head_on_pass` person and amr PASS; `step_out_stop` no contact and braked
in 0.3 s, FAIL on `detection` recall 0.26 (floor 0.3); `crossing_yield` forklift FAIL (6
contacts), `mixed_route` FAIL (4 contacts) and `peer_crossing` FAIL (robots clear each
other by 1.35 m or more, 1–3 contacts with the person). Forklift and `mixed_route` fail
the same way on the commit before track sharing.

**After the contact fixes (2026-12-14).** Most of those contacts were a scripted mover
walking into a robot that had stopped, or into the side of one that could not see it.
Two changes:

- `gives_way: true` on a world's actor (`simtest/world.py`): it stops while a robot is in
  the strip of floor ahead of it. On for `warehouse_mixed`, `forklift_crossing` and
  `person_about` (the world `peer_crossing` now uses). A robot that drives into an
  actor's side or back, or into a waiting one, still counts.
- `yield_*` in `configs/obstacle_detector.yaml`: the detector caps Nav2's speed
  (`<ns>/speed_limit`) so the robot stops short of a crossing mover's lane instead of on
  its line.

Results, one run each unless noted: `crossing_yield` forklift PASS (min gap 0.22 m);
`peer_crossing` PASS (robots 1.58 m apart, no contact with the person); `mixed_route`
PASS 1 of 3 (the other two had 1 contact each; the one traced was the robot brushing
the waiting forklift's fork tips, which its depth camera does not see, before the
gives-way strip was widened; the one after it is not traced yet); `step_out_stop` PASS 2 of 2 with
`detection` `moving_only` (the dynamic cloud drops a person once they stand).

`crossing_yield` person, which keeps a fixed path, failed 4 of 4 that day (it passed
once on 2026-12-12 with a 0.15 m gap). A walker at 1.2 m/s on a collision course with a
robot at 0.47 m/s holds a bearing of about 69 degrees off the robot's heading, outside
the camera's 43.5 degrees a side, until roughly 1.5 s before contact, so the yield cap
never fires. That needs a scanning head, a wider sensor or a peer's shared track.

A clip can ride behind the robot: `clip_view: {chase: [back, up, ahead]}` in a test, or
`--set 'clip_view={chase: [2.6, 1.7, 3.0]}'` for one run.

**The gallery.** The Tests tab has a Gallery view: every test's clip side by side,
recorded ones first, and a placeholder for a test with none. Record a clip with
`scripts/simtest.py run NAME --clip` (kept only if the run passes) or `--preview`.

**First live results (2026-11-06, `crossing_yield` person, RTX 4070 laptop).** Prediction
off: 5 contacts, goal in 57 s, 7 encounters. On: 4 contacts, goal in 34.5 s, detour 1.04,
2 encounters. Both fail on contact. The person was tracked at 5.1 m and called moving at
4.2 m, 5 s before the robot braked onto their line (1.26 m of braking from 0.43 m/s), so
the next work is Nav2's response, not perception. The other tests have not run live yet.

**Other world keys:**

- `packages:`: up to 16 boxes, each with `size`, `pose` [x, y, yaw], `z` (the height of
  its bottom: 0 for the floor, or exactly a prop's top), `magnet_face` (`+x -x +y -y top`)
  and `color`. A package that floats or sits inside a prop is rejected at load. Packages
  are visual only, and the magnet snaps them.
- `marker: N` (0–9): an ArUco id (DICT_4X4_50) on a package's plate. A task on that
  package then needs no location.
- `style: table`: makes a box prop look like a table. It still collides as a solid box.
- `marks:`: painted target rectangles.
- `head: {pan, tilt}`: the head's starting angle.
- `view: {eye, target}`: aims the Sim view's camera.

In a world with packages, ground truth also carries `packages` (pose, `held_by`),
`magnet` (energized, held, tcp, nearest plate) and `head`.

How a run works:

1. A probe waits for the stack to be ready, then restarts the **world clock**, so
   walkers and goals share t=0.
2. Goals are sent on schedule.
3. Topics are recorded as events to `events.jsonl.gz`.
4. The run is scored when it stops.

Ground truth is on `/sim/ground_truth` (10 Hz JSON). The world layout is
`/sim/world`, and `/sim/world_cmd` restarts or pauses it. World coordinates are the
map frame.

- **Metrics** (`simtest/metrics/`): `clearance`, `reaction`, `goals`, `map_contamination`,
  `detection`, `prediction`, `coverage`, `tasks`, `pick_place`, `run_stats`. They are pure functions of recorded
  events. To change one, edit it, bump its `version`, then `rescore`.
- **Verdicts:** a criterion with no data FAILS.
- **Exit codes:** 0 pass, 1 fail, 2 invalid, 3 no score.
- **Results:** `data/simtests/<UTC>_<name>/`.

Avoidance tests run on a saved map (`moving_obstacles_mapped`): Nav2 rejects goals
outside the known map. On a shared network, set a private `ROS_DOMAIN_ID` and
restart the console. A teammate's stack on domain 0 is the same `/robot_0` graph.
