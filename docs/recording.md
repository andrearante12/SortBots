# Recording a run for offline work

A recording keeps what you need to work on a robot run later with no robot attached. It holds
the raw camera, every topic, how the software was configured, and how loaded the machine
was. Debug odometry, SLAM, segmentation, detection or the task flow from it, benchmark
changes against it, or build test fixtures from it.

`scripts/recording.py` does the work. The other sim track has its own lean bag
(`scripts/record_explore_bag.sh`, see [testing](testing.md)). This page is about the real robot.

## What one holds

Each recording is a single directory, `data/recordings/<name>/` (or `data/sessions/<id>/recording/`
when the operator view started it). `data/` is gitignored.

| file | what |
|---|---|
| `bag/` | rosbag2, mcap with zstd-compressed chunks, a new file every 4 GB. **Every topic**, including raw `camera/rgb` (rgb8) and aligned `camera/depth` (16UC1 mm) at the full 15 Hz, plus `camera_info`, `/tf` (the head's pan and tilt included), `/tf_static`, odometry, wheel odometry, `cmd_vel`, arm, head and base state, the task, pick and zone-survey traffic, costmaps, `/rosout` and `/parameter_events`. Left out: image_transport's compressed duplicates and RTAB-Map's accumulated `cloud_map` / `octomap_*`, which `rtabmap.db` or a replay rebuilds |
| `manifest.json` | start and stop times and why it stopped; the git commit, branch and dirty flag; the host (CPU, memory, disk and the device behind it, OS, container or not); ROS env and package versions (realsense2_camera, rtabmap, rosbag2, …); the D435's model, serial, firmware and USB link type; the model engines present; per-topic message counts |
| `graph_start.json`, `graph_end.json` | the ROS graph: every node, every topic's publishers and subscribers **with their QoS**, services, and every node's **full parameter set** (RTAB-Map's hundreds included). The end snapshot catches nodes that came up later, such as Nav2, without the parameters |
| `system.jsonl` | one line a second: per-core CPU, the busiest processes plus the pipeline's own (CPU % of a core, RSS), memory and shm, every thermal zone, GPU load and clock, network bytes, disk free, how fast the bag is growing |
| `jetson_host.json` | the Jetson HOST as the container can't see it: `nvpmodel` power mode, L4T and JetPack, CUDA and TensorRT, NTP sync, a tegrastats line, the docker image id, whether the seg and vo servers were up |
| `tegrastats.log` | only from `jetson.sh record`: tegrastats once a second on the host (power rails, EMC, GPU) |
| `configs/`, `git.diff` | the whole `configs/` tree as it was (calibration, D435 profile, tuning), and any uncommitted changes |
| `rtabmap.db` | the run's map database. While RTAB-Map runs, it is asked to back the database up itself (as `maps.sh save` does; mapping stalls a few seconds). A reader on the live file made RTAB-Map abort with "database is locked" on 2026-12-04 |
| `bringup.log`, `session_*.json`, `recorder.log`, `bag.log` | the pipeline's log and the operator-view session at start and end |

Measured on the Orin with the full stack up (2026-12-04): about 0.9 GB a minute compressed,
and 1.9 GB a minute with `--no-compress`. Check the disk first:
`scripts/jetson.sh record status` prints it. The recorder won't start with less
than 5 GB free, and stops cleanly if a run gets down to that (`--min-free-gb`).

## Recording on the robot

There are three ways to start one. All of them need the container console up (`scripts/jetson.sh console`).

- **From the operator view:** tick **record bag** in the launch form's Advanced settings.
  On a real run that means the full recording, saved in the session directory, for the life
  of the run. Stopping the run finishes it first, which can take a minute or two.
- **Any time, from the host:**
  ```bash
  scripts/jetson.sh record start aisle_3_people
  ```
  ```bash
  scripts/jetson.sh record stop
  ```
  This records whatever is running at the time, a scenario or just the drivers, and adds
  host tegrastats. Options after the name go to `recording.py record`, for example
  `scripts/jetson.sh record start long_run --no-images` for a long mission without the camera.
- **By hand**, inside the container (`scripts/jetson.sh shell`):
  ```bash
  python3 scripts/recording.py record --output data/recordings/test1 --duration-s 120
  ```

Options worth knowing:
- `--no-compress`: no zstd. Compression cost a full core of the Orin's six with the stack
  up (2026-12-04), enough to starve rosbridge and drop the robot offline in the operator
  view; uncompressed it was about two thirds of a core, for twice the disk. Stop
  `cupsd` first if it's running wild (`sudo snap stop --disable cups`): it took most of
  a core that day.
- `--no-images`: no `camera/rgb` and `camera/depth`.
- `--everything`: also the excluded duplicates and clouds.
- `--no-db`: skip the map database copy.

What it can't capture:
- **The Robot view.** `serve.py --drive` drives the arm and wheels with no ROS, and runs with
  the ROS console stopped, so a recording sees nothing of it.
- **Hardware frame timestamps.** JetPack's uvcvideo lacks the RealSense metadata patches, so
  the stamps are host receive times ([real robot](real-robot.md)).
- **An IMU.** The D435 has none.
- **Images over SSH, slowly.** The camera topics are recorded best effort, so a recorder that
  falls behind drops frames rather than stalling the camera. `info --deep` reports any drops
  as gaps.

Copy a recording off the robot over the tailnet:

```bash
rsync -a --info=progress2 jetson-orin:SortBots/data/recordings/aisle_3_people data/recordings/
```

## Recording for a reconstruction

The run a splat is built from (`splat/`, [real robot](real-robot.md), Gaussian splats). Two
things spoiled the SEH 6040 runs of 2026-12-04, and both are mostly decided while driving:

- **Blur.** At 90 deg/s the frames smeared across most of the image. Turns are now capped
  at 20 deg/s and ramp up over ~0.3 s (`configs/drive_base.yaml`, `ros:`), and the color
  camera holds a fixed 10 ms exposure instead of stretching it as the room dims
  (`configs/sensors/d435_real.yaml`, `color:`). That is ~2 px of smear at the cap.
- **Passes that never join.** `seh6040_4` closed no loop between keyframes more than 20 s
  apart, so its way back ended 1.6 m and 15 deg off its way out. A closure needs the same
  place seen **from the same direction**: ORB here matches a view, not its reverse, and a
  place passed both ways gives nothing to tie. The route below is built around that.
  RTAB-Map's registrations are now held planar and stricter on the robot
  (`launch/sortbots_rtabmap_robot.launch.py`, `REAL_GRID_ARGS`), and splat's realign
  recovers missed closures and votes out false ones offline. Neither can invent a closure
  the route never offered.

The scenario is **real_map_record**: mapping only (no person detection, no Nav2, so the
CPU goes to the camera, odometry and RTAB-Map), GPU odometry, the full recording, and the
camera at 30 fps. 30 fps is about twice the bag, ~1.8 GB a minute (not yet measured: 15 fps
with the full stack was 0.9), so 15 minutes wants ~30 GB free. If odometry can't keep up at
30 fps (the pose lags or jumps in the operator view), stop, and run real_map_lite with
**record bag** ticked instead: the same at 15 fps.

**Before.** Power the servo boards first, then the Jetson. Lights on, and the same lights
for the whole run. People out of the room: nothing masks them in this scenario. On the
Jetson, check the disk (`scripts/jetson.sh record status`).

**Start.** Launch real_map_record. With the robot still, look at the camera pane: a sharp
image, not too dark. If it is dark, raise the exposure live, inside the container
(`scripts/jetson.sh shell`):

```bash
ros2 param set /robot_0/camera rgb_camera.exposure 150
```

Every 100 is another 10 ms and another ~2 px of smear at the turn cap; `rgb_camera.gain`
goes up to 128. Put what worked into `d435_real.yaml` afterwards. Check
`ros2 param get /robot_0/camera rgb_camera.enable_auto_exposure` says false once: this
setting is new and was not tried on the robot before it was committed.

**The head.** Keep it at the nav pose whenever the base moves. Two passes only close if
the camera looked the same way both times, and a head moved while driving adds its own
lag (the head angle is up to one read behind the frames). For table tops, stop near the
table, tilt down slowly (H/J/K/L), hold a second, centre it (C), then drive on.

**The route.** At L1 (0.1 m/s), on the Map view's pad:

1. Start facing a textured spot (a shelf, a poster, a cluttered desk), not a blank wall.
   Hold still 2 s.
2. Lap 1: round the room's edge, a body length from the walls, back to the start, ending
   **facing the way you set out**.
3. Lap 2: the same lap, **the same way round**. This is the lap that closes on lap 1.
4. Two or three paths across the middle. End each one by joining a stretch of the lap and
   driving along it **the lap's way** for a couple of metres, so it ties in.
5. Finish where you began, facing the starting direction, and hold still 2 s.

Pause a second at corners and junctions. Turn in place only where there is texture in view.
Never drive at a blank wall up close: visual odometry has nothing to track there.

**Stop.** Save the map from the Map button, then stop the run, and wait for the recording to
finish (a minute or two). Then, offline:

```bash
scripts/recording.py info --deep <recording>
```

Gaps in `camera/rgb` mean the recorder or the camera dropped frames. The splat job's log
has `prune:` and `realign:` lines: how many of RTAB-Map's closures were dropped, and how
many were found between passes. A route that closed should show realign closures between
keyframes minutes apart.

## Working with one offline

`info` and `export` need no ROS and no robot. They read the bag with the pure-python
`rosbags` package; if it's missing and `uv` is installed, they re-run themselves under uv.

```bash
scripts/recording.py info data/recordings/aisle_3_people          # manifest + per-topic counts
scripts/recording.py info data/recordings/aisle_3_people --deep   # rates, gaps, encodings, intrinsics, RGB-D pairing
```

`--deep` reads every message and writes `summary.json`. It flags any periodic topic that
went quiet for over a second, and RGB frames that have no depth frame with the same stamp.

### Load: CPU per process

```bash
scripts/recording.py load data/recordings/nav_before                              # one run
scripts/recording.py load data/recordings/nav_before data/recordings/nav_after    # two, and the difference
```

Reads `system.jsonl` (no ROS, no bag): mean and peak CPU of each process as a percentage of
one core, the load average, how many cores were busy, a subtotal for the navigation path
(Nav2's servers and the nodes that feed or drive it, marked `*`), and how many times a Nav2
loop logged that it missed its rate, counted from `bringup.log` inside the recording's
window. `--start-s` / `--end-s` cut it to a part of the run, such as the drive.

### A navigation test: always recorded

```bash
scripts/nav_test.sh base_standing              # on the Jetson host, a --nav scenario up
scripts/nav_test.sh base_driving --seconds 90  # queue the goal first
```

Every test of the navigation stack on the robot goes through this, so each one leaves a
bag: it starts a recording named `nav_<time>_<label>`, waits, stops it, checks that the bag
closed (it exits 3 and says so if nothing was saved), and prints `load` for it. By default
the recording leaves out `camera/rgb` and `camera/depth` and isn't compressed: recording
the raw images costs a core or more, which the test would then report as the stack's own
load. Everything navigation reads and writes is still in. `--full` records the images too,
for a run to replay through the stack. Compare CPU only between tests recorded the same
way, and remember the absolute numbers include the recorder (listed as `ros2 bag record`
and `recording.py`).

### Frames: TUM RGB-D export

```bash
scripts/recording.py export data/recordings/aisle_3_people --out /tmp/aisle_tum [--every 3] [--start-s 60 --end-s 120]
```

This writes the TUM RGB-D layout, so anything that reads TUM sequences reads it:
- `rgb/` and `depth/` PNGs (depth at TUM's 5000 per metre, or `--depth-mm`), with `rgb.txt`,
  `depth.txt` and `associations.txt`;
- `camera.yaml`: intrinsics, distortion and depth scale;
- `odom.txt` and `wheel_odom.txt`: the live estimates, in TUM pose format. They are what ran,
  not ground truth;
- `camera_in_base.txt`: where the camera was on the robot for each frame. The head pans and
  tilts, so this changes per frame.

`scripts/slam_bench/run.sh --seq /tmp/aisle_tum` replays it through the SLAM bench.
`tum_player.py` takes the intrinsics and depth scale from `camera.yaml`.

### Topics: replay into ROS

This needs ROS sourced (the container, or a Jazzy box):

```bash
scripts/recording.py replay data/recordings/aisle_3_people                  # everything, as recorded
scripts/recording.py replay data/recordings/aisle_3_people --sensors-only   # raw inputs only
```

A full replay is for looking at a run. Point the operator view at it with
`scripts/replay_dashboard_bag.sh data/recordings/<name>/bag`.

`--sensors-only` is for re-running the stack:
- It plays only the camera, `camera_info`, the head, arm and base state, wheel odometry,
  `cmd_vel` and the static TF.
- `/tf` passes through a relay that drops every `map`/`odom`/`wheel_odom` edge, so the
  nodes you start (`gpu_odometry.py`, rgbd_odometry, RTAB-Map, `dynamic_segment.py`,
  `package_detector.py`, …) recompute them against the same input every time.
- It publishes `/clock` from the bag: start the launch files with `use_sim_time:=true`.
- `--rate 0.5` gives a slow machine headroom, and `--start-offset S` skips ahead.

For A/B work, record once, then replay the same recording through both versions and compare
`system.jsonl`-style load numbers and the odometry each one publishes.
