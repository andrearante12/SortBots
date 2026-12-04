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

## Working with one offline

`info` and `export` need no ROS and no robot. They read the bag with the pure-python
`rosbags` package; if it's missing and `uv` is installed, they re-run themselves under uv.

```bash
scripts/recording.py info data/recordings/aisle_3_people          # manifest + per-topic counts
scripts/recording.py info data/recordings/aisle_3_people --deep   # rates, gaps, encodings, intrinsics, RGB-D pairing
```

`--deep` reads every message and writes `summary.json`. It flags any periodic topic that
went quiet for over a second, and RGB frames that have no depth frame with the same stamp.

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
