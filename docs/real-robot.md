# The real robot (Jetson)

## Jetson

JetPack 6 is Ubuntu 22.04 (Humble), but this repo is Jazzy, so the stack runs in a
Jazzy container (`docker/jetson/`). **Never source the host's `/opt/ros/humble`,**
and never run its RealSense node: only one process can own the D435.

```
phone ──:8081/:9090/:8080──▶ Jetson ─ docker sortbots-jetson:jazzy
                                 ├─ run_console.sh --platform real
                                 └─ run_robot.sh → sortbots_bringup.launch.py platform:=real
                                      realsense2_camera → /robot_0/camera/*, RTAB-Map visual odometry
```

**Host setup (once):**

1. Add yourself to the docker group, and check `docker info | grep nvidia`.
2. Install the RealSense udev rules (`99-realsense-libusb.rules`).
3. Plug the D435 into a USB **3** port. `lsusb -t` must show `5000M`; at 480M the
   driver falls back to 640×480@15. Put the arm, base and magnet serial boards
   on the **USB-A** ports too. **Never boot with a device on the USB-C port.**
   With a serial board on USB-C, the port comes up in host mode and the Jetson
   hangs in early boot. This was seen 2026-11-16: the kernel stopped 12.7 s in,
   right after `cdc_acm 1-1`. Hot-plugging the arm board into USB-C after boot
   worked in a controlled test, so USB-C is usable if the board is unplugged
   before every reboot or power-on. The USB-C driver also logs
   `VDD_5V0_SYS: Underflow of regulator enable count` on unplug, so treat that
   port as fragile. Its normal use is the laptop recovery cable.
4. Set the power mode: `sudo nvpmodel -m 2 && sudo jetson_clocks`.

```bash
scripts/jetson.sh build      # first time, 10–20 min
scripts/jetson.sh console    # dashboard console in container 'sortbots'
scripts/jetson.sh status | shell | logs | stop
```

Open `http://jetson-orin.<tailnet>.ts.net:8081/` and start `real_map_fresh`. Move
the robot slowly: fast turns and blank walls lose visual odometry.

**Power-on order:** the battery feeds the Jetson and the servo boards together. Switch on the
**servo boards first**, wait 3–5 s, then the **Jetson**. Both at once, the servos' inrush sags the
supply while the Jetson boots, and the boot sometimes hangs: a UEFI firmware call that never
returns (`Workqueue: efi_rts_wq` in the kernel log), Tailscale stuck behind it, the robot alive
but unreachable (seen 2026-11-16). Shutting down: Rest, then the Jetson, then the servo boards.
A separate regulator or a delay relay for the Jetson would remove the ordering rule.

**Powering off:** the REAL chip in the operator view → **Power off the Jetson** (two clicks).
It stops the robot stack and shuts the Jetson down. Switch the battery off once the fan
stops. From a terminal, `ssh andre@jetson-orin sudo poweroff` does the same. The button needs
`jetson_host_setup.sh` (step 10) on the Jetson: the console's container can't power the host
off itself, so it leaves a request the host acts on. Pulling the battery on a running Jetson
risks whatever it is writing (maps, bags, docker). On one that is still booting it is worse,
see the next paragraph.

**A Jetson that never comes back (no USB, no Tailscale, fan at one speed):** a boot counts
as good only once `nv-l4t-bootloader-config.service` runs `nvbootctrl verify`, about 10 s
into Linux. Every boot that stops before that is a failed boot, and after
`RootfsRetryCountMax` of them in a row (3 on this board: a hang, then power-cycling it again
and again) the firmware marks the SD card's system **unbootable** and boots a recovery
kernel instead. This board has none that works, so it sits at a blank screen with a blinking
cursor. On a DisplayPort monitor the boot shows `L4TLauncher: Attempting Recovery Boot`. Fix
(2026-11-29): USB keyboard in, power on, **Esc** at the NVIDIA logo → Device Manager → NVIDIA
Configuration → L4T Configuration → **OS chain A status: Normal** (L4T Boot Mode stays
ExtLinux), F10 to save, then reset. Nothing on the card is lost. So when it doesn't come up,
wait 3 minutes and look before cycling it again. The SD card itself can be checked without a
card reader: FC REC jumper, `l4t_initrd_flash.sh --initrd`, then SSH into the small recovery Linux.

**Unattended (survives reboots and power cuts):** once the Wi-Fi profile works,

```bash
sudo scripts/jetson_host_setup.sh     # once; rerun after it changes
```

It makes Wi-Fi retry forever with power save off, keeps the journal across
reboots, holds tailscaled until the network is up, adds a watchdog (Wi-Fi and
Tailscale, every 30 s), and installs `sortbots-console.service`, which runs
`jetson.sh console` at boot. A boot never pulls: the Jetson comes back on the
branch and commit it was running, so a power blip can't swap a branch under test
for `main`. The dashboard is up about a minute after power-on with nobody logged
in. Also disable key expiry for the Jetson in the Tailscale
admin console, or it falls off the tailnet when the key expires.

**Updating the code** is by hand only. The checkout is only ever fast-forwarded:

```bash
scripts/jetson.sh update          # pull main, rebuild the image if docker/jetson changed, restart the console
scripts/jetson.sh update BRANCH   # same, for a branch under test
```

It refuses if the checkout has uncommitted changes or has diverged from origin.
Develop elsewhere and push. Don't commit on the Jetson.

**No network:** with the USB-C port plugged into a laptop, the Jetson is at
`ssh andre@192.168.55.1`. If eduroam rejects the saved password (`error 691` in
`journalctl -u wpa_supplicant`), store the new one:
`sudo nmcli con modify eduroam 802-1x.password "$(read -rsp 'password: ' p; echo "$p")"`.

**Differences from the sim:**

- `use_sim_time:=false`.
- Visual odometry on raw depth instead of Isaac's perfect odometry.
- No IMU (`wait_imu_to_init:=false`).
- Depth is 16UC1 mm.
- The map anchor is `spawn.real`.
- Nav2, the explorer and task_manager run only with `--nav` (`real_explore`, `real_nav`):
  Nav2 is real CPU on the Orin next to RTAB-Map. `nodes/base_driver.py` turns `cmd_vel`
  into wheel speeds. magnet_pick never runs: the real pick is `nodes/arm_driver.py`'s.
- DDS is localhost-only, so a desktop sim on the LAN can't cross-talk with
  `/robot_0/*`.
- `SORTBOTS_PLATFORM=real` must be set inside the container. `jetson.sh` sets it.

The camera mount in `configs/sensors/d435_real.yaml` is still a placeholder. Measure
it. A 1.2 MB D435 frame doesn't fit Fast DDS's default 512 KB shared-memory segment,
and silently dropped UDP fragments starved odometry. `configs/dds/fastdds_large_shm.xml`
(set by `jetson.sh`) fixes that.

**Recording a run for offline work:** `scripts/jetson.sh record start NAME` / `record stop`,
or **record bag** in the launch form. It captures raw RGB-D, every topic, all parameters, system
load and the host's specs, which `scripts/recording.py` then exports or replays with no robot
([recording](recording.md)).

**Viewing on the Jetson's own screen:** snap browsers need `SNAP_REEXEC=0`. For WebGL
without a GPU, add `--disable-gpu --enable-unsafe-swiftshader --ignore-gpu-blocklist`.
Viewing from another device is better.

### Point-to-point tasks

Operator task → `/robot_0/dispatch_task` → `nodes/task_manager.py` → Nav2
`navigate_to_pose` → `cmd_vel` → `nodes/base_driver.py` → wheels. The same path as the sim.
The only real-robot difference is that the whole chain is behind `run_robot.sh --nav`.

1. **Map the space** with `real_map_fresh` (or `real_explore`), then save it from the Map
   button. Waypoints are poses in the map frame, and a fresh map's frame starts wherever
   the robot stood, so pins only carry over between runs on a saved map.
2. **Start `real_nav`** and pick that map. Start the robot somewhere it has mapped, with the
   camera on something textured, and wait until it shows on the map, localized. Nav2 can't
   plan before that, and task_manager retries a rejected first leg for 90 s only.
3. **Place waypoints** on the map (they save with the map), then in **Tasks** queue a move
   (`goto`) or a pick-up → drop-off. Pick-up and drop-off are 2 s dwells on the robot: no
   arm. Task state streams on `/robot_0/task_status`.

**Home.** Name a waypoint `Home` and a run on that map starts there: once RTAB-Map is up in
localization mode and nothing has placed the robot yet, task_manager sends Home's pose to
`/robot_0/initialpose`, the message Set pose sends (0.5 m, 15 deg). Park the robot on Home,
facing the way the waypoint points, before starting `real_nav`: it is localized at once (the
card says "(set)" until the first real match) and nothing has to be put in the room for it,
no tag and no dock. Put Home where the camera looks at things that stay: a wall, a rack, a
door frame, not chairs. A robot started somewhere else on a map that has a Home is wrong
until Set pose corrects it; `task_manager.py --no-home-start` turns the rule off.

**A map without the chairs.** `python3 splat/strip_movers.py maps/NAME/map.db OUT.db` (on the
workstation, with the models `mask` needs) writes a copy of a map with the visual features on
chairs, people and carts deleted, so localization matches desks and walls only.
`seh6040_4_static` is `seh6040_4` through it: 153,501 of 504,201 features gone, the thinnest
keyframe keeps 156. The occupancy grid is untouched: a mapped chair is still an obstacle.

From a shell in the container (`scripts/jetson.sh shell`), the same without the GUI:

```bash
ros2 topic pub --once /robot_0/dispatch_task std_msgs/String '{data: "{\"goto\": \"A\"}"}'
ros2 topic echo /robot_0/task_status
ros2 topic pub --once /robot_0/cancel_task std_msgs/String '{data: all}'
```

Speed is capped at 0.15 m/s (`configs/nav2_real.yaml`) under base_driver's own cap. The
E-STOP latches in base_driver and stops Nav2's output from reaching the wheels.

### A package task

Nav to the pickup, pick the box into the basket, nav to the drop-off, unload it onto the
table. `task_manager` drives it, and `arm_driver` runs the same pick as the Robot view's
buttons:

| Step | task_manager state / `step` | What runs |
|---|---|---|
| drive to the pickup's stage pose | `NAV_TO_PICKUP` | Nav2 |
| look round it | `PICKING` / `survey` | `nodes/zone_survey.py` |
| pick that box into the basket | `PICKING` / `pick` | `pick_request {"cmd": "auto", "id": marker}` (Pick) |
| back to nav mode | `PICKING` / `nav_mode` | `robot_mode_cmd nav`, wait for `/robot_mode` |
| drive to the drop-off's stage pose | `NAV_TO_DROPOFF` | Nav2 |
| look round it | `PLACING` / `survey` | `nodes/zone_survey.py` |
| put it on the table | `PLACING` / `place` | `pick_request {"cmd": "unload", "id": marker}` (Unload) |

A failed step ends the task `FAILED`, with `reason` on `/robot_0/task_status`. A pick that
ends holding the box on the magnet (no place pose, or the place refused) counts as
failed: the box isn't carried across the room on the magnet.

**Before the first one:**

1. Teach the poses the pick uses, as for the buttons: the place pose (the basket) and the
   table pose (Unload). Clear the cargo if the basket was emptied by hand.
2. The box must be in `configs/packages.yaml`. Its top marker id is the task's `marker`.
3. **Pickup waypoint:** a stage pose the pick can work from. Put it ~0.8–1.2 m from the
   box, facing it, with the box on the arm's side or ahead. From there the pick finds the
   marker with the head and lines the base up itself: at most 60 cm of move and 120° of
   turn (`configs/arm_board.yaml`, `pick_core` `ALIGN_*`). Farther than that is refused.
4. **Drop-off waypoint:** Unload uses a taught joint pose and doesn't move the base. The
   waypoint must therefore put the table under that pose. Nav2 stops within 0.25 m and
   0.25 rad of the goal, which is coarse for this. Until the drop has its own surface
   detection and final approach, check the stop by eye on the first runs.

**Dispatch** from a shell in the container (`scripts/jetson.sh shell`). The operator view's
Tasks pane can't send package tasks yet.

```bash
ros2 topic pub --once /robot_0/dispatch_task std_msgs/String \
  '{data: "{\"task_id\": \"p1\", \"marker\": 10, \"pickup\": \"shelf\", \"dropoff\": \"table\"}"}'
ros2 topic echo /robot_0/task_status        # state, step, reason
ros2 topic echo /robot_0/zone_status        # the survey's verdict and grid
ros2 topic pub --once /robot_0/cancel_task std_msgs/String '{data: all}'
```

`pickup` or `dropoff` null means "here": no Nav2 leg. `"survey": false` skips the surveys.

**The zone survey.** At the nav tilt the floor is out of view for the first ~1.2–1.7 m,
and the obstacle band starts 12 cm up. The pick's line-up moves (including backing up)
drive on `cmd_vel` outside Nav2's costmaps and collision monitor. RTAB-Map adds nothing
then either: manipulation pauses it, and `real_nav` localizes read-only. So at each stage
pose, with the base stopped and still in nav mode, `zone_survey.py` does this:

1. Turns the head through the poses in `configs/zone_survey.yaml`: camera ~50° down to the
   front, both sides and the arm's side, then ~35° for a table top.
2. Takes a few depth frames at each pose. It drops points inside the robot's own box, fits
   the floor, and marks obstacles from 3 cm up near the robot (12 cm far out). Points below
   the floor are marked as a step down.
3. Builds a 5 cm grid in the map frame.

It passes when 85% of the 0.4–1.2 m ring round the robot was seen in front and on both
sides, and nothing stands within 10 cm of the footprint. It can't see behind the mast, so
the rear is reported but not gated. A base that moves during the survey fails it. At the
end it asks for nav mode, which hands the head back. Results:

- `/robot_0/zone_status` (latched): the verdict, the floor fit per head pose, and the grid
  as text rows (`.` free, `#` occupied, `v` step down, `?` unseen).
- `/robot_0/zone_cloud` (latched, map frame, 1 cm voxels): every non-self point it saw. This
  is the input meant for the drop's surface detection, which isn't built yet.
- `data/zones/<zone>.json` and `.npy`: the last survey of each zone.

**Not yet tuned on the robot:** the self box, the obstacle height and the head poses. On
the first runs set `gate: false`: the verdict is still reported, and the task goes on
whatever it says. Survey bare floor at a stage pose first. Any `#` cell next to the body
means the self box is too small. Floor cells reading `#` far out mean the height threshold
is too low.

While `gate: false`, the survey isn't run at all (`run_ungated: false`, 2026-12-14): it answers
ok at once and saves the 15-25 s of head poses at each zone. Set `run_ungated: true` to collect
surveys for tuning. A pick that started early, with the box seen on the way in, skips its
survey too (`skip_early_pick`).

### Drop tasks: a package set down on a pinned table

The map's **Drop** tool: click a table on the map, choose a surface class (`table`), confirm.
Or in 3D: 3D cloud → **Reconstruction**, click the table's top in a model of the saved map (see
"Reconstruction" under Gaussian splats).
Operator view → `/robot_0/dispatch_task` `{"task_id", "drop": {"x", "y", "cls"}}` →
`nodes/task_manager.py`:

1. **Where to park** (`nodes/drop_approach.py`, `configs/drop_approach.yaml`): on `/map` the
   pin is inside an obstacle, the table. The edge of that obstacle nearest the pin is parked
   beside, with that edge 14 cm out from the arm's pan axis to its right (`bearing_deg: -90`,
   where the taught table pose is). The base's 24 cm radius must be on known-free cells, clear
   of obstacles by 3 cm. If the near side is blocked, the next edge point round the table is
   tried. Nav2 drives there.
2. **The arm** (`nodes/arm_driver.py`): task_manager sends `{"cmd": "drop", ...}` on
   `/robot_0/arm_task`. It is a separate topic from `pick_request`, so a task's cancel only ever
   stops its own run. arm_driver looks up `map -> robot_0/camera_link` once, at the table,
   turns the pin into the arm's frame, and runs Unload with that look point. The free spot
   (`docs/head_camera.md`, "Setting it down on a table") is taken nearest the pin, on what the
   segmenter calls `table`. The answer is `/robot_0/pick_result`
   `{"task_id", "result", "note"}`.

**From a waypoint.** In Reconstruction mode, a waypoint can have a place on a nearby surface
(**+ Waypoint**, drag for the heading, then click the spot on a surface in the model, within 2 m). Each waypoint shows the robot as it will park (`webui/vendor/xlerobot.bin`, baked from the XLeRobot URDF by `scripts/bake_robot_model.py`). While it is open, a ring round it turns it: drag the ring or its arrow, Shift for 15° steps. **Drop here** in its popover
saves it and sends the drop with the waypoint's pose as `park`:
`{"drop": {"x", "y", "cls"}, "park": {"name", "x", "y", "yaw"}}`. Step 1 is then skipped:
Nav2 drives to that pose, heading included, and no `/map` is needed. The pose travels in the
task, not by name, so the save's POST cannot race the file read. task_manager refuses a park
more than 2 m from the drop, the same limit `maps_lib` puts on a place.

The segmenter runs by default on robot runs (`webui/session.py` REAL_RUN_DEFAULTS, its
TensorRT server on the host: `scripts/jetson.sh seg start`). For the table mask, **re-export
the detector once** with `scripts/dynamic_seg_models.sh export`, then rebuild the engines
(`engines`, on the Jetson host): `table` was appended to the vocabulary
(`configs/dynamic_segment.yaml`). An engine exported before keeps masking movers on its first
nine classes and finds no table, so the drop uses depth alone and says so.

Not done yet: lining the base up at the table when the spot is still out of reach (the existing
`align_move` limits would apply; new base motion waits for a robot test), and named surfaces
saved with the map (`maps/<name>/surfaces.json`).
### Turning the head while mapping

The camera sits on the pan/tilt head, so its pose relative to the body changes when the
head turns. By default (`head_tf:=live`), `nodes/arm_driver.py` publishes
`<id>/base_link -> <id>/camera_link` at 30 Hz from the head's angles, read at 20 Hz. It
takes the measured mount in `configs/sensors/d435_real.yaml`, which is right at the head's
nav pose, and applies how the camera has moved since that pose, using the hand-eye head
model (`configs/calibration/robots/sortbots_head/sortbots_head_camera.json`). At the nav
pose the result is exactly the mount, so maps made before keep lining up. Visual odometry,
RTAB-Map, the depth filter and the obstacle cloud all look the transform up per frame (the
obstacle cloud at 10 Hz), so the head can turn (H/J/K/L in the operator view) while the
robot maps.

`head_tf:=static` publishes the fixed mount from the RealSense launch instead. Then a head
turned in Nav pauses mapping until it's back at the nav pose (C), because a fixed mount
would put the walls it sees in the wrong place.

Untested so far: how much a fast head sweep smears the map. The head's angle lags the
camera frames by up to one read, so a slow turn is safer than a fast one.
For a map that has to be good (a splat), keep the head still while the base moves and turn
it only when stopped: [recording for a reconstruction](recording.md#recording-for-a-reconstruction).

### SLAM offload

On the Orin Nano, mapping competes with odometry and obstacle detection. With
`slam_role` set to `robot`, the Jetson keeps the camera driver, odometry, the live
obstacle cloud and 2 Hz compressed keyframes. The workstation runs RTAB-Map. On a
bench at 2× speed, this cut SLAM trajectory error from 2.8–4.7 m to about 0.5 m and
obstacle latency p50 from about 80 ms to about 35 ms, using about 1 Mb/s of link.

```bash
# workstation
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=<jetson>
ros2 launch ./launch/sortbots_slam_workstation.launch.py robot_id:=robot_0
# jetson
SORTBOTS_WORKSTATION=<workstation> scripts/jetson.sh console   # then scenario real_map_offload
```

Without a workstation, the default `--slam-role all` maps on the Jetson at `nice 10`.
`docker/slam_bench/` and `scripts/slam_bench/` reproduce the bench.

### GPU odometry (cuVSLAM)

Since 2026-12-02 visual odometry runs on the Orin's GPU by default, with the person
detector on (`odometry: cuvslam`, `dynamic_seg: model` in `webui/session.py`'s real
defaults; the detector is off by default again since 2026-12-08). The launch form's
Advanced → Odometry → CPU brings back `rgbd_odometry`, for comparison or as a fallback. If the host
server isn't up, `run_robot.sh` falls back to `rgbd_odometry` and says so. Running
`run_robot.sh` by hand still defaults to CPU odometry; pass `--odometry cuvslam`.
`nodes/gpu_odometry.py` replaces `rgbd_odometry` in the container. It publishes the
same `/<id>/odom` and TF, holds the wheel guess and planar mode the same way, and
answers the same `rgbd_odometry/{pause,resume,reset}_odom` services. NVIDIA's cuVSLAM
does the tracking in `scripts/cuvslam_server.py` on the **host**, because its JetPack 6
build is a py3.10 wheel against the host's CUDA. Frames reach it through `/dev/shm`,
which the container shares. Isaac ROS (cuVSLAM as a ROS package) is Humble on
JetPack 6 and needs JetPack 7.2 for Jazzy. The standalone wheel needs neither.

```bash
scripts/jetson.sh vo start      # jetson.sh console starts it too; installs the wheel the first time
scripts/jetson.sh vo status     # a timing line every 30 s while a run tracks
PYTHONPATH=models/.cuvslam python3 scripts/vo_synth_check.py   # end-to-end check, no camera
```

`scripts/vo_synth_check.py` renders a drive through a textured room with ground truth.
It scores the server directly, or with `--ros` (in the container) whatever publishes
`/odom`, so the two backends can be compared on the same frames. A rendered room only
proves the plumbing.

Measured on the Orin on 2026-12-02 with the rendered drive (848×480, 15 Hz, two runs
each):

| | CPU, one core | rate | drift | head sweep, still base |
|---|---|---|---|---|
| `rgbd_odometry` | 46% | 15 Hz | 0.2–0.6% | 5–8 cm, 1–1.7° |
| `gpu_odometry` | 12% node + ~6% server | 15 Hz | 0.3–0.7% | 3 cm, 0.2° |

The GPU tracks a frame in about 5 ms. The server idles at about 260 MB of RAM, and the
GPU shares that RAM. A `/dev/shm` full of zombie Fast DDS segments (2.6 GB from killed
processes) ran the first tracker out of CUDA memory. The node reconnected about 1 s
later, but run `fastdds shm clean` after killing ROS processes by hand. Not yet
measured: tracking on the D435 in the warehouse. With this backend the Features overlay
is empty, because there is no `odom_info`.

### Navigation's CPU on the Orin

Nav2 and the nodes round it share six cores with SLAM, odometry and the camera, and when
they run short Nav2 misses its control rate and fails goals.

The one recording with Nav2 up from before any of this (`seh6040_3`, 2026-12-05: a mapping
run, the person detector on, MPPI still the controller, a full uncompressed recording
running) had 5.4 of 6 cores busy at load 30. The navigation path was 0.94 of a core, and
its biggest parts were not Nav2's servers: `fleet_tasks.py` 15.6% of a core,
`base_driver.py` 14.2%, `map_merge.py` 11.3%, `obstacle_cloud.py` 10.0%, then
`controller_server` 9.8%, `planner_server` 9.4%, `bt_navigator` 8.1% and `behavior_server`
7.4% (`scripts/recording.py load`; the collision monitor and velocity smoother were not
sampled then). Most of the machine went elsewhere: the bag recorder 73%, RTAB-Map 48%, the
depth filter 38%, rosbridge 37%, the segmenter 28%, the camera 24%, the obstacle tracker 23%.

What has been cut so far, none of it changing what the robot does (2026-12-07; each
change's own comment has the detail):

| change | where | what it saves |
|---|---|---|
| an unchanged `/map` goes out every 5 s, not every second, and isn't fused again | `nodes/map_merge.py`, `configs/map_merge_real.yaml` | on a saved map (`real_nav`): the global costmap re-inflating the whole map, `fleet_tasks` rebuilding its distance grid and rosbridge turning it into JSON, each once a second |
| the map anchors read off `/tf_static`, no TF listener | `nodes/map_merge.py` | decoding all of `/tf` in Python to find one static transform |
| the bid-distance grid built with numpy | `nodes/grid_dist.py` | `fleet_tasks` walked every cell of each `/map` in Python: 16 ms a map on a laptop, now 0.4 |
| metres for 1 depth pixel in 16, pixel rays built once | `nodes/obstacle_cloud.py` | about a third of the node's arithmetic per frame; the cloud is the same bit for bit |
| no `smoother_server` | `sortbots_nav2.launch.py smoother:=false` | a process nothing calls, with its copy of the global costmap and its TF listener |
| collision monitor steps 0.1 s, not 0.05 | `configs/nav2_real.yaml` | half its passes over the obstacle cloud per command; 15 mm a step at 0.15 m/s |
| velocity smoother at 10 Hz, not 20 | `configs/nav2_real.yaml` | half the commands the collision monitor checks; the controller only makes 10 a second |

**The effect is not measured on the Orin yet.** The savings above are from reading the
code and Nav2's source, and from timings on a laptop. What has been checked is that
nothing else changed, under ROS Jazzy in a container on a laptop with a stand-in for the
base and RTAB-Map (2026-12-07): the real robot's Nav2 comes up active without
`smoother_server` and drives a goal to success, and the whole bringup as `run_robot.sh
--nav` starts it reaches "Managed nodes are active" as fast as it did before (6-7 s, three
starts each way); `/map` goes out when a cell changes and
every 5 s otherwise, and a late subscriber still gets it at once; two robots' maps fuse to
the `/map` the old node made, cell for cell, at the same anchors; the obstacle cloud is
the old one byte for byte; and the collision monitor lets through the same speed as before
or 0.0075 m/s less, never more. The before and after on the robot come from
`scripts/nav_test.sh`, which records every test ([recording](recording.md), "A navigation
test"):

```bash
scripts/nav_test.sh base_standing              # real_nav up, robot still
scripts/nav_test.sh base_driving --seconds 90  # during a goal, E-STOP in reach
scripts/recording.py load data/recordings/nav_<before> data/recordings/nav_<after>
```

After the collision monitor or smoother changes, also check the stop itself: a box in the
robot's path, a goal past it, and the base slows and halts short of the box as before.

Left for when the numbers ask for them: `fleet_tasks` still keeps a Python TF listener for
its own pose (the repo measured one at 15-20% of a core; it needs the pose all the time, so
it can't just sleep like the explorer's); the behavior tree checks its path at 4 Hz against
a global costmap that updates at 2; and Nav2's servers are separate processes, each with
its own TF listener and DDS participant, where one composed container would do.

**Next hardware steps:**

- Wheel odometry from the base driver (`odom`): the base drives open-loop today, and
  Nav2's odometry is RTAB-Map's visual odometry alone.
- An MPU6050 driver feeding `imu_filter_madgwick`.
- cuVSLAM on the D435: the default, but benched offline only (above). Compare against Odometry → CPU in the launch form.
- Mesh radios (see [Fleet comms](commsim.md)).

## The fleet hub: one page for every robot

**http://nucbox.tail0d28f9.ts.net:8081/** shows every real robot in one operator view.
- **What runs where:** `scripts/hub.sh` runs `serve.py --hub`, as a systemd user service on
  `nucbox`. Each robot still runs its own stack and console. The robots are
  `configs/consoles.yaml`'s real entries that name a `robot:`.
- **How the page connects:** it opens one rosbridge connection per robot (that console's
  host, port 9090).
  - A robot's `/<id>/…` topics go to its own connection.
  - Global topics (`/tf`, `/map_anchors`, `/map`, `/fleet/*`) are subscribed on every
    connection, and published only on the first.
  - `/map`: each robot runs its own `map_merge`, so the page draws the selected robot's
    (else the first robot's).
- **Cameras:** frames come through the hub's `/api/snapshot`, which asks that robot's own
  console.
- **Only what the page asks for crosses the network,** so robot DDS traffic stays on each
  Jetson (localhost-only discovery is unchanged).
- **Still on each robot's own console:** scenarios, maps and power off. The hub has no
  control API and refuses power off.
- **The browser needs the tailnet,** since it connects to the robots' rosbridges directly.

```bash
scripts/hub.sh install      # on nucbox: systemd --user service (linger is on there)
scripts/hub.sh status | logs | stop
```

**rosbridge never replays a latched `/tf_static` to a page that connects later** (probed
2026-12-06), whether or not transient-local durability is asked for. A robot whose fixed TF
links reach the page only that way shows offline on the hub. That's why `map_merge.py` repeats
its anchors on `/map_anchors`. The support robot's `nodes/static_tf.py` does the same, and
publishes `/tf_static` once for ROS itself.

## The support robot (Waveshare UGV, `robot_1`)

The second real robot, added 2026-12-03: a Waveshare UGV Rover (6-wheel skid steer) with its
own Jetson Orin Nano. It is the fleet's **support** robot (`configs/robots.yaml` `role:
support`): a second real robot for comms tests now, and for multi-robot mapping once it has a
camera. The XLeRobot above is the **worker**. Each robot runs its own console, and the
operator view's REAL/SIM menu lists them under Workers and Support (`configs/consoles.yaml`
`role`).

| | Worker (`robot_0`) | Support (`robot_1`) |
|---|---|---|
| Jetson | hostname `jetson-orin` | hostname `orin3`, tailnet `ugv-orin`, user `orin3` |
| Base | XLeRobot omni, Feetech servos (`drive_base.yaml`) | UGV skid steer, ESP32 driver board (`drive_base_ugv.yaml`) |
| Sensors | D435 | CSI colour camera (IMX219, CAM0), no depth; the board's IMU (ICM-20948) |
| Stack | `sortbots_bringup.launch.py` | `sortbots_support.launch.py` (`run_robot.sh --sensors color`) |
| Boot scenario | `configs/jetson.yaml` (`real_map_fresh`) | `robots.yaml` `autostart: real_support_drive` |

**A second worker, `robot_2` (2026-12-08):** Jetson `worker2` (hostname and tailnet; user
`orin1`, the name the board had before it joined the fleet), the same build as `robot_0`.
Docker keeps its images on the NVMe (`/etc/docker/daemon.json` `data-root:
/ssd/docker-sortbots`), because the SD card has about 8 GB free and the image doesn't fit. The
rest of `/ssd` belongs to another project. Adding a worker takes a `role: worker`, `hosts:
[<hostname>]` and `real:` spawn in `configs/robots.yaml`, plus a `robot:` entry in
`configs/consoles.yaml` for the hub.

**Which robot a Jetson is.** `scripts/jetson.sh console` passes the host's name into the
container (`SORTBOTS_HOST`), and `webui/session.py` `console_robot()` matches it against
`robots.yaml` `hosts:`. `SORTBOTS_ROBOT_ID=robot_1` on the host overrides it. An unknown host
is `robot_0`, the worker, as before there were two. A robot's console lists only itself, only
offers scenarios with its role, and starts every real run as its own robot id, whatever
the scenario file says.

**Scenarios:**
- `real_support_drive` is the boot scenario: the base on `/robot_1/cmd_vel`, wheel odometry
  as the pose, the IMU on `/robot_1/imu`.
- `real_support_comms` adds the mesh heartbeat and the task auction. It bids from wheel
  odometry, and nothing drives a task it wins. Start the relay first:
  `scripts/jetson.sh bridge start BUNDLE`.

There is no map or Nav2 without a depth camera. The pad drives it, and its strafe is ignored.

**The camera** (`robots.yaml` `camera: csi`) is a Waveshare IMX219 on a CSI ribbon, in CAM0.

- **Enabling it (done once on this Jetson):** the jetson-io overlay `Camera IMX219-A`:
  `sudo /opt/nvidia/jetson-io/config-by-hardware.py -n 2="Camera IMX219-A"`, then a reboot.
  That gives `/dev/video0`, and the kernel logs `imx219 9-0010 bound`.
- **Power it off before (re)seating the ribbon,** with the contacts facing down. A reversed
  cable stopped the Jetson coming back on the network.
- **Why it runs on the host:** the camera needs NVIDIA's Argus, which the container
  doesn't have. `scripts/jetson.sh cam start` captures 1640×1232 and serves 640×480 JPEG
  at 15 fps on `127.0.0.1:7330`. `jetson.sh console` starts it on the support robot.
- **The ROS side:** `nodes/csi_camera.py` (`sensors: color`) republishes it as
  `/robot_1/camera/rgb`, `/rgb/compressed` and `camera_info`, so the operator view's camera
  tile works unchanged.
- **Intrinsics are nominal:** colour only, so it's a drive view, not a mapping input.
- **The video server follows this robot:** the console's `web_video_server` and its
  watchdog run whenever the robot has a camera, and the watchdog probes this robot's
  topic, not `robot_0`'s.
- **A support robot with no camera skips both.** The watchdog probing a topic nobody
  published SIGKILLed the server every 25 s, and the leaked Fast DDS participants broke
  discovery (2026-12-04).

**Mapping from one camera (prototype, `real_support_map`).** The UGV has no depth camera.
It gets a grid from estimated depth instead, so it can map alongside the worker:

```
CSI camera ─ jetson.sh cam ─► csi_camera.py ─► /robot_1/camera/rgb(/compressed)
                                                  │
           dynamic_seg_server.py (host TensorRT) ◄┤ mono_depth.py: Depth Anything V2 Small,
                                                  │ metric indoor; scaled from the floor;
                                                  ▼ clipped to 0.3–3 m
                                       /robot_1/camera/depth ─► RTAB-Map ─► /robot_1/map ─► map_merge ─► /map
wheels + gyro (ugv_base.py) ─► TF odom → base_link ─────────────────┘
```

- **Motion comes from the wheels and gyro, never from the estimated depth.** Visual
  odometry on estimated depth drifts. RTAB-Map uses the depth only for the grid and to
  check its loop closures.
- **Scale comes from the floor.** The network's metres have the right shape but an unknown
  scale per frame. The first test frame put a person about 1.5 m away at 2.8 m. The camera
  sits at a known height (`configs/mono_depth.yaml` `mount.z`), so the floor's apparent height
  in the lower rows rescales each frame. A frame whose lower rows aren't floor keeps the last
  good scale. `/robot_1/mono_depth/status` shows the scale in use, whether the floor was
  seen, the fps and the latency.
- **Range is clipped to 3 m,** because the estimate's error grows with distance.
  `sortbots_support.launch.py` `MONO_GRID_ARGS` matches it on RTAB-Map's side. Expect walls
  and large furniture, not thin legs or shiny floors.

Setup, once per Jetson:
1. **Export the model.** `scripts/dynamic_seg_models.sh depth` exports `models/mono_depth.onnx`
   on any machine with `uv`.
2. **Build the engine on the robot.** `scripts/dynamic_seg_models.sh engines` builds
   `mono_depth.engine` there. `jetson.sh console` then starts the engine server for it.
3. **Measure the camera mount.** Fill in `mount`: height above the floor, forward offset,
   and downward tilt. The floor scale depends on the height.
4. **Calibrate.** In `jetson.sh shell`, run `python3 scripts/calibrate_camera.py` with a
   printed 9×6 inner-corner checkerboard. It writes
   `configs/calibration/ugv_imx219_640x480.yaml`, which `csi_camera.py` and `mono_depth.py`
   load. Commit it.

Not yet verified on the robot:
- the depth fps on the Orin
- the floor scale on real frames
- the grid against a tape-measured room

Merging with the worker's grid needs the two robots' grids in one place: the workstation,
from known start poses (see the commsim and SLAM offload sections).

**The base** (`nodes/ugv_base.py`, picked by `base_driver.py` from the config's `type`):

- **Port:** the driver board is on its own USB port, a CH343 at `/dev/ttyACM0` (by-id in
  the config). It is *not* the `/dev/ttyTHS0` UART that Waveshare's docs name.
- **Protocol:** newline JSON at 115200. The driver sends `{"T":13,"X":m/s,"Z":rad/s}` and
  reads the `T:1001` feedback stream: wheel speeds, wheel distances, IMU and `v`.
- **The port stays open:** opening it resets the ESP32, even with RTS/DTR held low, so
  the driver holds it for its whole life. The board boots in about 3 s.
- **Two deadmen:** the driver's own, and the firmware's (`{"T":136,"cmd":500}`, so a
  killed driver still stops the motors within 0.5 s).
- **Heading from the gyro:** skid steer slips in every turn, so the wheels give the
  distance and the gyro the heading (`yaw_source: imu`). Not yet checked with the robot the
  right way up: turn it left and see that `base_status` odom.yaw goes up.
- **No battery state:** `v` read 5.2 V on a charging 3S pack and stayed there while the
  motors drove, so it isn't the pack voltage. It shows as `board_v` only.

**The ESP32 firmware.** The board runs Waveshare's `ugv_base_ros` v0.93 (commit `c515dda`),
rebuilt 2026-12-03 with the SparkFun ICM-20948 library's `ICM_20948_USE_DMP` defined.

- **Why the rebuild:** without that define, the firmware's only IMU path (the DMP) isn't
  compiled in, and every IMU field reads 0 (`Enable DMP failed!` at boot).
- **Waveshare's own build has the bug:** their prebuilt v0.93 binary has it too. Its app
  contains no DMP image.
- **What was flashed:** only `app0` (0x10000). The settings filesystem (wifi, robot type)
  was kept.
- **Wifi:** set to AP-only (`UGV` hotspot), so the board no longer spends ~20 s each boot
  joining a network.
- **Undo:** the full original flash is on the Jetson at `~/esp32fw/backup_full_4MB.bin`.
  `esptool write-flash 0` on it restores the board exactly.

To rebuild, use arduino-cli with esp32 core 2.0.11 (the ESP-IDF 4.4.5 the old build used)
and these libraries, pinned to about May 2024:
- ArduinoJson 6.21.5
- Adafruit SSD1306 2.5.10 and GFX 1.11.9
- INA219_WE 1.3.8
- ESP32Encoder 0.10.2
- PID_v2
- SimpleKalmanFilter
- SparkFun ICM-20948 1.2.13, with line 29 of `util/ICM_20948_C.h` uncommented
- the repo's `SCServo` folder

Then flash `app0` only:

```bash
esptool --port /dev/ttyACM0 --baud 460800 write-flash 0x10000 ROS_Driver.ino.bin
```

**Its Jetson.** It runs a previous owner's JetPack R36.4.7 image, booting from SD with a 1 TB
NVMe at `/ssd`, which also holds Docker's `data-root`. The repo is at `/ssd/SortBots`, because
the SD card is nearly full. Leave the `c3test` account and the `mosaic*` images alone: they
belong to the previous owner. Setup is the worker's, as above:

1. `scripts/jetson.sh build`.
2. Tailscale, with `--hostname=ugv-orin`.
3. A working wifi profile (`1800Oak_WiFi` and `eduroam` are saved).
4. `sudo scripts/jetson_host_setup.sh eduroam`.

Lost its password? Use the recovery initrd from the laptop:
1. Put a jumper on FC REC.
2. Boot it with `l4t_initrd_flash.sh --initrd jetson-orin-nano-devkit-super mmcblk0p1`.
3. Log in with `ssh root@fc00:1:1::2`.
4. Mount `mmcblk0p1` and run `chroot ... passwd orin3`.

## The arm, pick and place, and the Robot view on the Jetson

Everything in `docs/drive.md` and `docs/head_camera.md` runs on the Jetson as it does on the
laptop: same robot, same boards, same calibration. The Jetson is just the computer it's plugged
into. Three things differ: the lerobot env is miniforge's, the ROS console wants the same camera
and port, and the browser is on another machine.

**Once per Jetson:**

1. The `lerobot` env is at `~/miniforge3/envs/lerobot` (not miniconda). `scripts/arm.sh` and
   the Robot view find either. It has lerobot, numpy, PyYAML and OpenCV.
2. **It has no `pyrealsense2` yet** (checked 2026-11-16), and `handeye pick` and the Robot view's
   camera both need it. Try `~/miniforge3/envs/lerobot/bin/pip install pyrealsense2`; if pip has
   no aarch64 wheel for Python 3.12, build librealsense with `-DBUILD_PYTHON_BINDINGS=ON` against
   that env's python. The ROS container has its own RealSense driver; it doesn't help the host env.
3. Put the calibration where the tools look: `scripts/calibration.sh install`. The Jetson had an
   older arm calibration (2026-11-06); install keeps it as `sortbots_arm.before-install-*.json`.
4. The boards are found by USB serial, as on the laptop: arm `5B91029024`, base `5B79016064`,
   magnet ESP32 on the CP2102 (`ttyUSB0`). Check with `ls -l /dev/serial/by-id/`. A board that
   comes back `root:dialout 660` after a re-plug needs `sudo chmod 666` (docs/arm.md).

**Each session:**

```bash
# on the Jetson: the ROS console holds the D435 and port 8081, so stop it first
scripts/jetson.sh stop
~/miniforge3/envs/lerobot/bin/python webui/serve.py --drive     # host, NOT in the container

# on the laptop (where the browser and the gamepad are):
ssh -N -L 8081:localhost:8081 jetson-orin.tail0d28f9.ts.net
# then open http://localhost:8081/ -> Robot
```

The SSH tunnel is the point, not a workaround: the drive routes answer only a browser on the
robot's own machine, and refuse anything through Tailscale Serve/Funnel (serve.py has no
authentication). Through the tunnel the request arrives on the Jetson from localhost. The
gamepad stays plugged into the laptop: the browser reads it there and sends commands over the
tunnel.

The Robot view and the ROS stack (mapping, localization) can't run at once on the Jetson: both
need the D435. Stop one before starting the other. The console starts by itself at every boot
(`sortbots-console.service`, a one-shot: `jetson.sh stop` sticks until the next reboot), so
after a reboot stop it again before starting the Robot view.

## Gaussian splats

**The operator view no longer shows splats (2026-12-12).** Its 3D cloud view has two modes:
the live **Point cloud** and the **Reconstruction**, a voxel model of a saved map to set
drop points on (below; it was called Drop point). The Splat mode, its Clean / Raw and Hide
chairs buttons and the splat backdrop behind the voxels were taken out, with
`webui/operator_splat.js` and its test. What follows about viewing a splat in the page is
history; the worker side is unchanged and still runs. Later the same day the splat came back
as a look of the Reconstruction: **Voxels | Splat** in its bar, shown when the worker has a
splat of that map, Voxels by default. Splat draws the map's (cleaned) splat as the picture
with the surfaces and waypoints over it; `webui/operator_splat.js` is back for that alone.

A splat is a photoreal Gaussian splat of a saved map. It is trained after
the run, **on a workstation GPU only, never the Jetson**, by the splat worker
(`splat/worker.py`, :8082). The pipeline: the map's RTAB-Map DB becomes keyframes + poses
(`splat/extract.py`), gsplat trains, and the result is anchored into the fleet `map` frame.

```bash
scripts/install_splat.sh [--check]     # once: conda env `splat`, or a uv venv where there is no conda
scripts/splat.sh serve                 # worker on :8082
scripts/sim_ctl.sh stop --save-map NAME --splat                     # sim
scripts/splat.sh build NAME --from http://jetson-orin.<tailnet>:8081 --wait   # real robot's map
scripts/splat.sh status | log JOB
scripts/splat.sh clean NAME            # redo only the cleanup of NAME's newest splat (below)
```

There is no build button for a splat in the page any more: use `scripts/splat.sh build`.

**The env.** `requirements-splat.txt` is the one package list (Python 3.10, torch 2.4.1+cu124,
gsplat 1.5.3: the newest pair gsplat ships prebuilt CUDA wheels for, so no `nvcc` is
needed). `install_splat.sh` uses conda when it exists and otherwise `uv` into
`~/.local/share/sortbots/splat-venv` (`scripts/_splat_env.sh`; `SORTBOTS_SPLAT_PYTHON`
overrides). A bare venv also needs `packaging` and `setuptools<70`, or gsplat's CUDA
backend fails to import; conda's pip happened to bring them.

**No ROS needed.** `extract.backend` in `configs/splat.yaml` (`auto`, the default) is
`splat/rtabmap_db.py` on every machine: it reads the sqlite DB directly (numpy + Pillow
+ scipy). Jazzy has no Ubuntu 26.04 packages, so on the RTX 4070 laptop it is the only
way, and it is the default where Jazzy exists too: `rtabmap-export` (opt in with
`backend: rtabmap-export`) always exports the optimized graph, which on the sim map below
was 6x less self-consistent than the poses the reader picked. It re-solves the pose graph (the DB keeps
only odometry poses), and with `dataset.poses: auto` it trains on whichever pose set,
optimized or odometry, agrees better with the keyframes' own depth. On
`fleet_warehouse_test` (Isaac) odometry won, 0.60 cm median disagreement vs 3.81 cm,
because that map's loop closures were ~10 cm off. A real robot's drifting visual odometry
should pick the optimized graph. The job log says which one it used.

**Two laps, one room** (`splat/realign.py`, `dataset.realign`, on by default). A map
driven past the same place twice is one map only if a loop closure ties the second pass
to the first, and RTAB-Map's vocabulary can miss every one. `seh6040_4` (2026-12-04) has
44 closures, all between keyframes under 20 s apart: its way back rode on visual odometry
alone and ended 1.6 m and 15 degrees off its way out, and 1.09 m under the floor. The
splat trained on it holds the room twice, one copy over the other, and Clean (below)
cannot help: the depth vouches for both copies. Before solving the pose graph the reader
therefore matches the ORB descriptors the DB keeps for every keyframe (not the vocabulary
words: the passes share almost none) between keyframes over 30 s apart, registers the
matched 3D points with RANSAC, adds the registrations as closures, solves, and drops any
the solution still misses by 15 cm. Two more steps tighten what the features leave: every
solve holds each keyframe near the first one's height, roll and pitch (the robot drives on
a floor; `planar`, turn off for a map with a ramp), and keyframes that now overlap have
their depth images registered directly (point-to-plane ICP; `dense`).
RTAB-Map's own closures get the same vote first (`prune_rtabmap`): solved with all of
them, any the graph still misses by 15 cm or 5 deg is dropped, worst first, and the graph
solved again. If more than half disagree, none is dropped (the graph doesn't fit at all,
which no vote fixes). The job log's `prune:` line says how many went.

Measured on `seh6040_4` (2026-12-06) on 23 pairs of keyframes that see the same place
over 30 s apart and were never used as a closure:

| | depth disagreement | points within 5 cm | robot height over the run | worst tilt |
|---|---|---|---|---|
| nothing | 97.4 cm | 3% | -1.09 to +0.03 m | 16.4 deg |
| features | 16.4 cm | 19% | -0.31 to +0.05 m | 7.2 deg |
| features + planar | 9.2 cm | 27% | -0.02 to +0.02 m | 2.0 deg |
| features + dense | 6.7 cm | 39% | -0.27 to +0.21 m | 8.8 deg |
| all three (default) | 7.5 cm | 33% | -0.02 to +0.05 m | 1.8 deg |

39 feature closures and 107 depth closures, 83 s on a laptop CPU. Neighbouring keyframes
agree to 3 cm and 65% throughout, the floor for this camera, so expect soft edges where
the passes overlap rather than two rooms. A place seen only from opposite sides gets no
feature closure (ORB here matches a view, not its reverse). The job log has `realign:`
lines with the counts and how far apart the map had the passes. A map with no revisit, or
with no stored
features, comes out unchanged. Not yet measured: a splat trained on realigned poses.

**The real robot.** Save the map on the Jetson as usual. `worker_url` points at the team's
worker, the Jetson Thor from 2026-12-12: `http://thor.tail0d28f9.ts.net:8082` (the RTX 4070
laptop, `workstation`, before that; Thor's worker builds reconstructions, `kind: drop`,
on its system python3, and has no splat training env). So the Jetson's
operator view reaches it from any browser on the tailnet, and **Build** sends the Jetson's
address as the source, so the worker pulls the DB over the tailnet
(`GET /api/maps/<name>/db`, sha256-checked). For a different worker, set
`?splat_worker=http://<host>:8082` or `worker_url`. The worker answers Chrome's
private-network preflight. Open the page over plain `http://`: an `https://` page (such
as the workstation's `tailscale serve` of :8081) can't call the `http://` worker, because
the browser blocks it as mixed content.

**Measured** (RTX 4070 Laptop, 2026-11-17): `fleet_warehouse_test`, 79 keyframes, 3 s
extract + 186 s training (15k steps), 1.42 M gaussians, 29.1 dB on the training views,
45 MB `.splat`. Earlier: the 1,157-keyframe `warehouse`, about 4 min and 42 MB. Jobs wait
while Isaac holds the GPU. Output goes to `~/.cache/sortbots/splats/`.

**Pose correction** (`train.pose_opt`, on by default). Realignment leaves the two laps a
few centimetres apart, and a pose graph is never better than that anyway; to the trainer
it is the same table edge in two places, and it paints both. So the trainer also learns a
small correction to each keyframe's pose, in the camera's own frame, from step 1,000 on
(`splat/train.py` `PoseDelta`). On `seh6040_4` the corrections are small (median 0.5 cm
and 0.27 degrees, none over 0.9 cm) and worth 1.3 dB (26.2 to 27.5); the job log has the
line. Training at the full 848x480 instead of half was tried the same day and is not the
lever: +0.2 dB against the full-size frames for 9x the time (26 minutes on the Thor).

**Clean / Raw.** A splat is trained to reproduce the keyframes and nothing else, so where
no keyframe constrains it (the air in front of a wall, above the shelves, behind
everything) it is floaters and fog, and zoomed out that is most of the picture. Every
splat job therefore ends by writing a second file, `model.clean.splat`, beside the
untouched `model.splat` (`splat/clean.py`): the same gaussians, minus every one that
fails a rule below. The test for "is this a floater" is the drop model's cubes (next
section), built from the same keyframes' depth.

| Rule (`configs/splat.yaml` `clean`) | Removes |
|---|---|
| centre within `margin_m` (0.12 m) of a drop-model cube, or on the floor (within `floor_keep_m`, 6 cm, of its height and inside the room's outline) | floaters in free space, fog behind walls |
| between the floor and `ceiling_m` (2.4 m) above it | roof fog, a second floor under the first |
| opacity `min_opacity` (0.05) or more | haze: nothing alone, fog in bulk |
| longest axis `max_scale_m` (0.5 m) or less | smears |
| longest axis under `needle_ratio` (10) x the middle one, when over 10 cm | needle streaks (not flat discs: a wall patch is one) |

The Splat bar shows **Clean / Raw** when the picked splat has a cleaned copy; Clean is the
default and the info line says how many gaussians it took out. Raw stays because Clean
also removes real things the depth camera could not measure: glass, black or shiny
surfaces, anything further than the drop model's `depth_max` (5 m). The job log has the
count each rule failed. To tune, edit `clean:` and run `scripts/splat.sh clean NAME`
(seconds, no GPU, no retrain; flags like `--margin-m 0.2` override the file), then
reload. A splat trained before the drop model existed has no cubes to test against and
needs a rebuild.

The floor is the one thing Clean also repairs (`floor_fill`). The D435 returns no depth
on a shiny floor at a grazing angle (seh6040_4: cubes under 78% of the free floor), and
where no keyframe looked down there is no floor in the splat at all, which from an
orbiting camera is the first thing that reads as broken. The room's outline is the
cubes seen from above with gaps of `outline_close_m` closed; every cell of it that no
floor gaussian covers gets a flat patch at the height and colour of the nearest floor
that was seen, no further than `fill_reach_m` from it (seh6040_4: ~42,000 patches). The
plane is measured; the colour is a guess, so a rug or a marking the camera never saw is
not there. Raw has no patches. Nothing else is filled, and nothing is sharpened.

Clean also records which side of each gaussian the cameras saw (`sided`: a flat one's
normal, a blob's mean viewing direction), and the viewer does not draw one from behind. The robot looks at a wall, a cabinet or a chair
back only from where it drove; from the other side those gaussians are leftover smear,
which is all an orbit round the outside of the room used to show. Hidden, you see into
the room from outside, like a doll's house. Nothing is invented: a back nobody saw is
empty, not painted. It needs the job's cameras (`keyframe_poses.json`, written when
`train.pose_opt` is on); a gaussian seen from both sides or from all round, or by no
camera within `side_range_m`, is always drawn. The cost is inside the room: a chair the
robot passed on one side only is not there from the other. Raw has no sides.

**Refine (optional): NVIDIA Fixer.** Clean takes out what should not be there; it
cannot move a gaussian that is in the wrong place, and off the recorded path that is
what streaks and smear are. `scripts/splat.sh build NAME --refine` (or `refine.enabled`
in `configs/splat.yaml`) adds a stage between training and Clean (`splat/refine.py`):
render 160 views a step off the path (a keyframe moved up to 40 cm sideways, turned up
to 25 degrees, tilted down up to 20), have [Fixer](https://github.com/nv-tlabs/Fixer)
repaint them, keep the 70% it changed least, and train 5,000 more steps on the real
keyframes plus those views at half weight.

| | seh6040_4, 2026-12-06 |
|---|---|
| Fixer on a view that is mostly right | floaters and streaks gone, edges straightened |
| Fixer on a view that is garbage | invention (shelving became grey mush): why the most-changed 30% are dropped |
| After training them in | fewer streaks, smoother walls off the path; clutter seen from one side stays clutter |
| A second round | little more |
| Cost | 0.5 to 0.7 dB on the real keyframes (27.6 to 27.0 with pose correction): part of the picture is now painted, not seen |

Fixer does not fit beside training on the workstation's 8 GB card, so it runs on another
machine, by default the Jetson Thor over Tailscale SSH (`scripts/fixer.sh`,
`SORTBOTS_FIXER_HOST`). Set it up once from the workstation with `scripts/fixer.sh
install` (~10 GB in `~/sortbots-fixer` on that host; `scripts/fixer.sh status` checks
it). It is not NVIDIA's container, which needs an NGC login: it reuses an image the
Thor already has and keeps Fixer's dependencies in that one directory. Weights are
under the NVIDIA Open Model License. If the host is off or the step fails, the job
still finishes with the splat as trained, and the job log says so. The drop model is
built before any of this and never sees a painted pixel.

**Fill (optional): NVIDIA GEN3C.** The head camera is level and at one height, so a table
is only ever seen from the aisle, at eye level. From above or from its far side the splat
is smear, Clean can only hide it, and Refine only repaints views a step off the path.
`scripts/splat.sh build NAME --fill` (or `fill.enabled`) adds a last stage (`splat/fill.py`)
that puts something there: [GEN3C](https://github.com/nv-tlabs/GEN3C), a video diffusion
model, is given a camera path that starts on a real keyframe (its photo is the first
frame), backs off, climbs 2.6 m and swings 35 degrees round what the keyframe was looking
at, with the cleaned splat rendered along it as "what is known". It paints the 121 frames;
the splat is then trained on them beside the real keyframes, and cleaned again. Which
keyframes start a clip is planned from the drop model: the things standing on the floor,
each looked at from as many quarters of the compass as a path can reach, up to
`fill.max_clips`.

| | |
|---|---|
| From where a clip looked | a table goes from smear to a flat top with separate chairs round it; desks along a wall become legible (seh6040_4, 2026-12-07) |
| From where none did | unchanged |
| Time | ~26 min a clip on the Jetson Thor, 12 clips by default: an overnight job, and the worker's queue waits behind it |
| The whole room | 12 clips, 5 h 30 min: the middle of the room (its table, the desk rows round it) is sharper, the far walls are as they were. 26.96 to 27.09 dB on the real keyframes (seh6040_4, 2026-12-09) |
| Cost | ~0.3 dB on the real keyframes after two clips (26.96 to 26.70) |
| What it is | a guess. A painted wall or door was never measured. It is in the splat only: the drop model, its surfaces and every click stay on measured depth |

The fill changes only what the robot saw from close by: the floor cells that
`fill.close_views` (5) keyframes measured within `fill.close_m` (2 m), about 65 m2 of
seh6040_4. A painted pixel counts only there and inside the splat's own outline in that
view, and outside those cells the gaussians are put back as they were trained. Without
that the clutter along the far walls, seen from across the room and spikes in the splat,
came out bigger and spikier than before the fill: the video model paints what it is shown
solid, past the walls it makes things up, and 30,000 more steps sharpen spikes by
themselves (2026-12-09, three runs).

Clean treats a filled job a little differently: the painted views count as cameras when
it works out which side a gaussian was seen from (or it would hide the fill again), and
`clean.fill_margin_m` (0.30) replaces `margin_m` for how far from a measured cube a
gaussian may be, so the back of a thing measured from the front stays and a wall painted
where no depth ever was still goes. The trained model is kept as `model.prefill.ply` /
`.splat` in the job; copying both back over `model.ply` / `model.splat` and running
`scripts/splat.sh clean NAME` undoes the fill.

**The worker on the Jetson Thor (2026-12-12).** The team's worker runs on the Thor, not the
workstation, GPU stages included. Its system python builds the voxel models; training,
refine, fill and the masks run in the container Fixer and GEN3C already use there
(`SORTBOTS_SPLAT_GPU_PYTHON=scripts/splat_gpu.sh`, which says what has to be where: the
checkout and `SORTBOTS_SPLAT_DIR` both under `~/sortbots-fixer`, the mask models in the
checkout's `models/`). Inside that container GEN3C is run in place
(`SORTBOTS_FIXER_HOST=local`), with no SSH and no copy.

GEN3C runs where Fixer does (`SORTBOTS_FIXER_HOST`, same directory and container). Set
it up once from the workstation with `scripts/gen3c.sh install` (~31 GB there, no login;
`scripts/gen3c.sh status` checks it). It needs ~47 GB of memory for a clip, one clip at
a time. A clip that fails (the host is off, SSH wants re-authenticating) is skipped and the
rest go on; a job whose fill fails keeps the splat it had. Clips already painted are kept
in the job's `fill/`, so a run that was stopped picks up where it was:
`scripts/splat.sh fill NAME --dataset DIR` runs the stage by hand on the newest job, for
which the job's keyframe set must still exist (`worker.keep_dataset`; the worker deletes
it otherwise, which is why the usual way in is `build --fill`).

```bash
/usr/bin/python3 -m pytest tests/splat_*_test.py   # extract, realign, dataset, convert, worker, drop model, clean, refine, fill (no GPU)
node webui/tests/droppoint_test.mjs                 # Reconstruction mode in headless Chrome
```

### Masking what moves: chairs, people, carts

A splat is trained as if the room stood still, so a chair that was pushed in between two
passes is painted in both places. With `scripts/splat.sh build NAME --mask` (one job) or
`mask.enabled: true` in `configs/splat.yaml` (every job) the
worker first runs the robot's detector and SAM (`nodes/dynamic_segment.py`, YOLO-World +
NanoSAM, no training of our own) over every keyframe and writes a mask beside it
(`splat/movers.py`). After that:

- the trainer and refine take no colour and no depth loss on a masked pixel;
- the drop model drops the masked depth, so a chair seat is not offered as a drop point,
  and Clean, which keeps a gaussian only near a cube, removes what is left of the chair.

Every class in `mask.classes` is masked on sight, moving or not (person, forklift, pallet
jack, robot, cart, trolley, chair). Boxes, pallets and bins are left in: they are the stock.
This is separate from the robot's own masking (`docs/mapping-movers.md`), which strips
depth from what RTAB-Map maps and still maps chairs.

It needs, on the workstation: `models/yolo_world.onnx` exported with `chair` in its
vocabulary (`scripts/dynamic_seg_models.sh export`), NanoSAM's two ONNX files (`sam`), and
`onnxruntime` + `opencv-python-headless` in the splat env (in `requirements-splat.txt`
since 2026-12-07; an older env needs `scripts/install_splat.sh` again). If any is missing
the job log says so and the build goes on unmasked.

The detector misses a chair in some keyframes, and those few views paint it back: the
first masked build of seh6040_4 still had nearly every chair. So the masks are then made
to agree in 3D (`movers.vote`): a 5 cm cube masked in a quarter of the keyframes that saw
it is masked in all of them.

Run on seh6040_4, 2026-12-07 (`scripts/splat.sh build seh6040_4 --mask`, about 4 minutes
more than an unmasked build, on CPU): 407 of 419 keyframes masked, 46 of them only by the
vote, and the chairs and the person at the desk are gone from the splat. What it costs,
and why it is still off by default:

- where a chair stood nothing was ever asked to explain the spot. The trainer now ends by
  removing every gaussian that only ever showed where keyframes are masked
  (`train.mask_prune`; 29,942 on this map), which took out the loose white, pink and red
  blobs the first try left on the floor. A few small ones remain;
- desk edges and legs right behind a chair are rougher, they were seen less;
- the main bench's drop surface came out smaller (1.97 m2, from 5.11 unmasked);
- PSNR reads higher (29.6) only because masked pixels count as perfect.

`python3 splat/movers.py DATASET_DIR` writes the masks for one keyframe set.

### Hide chairs: a toggle, not a rebuild

Masking takes chairs out for good. `scripts/splat.sh build NAME --hide` (one job) or
`hide.enabled: true` (every job) trains the splat with the chairs in, and labels which
gaussians are one (`splat/hide.py`). The Splat view (removed from the page 2026-12-12) then showed a **Hide chairs** button
beside Clean / Raw: pressed, every chair is left out of the picture; pressed again, they
are back. Nothing is downloaded or rebuilt either way, and the choice is kept across
splats and reloads.

The labels come from the same detector, SAM and 3D vote as the masks: a 5 cm cube that
was inside a chair's mask in a quarter of the keyframes that saw it is a chair
(`classes.bin` in the job), and a gaussian within 7.5 cm of such a cube takes the class
(`model.labels`, `model.clean.labels`: one byte per gaussian). They hang on position
alone, so Clean and Fill write them again whenever they rewrite a splat, without the
keyframes. `hide.classes` lists what gets a button (`[chair]`); a class that is also
masked in the same build has nothing left to hide.

Run on seh6040_4, 2026-12-08 (`python3 splat/hide.py JOB --dataset DIR` on a copy of the
unmasked job, 3 min 20 s on CPU): 817 chair detections, 69,062 cubes, 194,783 of the
572,729 cleaned gaussians labelled. Hidden, the chairs are gone and the desks, floor and
walls stay. What is left: a hole or a dark smudge in the floor where a chair stood (no
camera saw under it), a few yellow specks, and rougher desk edges behind them.

It needs the same models and packages as masking. If they are missing the job log says
so and the splat has no button.

### Reconstruction: a clean 3D model to click a drop on

3D cloud → **Reconstruction** (`webui/operator_droppoint.js`; "Drop point" until 2026-12-12,
and still `drop` in job kinds, file names and `?recon=drop`). The splat is for looking at, not
for pointing into: wherever the head camera never looked it is fog, so zoomed out you see
mostly floaters, and a gaussian has no surface for a click to land on. Reconstruction shows a
model the same worker builds from the same keyframes (`splat/dropmodel.py`), with every
source of that fog removed:

| Filter | Removes |
|---|---|
| depth 0.3 to 5 m | the noisiest D435 depth (not 3 m: a level head camera first sees the floor ~3.1 m out) |
| second-difference edge test | "flying pixels" strung between a near and a far surface |
| seen from 3+ keyframes (4 cm cubes) | one frame's noise; a real surface is in every frame that looks at it |
| seen from 6+ keyframes above the floor (`min_views_above`) | an object's halo: the same chair where a second lap put it, a few cm over. The floor keeps 3: it is seen from far off by few, and thinning it leaves holes where a waypoint goes. Clean still uses the wider set (`drop.wide.bin`) |
| floor to 2.4 m above it | the roof, and anything under the floor |
| clusters under 40 cubes | floaters the rest let through |

The camera is held to the model (the orbit point stays over its floor plan, it stays above
the floor, it zooms out no further than the whole map), so there is nothing noisy to zoom
out to. The flat tops a package can sit on (0.3 to 1.6 m up, 0.12 m² or more, standing on
legs or sides) are highlighted. They are found one 6 cm height band at a time, so a bench
with monitors and boxes on it is still one top (the free part of it); two tops over the
same spot within 30 cm of height count as one, the bigger; a top must survive losing
12 cm off every edge (it then takes back the flat cells within 24 cm of what survived, `regrow_m`, also through flat cells up to 6 cm above or below its band, `regrow_tol`, since one table is not one height across a map, and never a cell with something standing on it: the test decides whether there is a top, not its outline); and only the 40 biggest are offered (`drop:` in `configs/splat.yaml`). On a real map only the benches are: tops within 8 cm of the room's table height, the height that holds the most top area (`reconstruction.real.drop.table_band_m`; boxes, cabinets, ledges and shelf tops are left out, and sim keeps every top). Tops are looked for on cubes of at least 4 cm (`surface_m`) made of whole model cubes, so a model built finer than that for its looks keeps its tops: at 3 cm the cubes alone marked about half the table area. A top's `z` is the height most keyframes measured it at, not the top of its cube layer (that floated the highlight 2 to 4 cm over the table the splat draws). Select the robot, click a top, confirm: the same drop task as
the map's Drop tool (below), `{"drop": {"x", "y", "cls", "z", "height", "surface"}}`;
task_manager uses `x, y, cls`. A click off every top does nothing.

The view draws the cubes themselves: the model a drop is checked against. (Until
2026-12-12 the map's splat could be drawn behind them as the picture.) A splat job still
rebuilds its model from the cameras training corrected, and a drop job borrows the cameras
of the map's newest splat (`drop.splat_poses`; `drop.json` says whose in `poses`).

The model comes from a `kind: "drop"` job: **Build** in the Reconstruction bar, or
`curl -X POST -d '{"map": "NAME", "kind": "drop"}' http://<workstation>:8082/api/jobs`. No
GPU, no Isaac wait. A splat job builds one too (`configs/splat.yaml` `drop.with_splat`).
`?recon=drop` opens straight into this mode.

**Which map.** The list in the bar is one entry a map: its newest model. A rebuild replaces
the entry, so to compare two cube sizes look before and after. On a real console it holds
only the maps named in `configs/splat.yaml` `reconstruction.real.maps` (seh3040, seh5040,
seh6040_4: not the sim warehouses or the earlier takes of a room), and Build offers the
same ones. The view opens on `?drop_map=NAME`, else the map starred in this browser (the ☆
beside the list: press it on the map you want at startup, again to clear), else the map
last looked at, else `reconstruction.real.default`. A run started on a saved map still
switches the view to that map once.

**Voxel** in the bar is the cube size, 1 to 8 cm. Bigger than the model was built at, the
view redraws at once: the cubes are merged in the page (`regrid`), nothing is rebuilt and
the tops stay the build's. Smaller, the value turns amber and says Build: a finer model
has to be cut again from the keyframes' depth on the worker (a job's `voxel_m`, over
`drop.voxel_m`, 4 cm by default). Smaller cubes make a table edge a finer staircase, not a
straight line, at about four times the cubes for half the size; under the depth camera's
error (a few cm at 3 to 5 m) the far surfaces go speckled. Each model in the list shows the
size it was built at.

**Measured** (RTX 4070 Laptop, 2026-12-03): `warehouse`, 1,160 keyframes: 17 s for the model
(65 s for the job with extraction), 476 k voxels (4.8 MB), 93 surfaces at the shelf levels
(0.20, 0.64, 0.96, 1.08 m ...). `fleet_warehouse_test`: 1.3 s, 71 k voxels, 11 surfaces. The
`support` rule exists because `warehouse` (two sessions) holds its floor twice, the second
copy 0.16 m up: an 8.9 m² "surface" standing on nothing. Not yet run on a real robot's map.
