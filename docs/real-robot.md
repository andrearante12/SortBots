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
defaults). Scenario `real_tasks_cpu` brings back the earlier setup, with CPU odometry
(`rgbd_odometry`) and the detector off, for comparison or as a fallback. If the host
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

**Next hardware steps:**

- Wheel odometry from the base driver (`odom`): the base drives open-loop today, and
  Nav2's odometry is RTAB-Map's visual odometry alone.
- An MPU6050 driver feeding `imu_filter_madgwick`.
- cuVSLAM on the D435: the default, but benched offline only (above). Compare against `real_tasks_cpu`.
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

The operator view's **3D cloud** view has a **Splat** mode (`webui/operator_splat.js`): a
photoreal Gaussian splat of a saved map, next to the live point cloud. It is trained after
the run, **on a workstation GPU only, never the Jetson**, by the splat worker
(`splat/worker.py`, :8082). The pipeline: the map's RTAB-Map DB becomes keyframes + poses
(`splat/extract.py`), gsplat trains, and the result is anchored into the fleet `map` frame.

```bash
scripts/install_splat.sh [--check]     # once: conda env `splat`, or a uv venv where there is no conda
scripts/splat.sh serve                 # worker on :8082
scripts/sim_ctl.sh stop --save-map NAME --splat                     # sim
scripts/splat.sh build NAME --from http://jetson-orin.<tailnet>:8081 --wait   # real robot's map
scripts/splat.sh status | log JOB
```

Or from the GUI: 3D cloud → **Splat**, pick a saved map, **Build**. Progress shows in the
bar and the splat loads when it's done. `?recon=splat` opens straight into that mode.
The "waiting for the robots" card is hidden in splat mode: a saved map needs no robot online.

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

**The real robot.** Save the map on the Jetson as usual. Open the Jetson's operator view
from the machine running the worker: `worker_url: http://localhost:8082` then reaches it,
and **Build** sends the Jetson's address as the source, so the worker pulls the DB over
the tailnet (`GET /api/maps/<name>/db`, sha256-checked). From any other browser, set
`?splat_worker=http://<workstation>:8082` or `worker_url`. The worker answers Chrome's
private-network preflight, which a Jetson-origin page calling `localhost` needs.

**Measured** (RTX 4070 Laptop, 2026-11-17): `fleet_warehouse_test`, 79 keyframes, 3 s
extract + 186 s training (15k steps), 1.42 M gaussians, 29.1 dB on the training views,
45 MB `.splat`. Earlier: the 1,157-keyframe `warehouse`, about 4 min and 42 MB. Jobs wait
while Isaac holds the GPU. Output goes to `~/.cache/sortbots/splats/`.

```bash
/usr/bin/python3 -m pytest tests/splat_*_test.py   # extract, dataset, convert, worker (no GPU)
node webui/tests/splat_test.mjs                     # renderer + Splat mode in headless Chrome
```
