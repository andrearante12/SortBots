#!/usr/bin/env bash
# SortBots real-robot pipeline launcher — run_demo.sh's counterpart on the
# Jetson. Brings up, in one `ros2 launch` (sortbots_bringup.launch.py
# platform:=real):
#   * the RealSense D435 driver, remapped onto the sim's camera topics
#     (launch/sortbots_realsense.launch.py)
#   * RTAB-Map with visual odometry (no base/IMU yet) + the depth filter,
#     map_merge, fleet_radio and the recon-cloud relays — the same graph the
#     dashboard reads in sim
#
# Runs INSIDE docker/jetson's container (scripts/jetson.sh console starts the
# dashboard console there; the Scenarios tab then runs this for you).
#
# Usage:
#   scripts/run_robot.sh [--robot-id robot_0] [--localize | --resume]
#                        [--map PATH] [--keep-console] [--slam-role all|robot]
#                        [--recon-source cloud_map|octomap] [--dynamic-seg off|model|query] [--seg-policy open|strict]
#                        [--odometry rtabmap|cuvslam] [--camera-fps 15|30] [--fleet] [--fleet-tasks] [--lean]
#                        [--sensors camera|color|none] [--mono-map]
#   scripts/run_robot.sh stop [--keep-console]
#
# Map lifecycle is the same three modes as run_demo.sh: default = fresh map,
# --resume = keep mapping into the existing DB, --localize = read-only. --map
# into maps/ is loaded by COPY (scripts/_map_db.sh). Save with the dashboard's
# map-save button or `scripts/maps.sh save NAME` while this is up.
#
# --slam-role robot keeps only odometry, the live obstacle cloud and a ~2 Hz
# compressed keyframe stream here; RTAB-Map mapping runs on the workstation
# (launch/sortbots_slam_workstation.launch.py, tasks/slam_offload.md@6501799). The
# default `all` maps on the Jetson as before, at lower CPU priority.
#
# --dynamic-seg model keeps people and carts out of the map: the depth filter
# runs (it is otherwise off on hardware) and nodes/dynamic_segment.py masks
# what it finds with the TensorRT engines under models/ (docs/mapping-movers.md).
#
# --odometry cuvslam tracks the camera on the GPU instead of rgbd_odometry on the CPU:
# nodes/gpu_odometry.py here, the tracker in scripts/cuvslam_server.py on the Jetson HOST
# (scripts/jetson.sh vo start; `jetson.sh console` starts it). Same /odom, TF and services.
#
# --camera-fps 30 runs the D435 at 30 fps instead of d435_real.yaml's 15: half the turn
# between frames for odometry and loop matching, twice the bag. Only with the CPU to spare
# (nav and the segmenter off): real_map_record.
#
# --lean gives the CPU to SLAM: none of the page-only nodes (depth colours, keypoints,
# obstacle boxes, the 3D cloud) and no task_manager; with --nav, Nav2 and the explorer stay.
# For mapping runs (real_map_lite, real_explore, real_map_record).
#
# --nav adds Nav2, the explorer and task_manager (configs/nav2_real.yaml,
# explorer_real.yaml): the operator view's Explore button, click-to-go and the Tasks
# pane's point-to-point tasks then work as in the sim. Off by default: Nav2 is real CPU
# on the Orin next to RTAB-Map, and the Jetson has browned out under load. task_manager
# rides on --nav because without Nav2 every task it took would just fail; on the robot
# its tasks are nav-only (pickup/dropoff dwell, or goto). Never started: magnet_pick
# (the arm's pick is nodes/arm_driver.py's).
# --fleet starts nodes/fleet_radio.py, this robot's mesh heartbeat, for when it has peers.
# nodes/base_driver.py drives the wheels from /<id>/cmd_vel (the drive pad, or Nav2),
# capped at configs/drive_base.yaml's ros.speed_level and latched by /<id>/estop.
# --fleet-tasks starts nodes/fleet_tasks.py without --nav, so the robot bids in the
# fleet auction and the gateway's board shows what it wins, but nothing drives a won
# task (it stays claimed until cancelled on the board). With --nav it already runs
# beside task_manager, which drives the task (2026-11-28, docs/commsim.md "Demo").
# --sensors none is the support robot's camera-less stack (configs/robots.yaml role:
# support, 2026-12-03): launch/sortbots_support.launch.py instead of the bringup, so no
# RealSense, RTAB-Map, map or Nav2; the base driver, its wheel odometry as the pose, and
# --fleet / --fleet-tasks. --nav, --localize, --resume and --map make no sense there and
# are refused. --sensors color is the same plus its CSI colour camera (nodes/csi_camera.py,
# reading the host's `scripts/jetson.sh cam` stream) on /<id>/camera/rgb: a drive view.
# --mono-map (with --sensors color) maps from that camera: estimated depth (nodes/mono_depth.py,
# the host's engine server) into RTAB-Map, motion from the wheels; a fresh map every run.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
BRINGUP_LOG="/tmp/sortbots_robot_bringup.log"
DASHBOARD_PORT=8081

# Same split as run_demo.sh: the console stack (owned by run_console.sh) is
# spared under --keep-console.
CONSOLE_PATTERNS=(rosbridge_websocket web_video_server "webui/serve.py" \
                  webui_url.py web_video_watchdog.sh)
# EVERY process the real bringup starts must appear here — one survivor keeps
# the whole `ros2 launch` parent alive into the next run (see run_demo.sh's
# PIPELINE_PATTERNS for the incident). realsense2_camera_node matters most: a
# leftover one keeps the D435 claimed and the next run's driver can't open it.
PIPELINE_PATTERNS=(realsense2_camera_node rtabmap_slam rgbd_odometry gpu_odometry.py rtabmap_viz \
                   rtabmap_util point_cloud_xyzrgb rviz2 \
                   controller_server planner_server smoother_server behavior_server \
                   bt_navigator waypoint_follower velocity_smoother lifecycle_manager \
                   collision_monitor component_container \
                   task_manager.py zone_survey.py scripted_pick.py magnet_pick.py explorer.py \
                   rtabmap_cloud_pump.py recon_cloud_relay.py \
                   map_merge.py static_transform_publisher \
                   fleet_radio.py fleet_tasks.py dynamic_obstacle_filter.py dynamic_segment.py recon_cloud_merge.py \
                   depth_colorizer.py feature_overlay.py obstacle_cloud.py \
                   obstacle_detector.py package_detector.py map_handoff.py rtabmap_sync \
                   base_driver.py arm_driver.py csi_camera.py mono_depth.py static_tf.py recon_cloud_merge.py \
                   sortbots_bringup.launch.py sortbots_support.launch.py)
KEEP_CONSOLE=false

stop_pipeline() {
  if [[ "$KEEP_CONSOLE" == "true" ]]; then
    echo "[run_robot] stopping any running pipeline (keeping the dashboard console)..."
  else
    echo "[run_robot] stopping any running pipeline..."
  fi
  # SIGINT the launch first: rtabmap only flushes its database on a clean
  # shutdown, and on the robot there is no sim to re-run the session from.
  pkill -INT -f "sortbots_bringup.launch.py" 2>/dev/null || true
  sleep 3
  PATTERNS=("${PIPELINE_PATTERNS[@]}")
  [[ "$KEEP_CONSOLE" == "true" ]] || PATTERNS+=("${CONSOLE_PATTERNS[@]}")
  for p in "${PATTERNS[@]}"; do
    pkill -9 -f "$p" 2>/dev/null || true
  done
  sleep 1
  # An STS3215 keeps its last speed: a base_driver that only died to the -9 above
  # (it releases the wheels on SIGINT, but a hung one wouldn't) leaves the base
  # rolling. Zero the wheels now that nothing holds their board. Skips a board
  # the Robot view's drive bridge holds; that one has its own watchdog.
  python3 "$REPO_ROOT/nodes/base_driver.py" --stop 2>&1 | sed 's/^/  /' || true
  # SIGKILLed Fast DDS participants never unlink their shared-memory segments
  # (16 MB each with configs/dds/fastdds_large_shm.xml), and /dev/shm is RAM —
  # the Orin's 8 GB, shared with the GPU. On the bench, 1,058 leaked segments
  # held 5.2 GB after ~30 runs (2026-10-09). `shm clean` removes only segments
  # no live process holds, so the dashboard console's own are safe.
  bash -c "source '$ROS_SETUP'; fastdds shm clean" >/dev/null 2>&1 || true
}

if [[ "${1:-}" == "stop" ]]; then
  [[ "${2:-}" == "--keep-console" ]] && KEEP_CONSOLE=true
  stop_pipeline
  echo "[run_robot] stopped."
  exit 0
fi

ROBOT_ID=robot_0; LOCALIZE=false; RESUME=false; MAP_DB=""; SLAM_ROLE=all; NAV=false; FLEET_TASKS=""
DYNAMIC_SEG=off; SEG_POLICY=open; RECON_SOURCE=cloud_map; FLEET=false; ODOMETRY=rtabmap; SENSORS=camera
MONO_MAP=false; CAMERA_FPS=""
LEAN=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot-id) ROBOT_ID="$2"; shift 2;;
    --localize) LOCALIZE=true; shift;;
    --resume)   RESUME=true; shift;;
    --map)      MAP_DB="$2"; shift 2;;
    --keep-console) KEEP_CONSOLE=true; shift;;
    --slam-role) SLAM_ROLE="$2"; shift 2;;
    # oracle is the simulator's ground truth; there is none on hardware.
    --dynamic-seg) [[ "$2" =~ ^(off|model|query)$ ]] || { echo "[run_robot] --dynamic-seg is off, model or query, not: $2"; exit 2; }
                DYNAMIC_SEG="$2"; shift 2;;
    --seg-policy) [[ "$2" =~ ^(open|strict)$ ]] || { echo "[run_robot] --seg-policy is open or strict, not: $2"; exit 2; }
                SEG_POLICY="$2"; shift 2;;
    --recon-source) [[ "$2" =~ ^(cloud_map|octomap)$ ]] || { echo "[run_robot] --recon-source is cloud_map or octomap, not: $2"; exit 2; }
                RECON_SOURCE="$2"; shift 2;;
    --odometry) [[ "$2" =~ ^(rtabmap|cuvslam)$ ]] || { echo "[run_robot] --odometry is rtabmap or cuvslam, not: $2"; exit 2; }
                ODOMETRY="$2"; shift 2;;
    --camera-fps) [[ "$2" =~ ^(15|30)$ ]] || { echo "[run_robot] --camera-fps is 15 or 30, not: $2"; exit 2; }
                CAMERA_FPS="$2"; shift 2;;
    --nav)      NAV=true; shift;;
    --lean)     LEAN=true; shift;;
    --fleet)    FLEET=true; shift;;
    --fleet-tasks) FLEET_TASKS=true; shift;;
    --mono-map) MONO_MAP=true; shift;;
    --sensors) [[ "$2" =~ ^(camera|color|none)$ ]] || { echo "[run_robot] --sensors is camera, color or none, not: $2"; exit 2; }
                SENSORS="$2"; shift 2;;
    -h|--help) sed -n '2,69p' "$0" | sed 's/^# \{0,1\}//'; exit 0;;
    *) echo "[run_robot] unknown arg: $1"; exit 2;;
  esac
done

if [[ "$SLAM_ROLE" != "all" && "$SLAM_ROLE" != "robot" ]]; then
  echo "ERROR: --slam-role must be all or robot (got '$SLAM_ROLE')."
  exit 2
fi

if [[ "$LOCALIZE" == "true" && "$RESUME" == "true" ]]; then
  echo "ERROR: --localize and --resume are mutually exclusive (read-only vs. keep-mapping)."
  exit 2
fi

if ! [[ -f "$ROS_SETUP" ]]; then
  echo "ERROR: $ROS_SETUP not found — run this inside the robot container"
  echo "       (scripts/jetson.sh console / shell), not on the Jetson host."
  exit 1
fi

if [[ "$SENSORS" != "camera" ]]; then
  if [[ "$NAV" == "true" || "$LOCALIZE" == "true" || "$RESUME" == "true" || -n "$MAP_DB" ]]; then
    echo "ERROR: --sensors $SENSORS has no depth camera, so no map and no Nav2: drop --nav/--localize/--resume/--map."
    exit 2
  fi
  stop_pipeline
  ROS_ENV="source '$ROS_SETUP'; \
    export PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin':\"\$PATH\"; \
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0; \
    export FASTRTPS_DEFAULT_PROFILES_FILE='$REPO_ROOT/configs/dds/fastdds_large_shm.xml'"
  FT=false; [[ "$FLEET_TASKS" == "true" ]] && FT=true
  CAM=false; [[ "$SENSORS" == "color" ]] && CAM=true
  if [[ "$MONO_MAP" == "true" && "$CAM" != "true" ]]; then
    echo "ERROR: --mono-map maps from the colour camera: it needs --sensors color."
    exit 2
  fi
  if [[ "$MONO_MAP" == "true" ]] && ! (exec 3<>/dev/tcp/127.0.0.1/7311) 2>/dev/null; then
    echo "[run_robot] WARNING: --mono-map but no engine server on 127.0.0.1:7311 (the depth model);"
    echo "            on the HOST: scripts/dynamic_seg_models.sh engines, then scripts/jetson.sh seg start"
  fi
  if [[ "$CAM" == "true" ]] && ! (exec 3<>/dev/tcp/127.0.0.1/7330) 2>/dev/null; then
    echo "[run_robot] WARNING: --sensors color but no camera stream on 127.0.0.1:7330;"
    echo "            start it on the HOST: scripts/jetson.sh cam start (csi_camera.py keeps retrying)"
  fi
  # "launching RTAB-Map" is the phase line webui/session.py's PHASE_PATTERNS knows for
  # "starting the ROS 2 stack"; kept word for word so the Scenarios tab follows this too.
  echo "[run_robot] launching RTAB-Map-free support stack for $ROBOT_ID ($( [[ "$CAM" == "true" ]] && echo "colour camera, no depth" || echo "no camera" ))..."
  setsid bash -c "$ROS_ENV; \
    exec ros2 launch '$REPO_ROOT/launch/sortbots_support.launch.py' \
         robot_id:=$ROBOT_ID fleet_radio:=$FLEET fleet_tasks:=$FT camera:=$CAM mapping:=$MONO_MAP" \
    >"$BRINGUP_LOG" 2>&1 &
  # The base driver's first status means the stack is up; its board may still be booting
  # (opening the port resets the ESP32), which the operator view shows from base_status.
  if bash -c "$ROS_ENV; timeout 30 ros2 topic echo --once /$ROBOT_ID/base_status std_msgs/msg/String" \
       >/dev/null 2>&1; then
    echo "[run_robot] base driver publishing on /$ROBOT_ID/base_status."
  else
    echo "[run_robot] WARNING: no /$ROBOT_ID/base_status after 30 s — continuing;"
    echo "            see $BRINGUP_LOG for base_driver's output."
  fi
  echo "[run_robot] ROS 2 stack up (see $BRINGUP_LOG)."
  cat <<EOF

============================================================
  SortBots robot is UP  ($ROBOT_ID, support: $( [[ "$CAM" == "true" ]] && echo "colour camera, no depth" || echo "no camera" ))
    * Drive pad      : /$ROBOT_ID/cmd_vel -> the UGV base (no strafe)
    * Pose           : wheel odometry, heading from the IMU $( [[ "$MONO_MAP" == "true" ]] && echo "+ RTAB-Map loop closures" || echo "(no map: it drifts)" )
    * Map            : $( [[ "$MONO_MAP" == "true" ]] && echo "RTAB-Map on estimated depth (mono_depth), fresh into ~/.ros/sortbots_$ROBOT_ID.db" || echo "none" )
    * Fleet          : $( [[ "$FT" == "true" ]] && echo "heartbeat + task auction (nothing drives a won task)" || { [[ "$FLEET" == "true" ]] && echo "heartbeat only" || echo "off"; } )
  Log  : $BRINGUP_LOG
  Stop : scripts/run_robot.sh stop
============================================================
EOF
  exit 0
fi

source "$SCRIPT_DIR/_map_db.sh"
prepare_map_db "[run_robot]" || exit $?

# Fail fast and legibly on the commonest hardware problem. The driver would
# otherwise sit in wait_for_device forever and the tab would say "starting".
if ! lsusb 2>/dev/null | grep -qi "8086:0b07"; then
  echo "ERROR: no RealSense D435 (8086:0b07) on USB — check the cable, and that"
  echo "       the container was started by scripts/jetson.sh (USB passthrough)."
  exit 1
fi

# The GPU tracker is a host process the container can't start (scripts/jetson.sh vo start).
# cuvslam is the operator view's default (webui/session.py REAL_RUN_DEFAULTS), so a server that
# isn't up must not leave the robot without odometry: fall back to rgbd_odometry on the CPU.
if [[ "$ODOMETRY" == "cuvslam" ]] && ! (exec 3<>/dev/tcp/127.0.0.1/7312) 2>/dev/null; then
  echo "[run_robot] WARNING: --odometry cuvslam but no cuvslam_server on 127.0.0.1:7312;"
  echo "            falling back to rgbd_odometry (CPU). For the GPU: scripts/jetson.sh vo start on the HOST"
  ODOMETRY=rtabmap
fi

stop_pipeline

# The "[run_robot] ..." progress lines below are parsed by webui/session.py
# (PHASE_PATTERNS) to drive the Scenarios tab's phase readout. Reword them
# freely, but update that table in the same commit.
DELETE_DB_ON_START=true
if [[ "$LOCALIZE" == "true" ]]; then
  echo "[run_robot] LOCALIZATION mode — reusing the map at $MAP_DB (not modified)."
elif [[ "$RESUME" == "true" ]]; then
  DELETE_DB_ON_START=false
  echo "[run_robot] RESUME mapping — extending the existing map at $MAP_DB."
else
  echo "[run_robot] MAPPING mode — building a fresh map into $MAP_DB."
fi

WEBUI=true; [[ "$KEEP_CONSOLE" == "true" ]] && WEBUI=false
ROS_ENV="source '$ROS_SETUP'; \
  export PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin':\"\$PATH\"; \
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0; \
  export FASTRTPS_DEFAULT_PROFILES_FILE='$REPO_ROOT/configs/dds/fastdds_large_shm.xml'"
# ^ Fast DDS's default 512 KB shared-memory segment is smaller than one D435
#   frame (1.2 MB), so every image fell back to fragmented UDP. On the bench
#   (tasks/slam_offload.md@6501799) that delivered 1.6 Hz of 11.7 Hz published, and
#   odometry processed 23 of 832 frames. Unset it to compare.

# Only with --fleet-tasks: left unset, the launch starts fleet_tasks with
# task_manager (--nav). Passing fleet_tasks:=false by default switched the
# auction off under --nav (found merging main, 2026-11-28).
FLEET_ARG=""
[[ -n "$FLEET_TASKS" ]] && FLEET_ARG="fleet_tasks:=$FLEET_TASKS"
# Only when asked: an empty `camera_fps:=` is a malformed launch argument, and ros2 launch
# refused the whole bringup over it (2026-12-07).
CAMERA_FPS_ARG=""
[[ -n "$CAMERA_FPS" ]] && CAMERA_FPS_ARG="camera_fps:=$CAMERA_FPS"
# A lean run explores and maps; it queues no tasks, so task_manager (and the fleet auction and
# zone survey that ride on it) stay off even with --nav.
TASK_MANAGER=$NAV
[[ "$LEAN" == "true" ]] && TASK_MANAGER=false

echo "[run_robot] launching RTAB-Map + RealSense D435 for $ROBOT_ID..."
# use_sim_time:=false — there is no /clock on hardware, and with it true every
# node's clock would sit at zero waiting for one.
setsid bash -c "$ROS_ENV; \
  exec ros2 launch '$REPO_ROOT/launch/sortbots_bringup.launch.py' \
       platform:=real robot_id:=$ROBOT_ID robot_ids:=$ROBOT_ID \
       use_sim_time:=false rviz:=false \
       nav2:=$NAV task_manager:=$TASK_MANAGER scripted_pick:=false explore:=$NAV explore_autostart:=false $FLEET_ARG \
       webui:=$WEBUI dashboard_port:=$DASHBOARD_PORT \
       localization:=$LOCALIZE database_path:='$MAP_DB' \
       delete_db_on_start:=$DELETE_DB_ON_START slam_role:=$SLAM_ROLE \
       dynamic_seg:=$DYNAMIC_SEG seg_policy:=$SEG_POLICY recon_source:=$RECON_SOURCE \
       fleet_radio:=$FLEET odometry:=$ODOMETRY lean:=$LEAN $CAMERA_FPS_ARG" \
  >"$BRINGUP_LOG" 2>&1 &

# Wait for the camera for real rather than sleeping a fixed time: the D435
# takes a few seconds to enumerate and occasionally resets once on open. The
# message type is REQUIRED here: without it `ros2 topic echo` can't resolve a
# topic nobody publishes yet and exits at once ("could not determine the
# type"), so this reported a timeout while the camera came up 2 s later
# (seen live 2026-09-28).
if bash -c "$ROS_ENV; timeout 60 ros2 topic echo --once \
     /$ROBOT_ID/camera/camera_info sensor_msgs/msg/CameraInfo" >/dev/null 2>&1; then
  echo "[run_robot] camera publishing on /$ROBOT_ID/camera/*."
else
  echo "[run_robot] WARNING: no /$ROBOT_ID/camera/camera_info after 60 s — continuing;"
  echo "            see $BRINGUP_LOG for the realsense driver's output."
fi
echo "[run_robot] ROS 2 stack up (see $BRINGUP_LOG)."

python3 "$REPO_ROOT/scripts/webui_url.py" --port "$DASHBOARD_PORT" 2>/dev/null || \
  echo "[run_robot] dashboard: http://localhost:$DASHBOARD_PORT/"

cat <<EOF

============================================================
  SortBots robot is UP  ($ROBOT_ID, RealSense D435)
    * Web dashboard : http://localhost:$DASHBOARD_PORT/  (or the tailnet URL above)
        - head camera, live SLAM map, 3D reconstruction
        - drive pad (base_driver); $( [[ "$NAV" == "true" ]] && echo "Nav2 + tasks + Explore ON" || echo "no Nav2: click-to-go, tasks and Explore need --nav" )
    * RTAB-Map      : visual odometry $( [[ "$ODOMETRY" == "cuvslam" ]] && echo "on the GPU (cuVSLAM)" || echo "on the CPU" ), no IMU; mapping $( [[ "$SLAM_ROLE" == "robot" ]] && echo "on the WORKSTATION (keyframes sent from here)" || echo "here, at nice 10" )
    * Map           : $MAP_DB $( [[ "$LOCALIZE" == "true" ]] && echo "(localization — read-only)" || { [[ "$RESUME" == "true" ]] && echo "(resumed — extending existing map)" || echo "(mapping — rebuilt this run)"; } )
  Log  : $BRINGUP_LOG
  Stop : scripts/run_robot.sh stop
============================================================
EOF
