#!/usr/bin/env bash
# SortBots warehouse SLAM demo launcher — brings up the whole pipeline with
# one command:
#   1. Isaac Sim — NVIDIA warehouse + XLeRobot + ROS 2 publishers (own venv)
#   2. ROS 2 side, one launch (launch/sortbots_bringup.launch.py):
#        RTAB-Map SLAM + Nav2 + the web dashboard (rosbridge + web_video_server
#        + serve.py) + nodes/task_manager.py
#   3. (optional) a WASD teleop terminal window — off by default now that the
#        dashboard has its own drive pad; enable with --teleop.
#
# Drive and dispatch from the dashboard (URL printed on startup); rviz is off
# by default since the dashboard replaces it.
#
# Each piece needs a different environment (Isaac venv vs system ROS 2), so
# this script sources the right one for each component itself. Run it from a
# CLEAN terminal — do NOT `source /opt/ros/...` or activate Isaac first.
#
# Usage:
#   scripts/run_demo.sh [--robot-id robot_0] [--robots 2] [--robot-ids IDS]
#                       [--scene nvidia]
#                       [--no-headless] [--teleop] [--localize | --resume]
#                       [--no-chase-cam | --chase-cam-robots N]
#                       [--render-every N] [--lite-render] [--half-res-cams]
#                       [--map PATH] [--explore] [--world NAME] [--keep-console]
#                       [--perception camera|oracle]
#                       [--recon-source cloud_map|octomap] [--dynamic-seg off|model|oracle] [--seg-policy open|strict]
#                       [--speed-plan]
#   scripts/run_demo.sh stop [--keep-console]   # tear the pipeline down
#
# --robots N spawns N robots in Isaac (configs/robots.yaml order) AND brings
# up a full RTAB-Map + Nav2 + task_manager + explorer stack for each — the
# same N, always, because the ROS side derives --robot-ids from --robots
# against that same roster unless you pass --robot-ids explicitly. Every
# robot's own SLAM grid gets fused into one world-anchored /map (see
# nodes/map_merge.py) that Nav2 and every explorer plan against by default,
# so robots explore collaboratively rather than as independent single-robot
# runs sharing a warehouse. --robot-id (singular) still names which ONE
# robot --localize/--resume/--map/--teleop apply to.
#
# --world NAME adds configs/worlds/NAME.yaml to the scene: static props and
# scripted movers (see simtest/world.py). Validated by name in
# spawn_warehouse.py before Isaac boots, so a bad name fails in a second.
#
# --perception camera|oracle picks what the magnet pick controller (nodes/magnet_pick.py)
# aims at: the head camera's plate detections (default), or the simulator's ground
# truth. Oracle is a sim-only diagnostic: run a failing pick test both ways to tell a
# perception failure from a dock or arm one (docs/manipulation.md).
#
# --dynamic-seg off|model|oracle keeps people and other movers out of the map:
# nodes/dynamic_segment.py segments them (open-vocab detector + SAM over the
# depth filter's motion and map-conflict prompts) and the depth filter strips
# them from depth_static. oracle uses Isaac's instance segmentation of the
# world's actors instead of the model: an extra annotator on each robot camera's
# render product (not a new render product; measure with scripts/bench_sim.sh).
# --seg-policy strict holds back frames with no mask yet; use it when recording
# a map to keep (docs/mapping-movers.md).
#
# Default is --robots 2: SortBots is a fleet project, so the plain demo comes
# up as a collaborative fleet. Pass --robots 1 for the single-robot case
# (map-lifecycle / teleop work below is written that way).
#
# --keep-console leaves the dashboard stack (rosbridge, web_video_server,
# webui/serve.py) alone and tells the bringup not to start its own copy. It is
# what scripts/run_console.sh + the dashboard's Scenarios tab use, so the page
# you clicked "Start" on survives the run it launched. Not needed by hand.
#
# nodes/explorer.py always runs (idle), so the dashboard's Explore button and
# X+click "explore here" work in every run — before 2026-10-08 a run without
# --explore had no explorer process at all and both silently did nothing.
# --explore makes it START exploring on launch: it autonomously maps the
# warehouse with no human input (frontier-based: drives toward the nearest
# unexplored opening until none remain). Combine with --localize for hands-off
# task_manager dispatch on an already-built map (nodes/task_manager.py and
# nodes/explorer.py arbitrate over the shared Nav2 goal server — see
# task_manager.py's module docstring) — NOT for continuing to explore new
# territory, since --localize is read-only and never grows the map. For
# that, use --resume --explore (see below).
#
# Re-running it auto-stops any existing pipeline first, so it doubles as a
# "reset the environment" button.
#
# Map lifecycle — three modes, build once and reuse:
#
#   scripts/run_demo.sh --robots 1 --teleop            # drive around; map builds from scratch
#   scripts/run_demo.sh stop                           # map persists in ~/.ros/sortbots_<id>.db
#   scripts/run_demo.sh --robots 1 --localize          # read-only: reopen that map, send nav goals
#   scripts/run_demo.sh --robots 1 --resume --explore  # keep MAPPING: extend that map, autonomously
#
# Default (neither flag) starts every run from an empty database, so a plain
# mapping run always means what it says. --localize never modifies the map at
# all. --resume is the middle ground: still mapping (RTAB-Map keeps growing
# the pose graph), just starting from the existing database instead of an
# empty one — "continue exploring from where a prior session left off".
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
# Overridable for a source-built Jazzy (e.g. ROS_SETUP=~/ros2_jazzy/install/
# setup.bash): Ubuntu releases newer than 24.04 have no Jazzy debs, so there
# is no /opt/ros/jazzy to source. Inherited by session.py's runs through the
# console's environment.
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
# `bash`, or the same bash inside the jazzy distrobox on hosts without ROS 2
# (Ubuntu 26.04) — see the header of scripts/ros_bash.sh.
ROS_BASH="$SCRIPT_DIR/ros_bash.sh"
SIM_LOG="/tmp/sortbots_demo_sim.log"
SIM_RESULT="/tmp/isaac_spawn_warehouse_result.txt"
BRINGUP_LOG="/tmp/sortbots_demo_bringup.log"
DASHBOARD_PORT=8081

# The dashboard stack (rosbridge, web_video_server, webui/serve.py) is listed
# separately because scripts/run_console.sh can own it INSTEAD of the bringup:
# in console mode those processes outlive individual sim runs, which is what
# lets the Scenarios tab start and stop the pipeline from the browser without
# killing the page it's served from. --keep-console spares them.
CONSOLE_PATTERNS=(rosbridge_websocket web_video_server "webui/serve.py" \
                  webui_url.py web_video_watchdog.sh)
# EVERY process the bringup starts must appear here. This list is not just
# belt-and-braces over the SIGINT above: `ros2 launch` waits for all of its
# ExecuteProcess children before exiting, so ONE unlisted node keeps the whole
# launch parent alive, and the entire subtree survives into the next run. The
# next run then brings up a SECOND copy of every node under the same node
# names, and duplicate lifecycle node names in particular make
# /<robot>/<node>/change_state ambiguous. Found 2026-08-09 with two full
# generations of bringup live at once (fleet_radio, dynamic_obstacle_filter and
# collision_monitor x2 per robot) after several "stopped" runs — the four
# newest nodes at the time had never been added here.
# sortbots_bringup.launch.py is here too, hard-killed after the SIGINT grace:
# a launch that didn't exit in 2 s kept running with its map_handoff.py
# children (not listed either) — three such generations found 2026-10-22, one
# 20 h old, any of which could flip a later run's RTAB-Map between mapping and
# localization.
PIPELINE_PATTERNS=(rtabmap_slam rtabmap_viz rtabmap_util point_cloud_xyzrgb rviz2 \
                   controller_server planner_server smoother_server behavior_server \
                   bt_navigator waypoint_follower velocity_smoother lifecycle_manager \
                   collision_monitor \
                   component_container task_manager.py scripted_pick.py magnet_pick.py \
                   explorer.py \
                   rtabmap_cloud_pump.py recon_cloud_relay.py wasd_teleop \
                   map_merge.py static_transform_publisher \
                   fleet_radio.py fleet_tasks.py dynamic_obstacle_filter.py dynamic_segment.py recon_cloud_merge.py \
                   depth_colorizer.py feature_overlay.py obstacle_detector.py package_detector.py \
                   track_share.py \
                   speed_planner.py \
                   map_handoff.py sortbots_bringup.launch.py mem_guard.py \
                   "spawn_warehouse.py")
# Note scripts/save_map.sh --watch is deliberately absent from that list. Its
# checkpoint loop has to OUTLIVE teardown: rtabmap gets pkill -9'd only 2 s
# after SIGINT below, and the last checkpoint is exactly the one worth
# keeping. The loop ends itself once /map stops answering.
KEEP_CONSOLE=false

stop_pipeline() {
  if [[ "$KEEP_CONSOLE" == "true" ]]; then
    echo "[run_demo] stopping any running pipeline (keeping the dashboard console)..."
  else
    echo "[run_demo] stopping any running pipeline..."
  fi
  # SIGINT the top-level launch first so it can shut its children (Nav2
  # lifecycle nodes, rtabmap, rosbridge) down cleanly, then hard-kill leftovers.
  pkill -INT -f "sortbots_bringup.launch.py" 2>/dev/null || true
  pkill -INT -f "sortbots_rtabmap_robot.launch.py" 2>/dev/null || true
  sleep 2
  PATTERNS=("${PIPELINE_PATTERNS[@]}")
  [[ "$KEEP_CONSOLE" == "true" ]] || PATTERNS+=("${CONSOLE_PATTERNS[@]}")
  for p in "${PATTERNS[@]}"; do
    pkill -9 -f "$p" 2>/dev/null || true
  done
  sleep 1
}

if [[ "${1:-}" == "stop" ]]; then
  [[ "${2:-}" == "--keep-console" ]] && KEEP_CONSOLE=true
  stop_pipeline
  echo "[run_demo] stopped."
  exit 0
fi

# ---- resource fence ----
# Diagnosed 2026-10-15: an unfenced run took the whole desktop down with it —
# rtabmap grew to 19 GB, the box swap-stormed until the global OOM killer
# fired, and the stall dropped every remote session (xrdp, gnome-remote-
# desktop, SSH keepalives). So re-exec under a transient systemd user scope:
# everything setsid'd below (Isaac AND the ROS bringup) stays in that scope's
# cgroup after this script returns, so one budget covers the whole pipeline.
#   MemoryHigh/Max  the sim reclaims and then OOMs inside its own cgroup, not
#                   the machine's. Default: leave 10 GB (Max) / 14 GB (High)
#                   for the desktop. Override: SORTBOTS_SIM_MEM_HIGH/_MAX.
#   MemorySwapMax   a small cap — swapping the sim is what made it a storm.
#   CPUWeight=20    the desktop wins any CPU contention (default weight 100).
#   taskset         keeps cores 0-1 free. AllowedCPUs= would be the cgroup way
#                   but the user manager isn't delegated cpuset (or io) here (only
#                   cpu memory pids), so it silently no-ops.
# systemd-run --scope execs in place, so the pid webui/session.py holds stays
# valid. SORTBOTS_NO_FENCE=1 skips all of it.
if [[ -z "${SORTBOTS_FENCED:-}" && "${SORTBOTS_NO_FENCE:-}" != "1" ]]; then
  export SORTBOTS_FENCED=1
  if systemd-run --user --scope -q true >/dev/null 2>&1; then
    MEM_GB=$(awk '/^MemTotal:/ {print int($2 / 1048576)}' /proc/meminfo)
    MEM_HIGH=${SORTBOTS_SIM_MEM_HIGH:-$(( MEM_GB - 14 ))G}
    MEM_MAX=${SORTBOTS_SIM_MEM_MAX:-$(( MEM_GB - 10 ))G}
    PIN=()
    NCPU=$(nproc)
    (( NCPU >= 6 )) && PIN=(taskset -c "2-$(( NCPU - 1 ))")
    echo "[run_demo] fencing the pipeline: MemoryHigh=$MEM_HIGH MemoryMax=$MEM_MAX CPUWeight=20 ${PIN[*]}"
    exec systemd-run --user --scope -q --unit="sortbots-sim-$$" \
      -p MemoryHigh="$MEM_HIGH" -p MemoryMax="$MEM_MAX" -p MemorySwapMax=2G \
      -p CPUWeight=20 \
      "${PIN[@]}" "$0" "$@"
  else
    echo "[run_demo] WARNING: no systemd user manager — running UNFENCED (a runaway sim can starve the desktop)."
  fi
fi

# ---- args ----
# Teleop defaults OFF — the dashboard drive pad replaces the WASD window.
# ROBOTS defaults to 2 (configs/robots.yaml default_robots, kept in sync by
# hand) — SortBots is a fleet project, so the bare demo comes up
# as a collaborative fleet (fused /map, mesh radio). --robots 1 for single-robot.
ROBOT_ID=robot_0; ROBOTS=2; ROBOT_IDS=""; SCENE=nvidia; HEADLESS="--headless"; TELEOP=0
# Cosmetic 3rd-person cam = a second render product per robot. --no-chase-cam
# drops all of them; --chase-cam-robots N keeps them on the first N robots
# only (dashboard only shows robot_id's feed, so fleet runs usually want 1).
CHASE_CAM_ARGS=""
# Render-cost knobs, passed straight to spawn_warehouse.py. All default off.
# --render-every/--lite-render: on a GPU-bound machine they're worth ~2x
# real-time factor together, on a CPU-bound one much less — measure with
# scripts/bench_sim.sh before relying on either (numbers in its header).
# --half-res-cams is for large fleets: see spawn_warehouse.py --help.
RENDER_ARGS=""
LOCALIZE=false; RESUME=false; MAP_DB=""; EXPLORE=false; WORLD_ARGS=""; PERCEPTION="camera"
DYNAMIC_SEG="off"; SEG_POLICY="open"; RECON_SOURCE="cloud_map"; SHARE_TRACKS=true; SPEED_PLAN=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot-id) ROBOT_ID="$2"; shift 2;;
    --robots)   ROBOTS="$2";   shift 2;;
    --robot-ids) ROBOT_IDS="$2"; shift 2;;
    --scene)    SCENE="$2";    shift 2;;
    --headless) HEADLESS="--headless"; shift;;  # the default; kept for back-compat
    --no-headless) HEADLESS="--no-headless"; shift;;
    --no-chase-cam) CHASE_CAM_ARGS="--no-chase-cam"; shift;;
    --chase-cam-robots) CHASE_CAM_ARGS="--chase-cam-robots $2"; shift 2;;
    --render-every) RENDER_ARGS+=" --render-every $2"; shift 2;;
    --lite-render)  RENDER_ARGS+=" --lite-render"; shift;;
    --half-res-cams) RENDER_ARGS+=" --half-res-cams"; shift;;
    --teleop)    TELEOP=1; shift;;
    --no-teleop) TELEOP=0; shift;;  # accepted for back-compat (already the default)
    --localize) LOCALIZE=true; shift;;
    --resume)   RESUME=true; shift;;
    --map)      MAP_DB="$2";  shift 2;;
    --explore)  EXPLORE=true; shift;;
    # Bare name only: spawn_warehouse.py resolves it under configs/worlds/ and
    # rejects anything that isn't simtest.world.NAME_RX.
    --world)    [[ "$2" =~ ^[a-z0-9][a-z0-9_-]{0,63}$ ]] || { echo "[run_demo] bad --world name: $2"; exit 2; }
                WORLD_ARGS="--world $2"; shift 2;;
    --perception) [[ "$2" == "camera" || "$2" == "oracle" ]] || { echo "[run_demo] --perception is camera or oracle, not: $2"; exit 2; }
                PERCEPTION="$2"; shift 2;;
    --dynamic-seg) [[ "$2" =~ ^(off|model|oracle)$ ]] || { echo "[run_demo] --dynamic-seg is off, model or oracle, not: $2"; exit 2; }
                DYNAMIC_SEG="$2"; shift 2;;
    --seg-policy) [[ "$2" =~ ^(open|strict)$ ]] || { echo "[run_demo] --seg-policy is open or strict, not: $2"; exit 2; }
                SEG_POLICY="$2"; shift 2;;
    # Robots stop telling each other about the movers they see
    # (nodes/track_share.py): the control arm for the sharing tests.
    --no-share-tracks) SHARE_TRACKS=false; shift;;
    # nodes/speed_planner.py between Nav2's controller and velocity_smoother:
    # yield, slow or go first for where tracked movers are predicted to be.
    --speed-plan) SPEED_PLAN=true; shift;;
    --recon-source) [[ "$2" =~ ^(cloud_map|octomap)$ ]] || { echo "[run_demo] --recon-source is cloud_map or octomap, not: $2"; exit 2; }
                RECON_SOURCE="$2"; shift 2;;
    # Set by webui/session.py when the Scenarios tab launches a run: the
    # dashboard console is already up and owns rosbridge/web_video_server, so
    # don't kill it on teardown and don't start a second copy in the bringup.
    --keep-console) KEEP_CONSOLE=true; shift;;
    -h|--help) sed -n '2,68p' "$0"; exit 0;;
    *) echo "[run_demo] unknown arg: $1"; exit 2;;
  esac
done

if [[ "$LOCALIZE" == "true" && "$RESUME" == "true" ]]; then
  echo "ERROR: --localize and --resume are mutually exclusive (read-only vs. keep-mapping)."
  exit 2
fi

# The oracle needs Isaac to render instance segmentation of the world's actors:
# an extra annotator per robot camera, so only when asked for.
[[ "$DYNAMIC_SEG" == "oracle" ]] && RENDER_ARGS+=" --instance-seg"

# --robot-ids threads straight through to the bringup's robot_ids:= (which
# brings up a full RTAB-Map + Nav2 + task_manager + explorer stack per id —
# see launch/sortbots_bringup.launch.py). Left unset (the common case), it's
# derived from --robots against configs/robots.yaml's order — the same
# roster scripts/spawn_warehouse.py --robots N uses to place robots in Isaac,
# so "N robots spawned" and "N robots brought up" can't drift apart.
if [[ -z "$ROBOT_IDS" ]]; then
  ROBOT_IDS=$(python3 -c "
import yaml
with open('$REPO_ROOT/configs/robots.yaml') as f:
    roster = yaml.safe_load(f)
ids = [r['id'] for r in roster['robots']][:$ROBOTS]
print(','.join(ids))
")
fi
# An empty list here doesn't fail anywhere useful: Isaac still starts, then
# `ros2 launch` dies on "malformed launch argument 'robot_ids:='" into the
# bringup log while the session reports running with no ROS stack at all.
# Seen once on 2026-10-06 (not reproducible after); fail loudly instead.
if [[ -z "$ROBOT_IDS" ]]; then
  echo "ERROR: could not derive --robot-ids from configs/robots.yaml (robots=$ROBOTS);"
  echo "       python3 is $(command -v python3). Pass --robot-ids explicitly to bypass."
  exit 1
fi

# Working DB + copy-on-use for maps/ library entries — shared with
# scripts/run_robot.sh, see scripts/_map_db.sh for the rationale.
source "$SCRIPT_DIR/_map_db.sh"
prepare_map_db "[run_demo]" || exit $?

# Shared map: on an existing map (--localize / --resume) EVERY robot gets its own
# copy of it, so the whole fleet localizes on what was already mapped and, in
# resume mode, extends it — rather than only the primary using it while the
# others map from empty (or, before 2026-10-21, resumed their own stale DB).
# Copies, never one shared file: two RTAB-Maps writing one sqlite DB crash
# (see launch/sortbots_bringup.launch.py's database_path comment). The frame
# handling is in nodes/map_handoff.py.
SHARED_MAP=false
if [[ "$LOCALIZE" == "true" || "$RESUME" == "true" ]] && [[ "$ROBOT_IDS" == *,* ]]; then
  SHARED_MAP=true
  for rid in ${ROBOT_IDS//,/ }; do
    [[ "$rid" == "$ROBOT_ID" ]] && continue
    echo "[run_demo] shared map: $(basename "$MAP_DB") -> ~/.ros/sortbots_${rid}.db for $rid"
    cp -f -- "$MAP_DB" "$HOME/.ros/sortbots_${rid}.db" || exit 1
  done
fi

# --resume passes delete_db_on_start:=false explicitly below (bringup's
# default is true otherwise) — mapping mode (RTAB-Map keeps growing the pose
# graph, unlike --localize's read-only Mem/IncrementalMemory=false), started
# from the EXISTING database instead of wiping it. This is the "continue
# exploring from where a prior session left off" mode.

# Must be a clean shell — Isaac's activate refuses if ROS 2 is sourced.
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
  echo "ERROR: this shell has ROS 2 sourced (AMENT_PREFIX_PATH set)."
  echo "       Open a fresh terminal and run again WITHOUT sourcing ROS first."
  exit 1
fi

# Always reset first so re-running is a clean restart.
stop_pipeline

# The "[run_demo] ..." progress lines below are parsed by webui/session.py
# (PHASE_PATTERNS) to drive the Scenarios tab's phase readout. Reword them
# freely, but update that table in the same commit.

# ---- 1. Isaac Sim ----
echo "[run_demo] launching Isaac Sim ($SCENE, $ROBOTS robot(s), $HEADLESS)..."
rm -f "$SIM_RESULT"
setsid bash -c "source '$REPO_ROOT/scripts/activate_isaac.sh' >/dev/null 2>&1; \
  exec python '$REPO_ROOT/scripts/spawn_warehouse.py' $HEADLESS --forever \
       --robots $ROBOTS --scene $SCENE --drive cmd_vel $CHASE_CAM_ARGS $RENDER_ARGS $WORLD_ARGS" \
  >"$SIM_LOG" 2>&1 &
SIM_PID=$!  # setsid execs (not a group leader here), then bash execs python

# Memory guard: stops the whole run cleanly, with the reason on the dashboard,
# before it hits the fence above. At MemoryMax the kernel OOM-kills one process
# in the scope (Isaac or the biggest RTAB-Map) and the run limps on.
# Started here, inside the fence, so it reads its own scope's budget;
# setsid so it outlives this script, and it exits once the pipeline is gone.
# SORTBOTS_NO_MEM_GUARD=1 skips it.
if [[ "${SORTBOTS_NO_MEM_GUARD:-}" != "1" ]]; then
  setsid /usr/bin/python3 "$REPO_ROOT/scripts/mem_guard.py" >/dev/null 2>&1 &
fi

echo "[run_demo] waiting for the warehouse to load"
echo "           (first run streams assets from NVIDIA — can take a few minutes)..."
READY=0
for _ in $(seq 1 72); do
  if grep -q "timeline.play()" "$SIM_RESULT" 2>/dev/null; then READY=1; break; fi
  # Failure = Isaac exited before it was ready. spawn_warehouse.py's own fatal
  # errors end the process, so this catches them all. It used to grep the log
  # for "error:|Traceback" case-insensitively, but Kit logs plenty of
  # non-fatal [Error] lines — a missing MDL material, an unused extension that
  # can't find a library — and each one aborted a healthy start (2026-10-09).
  if ! kill -0 "$SIM_PID" 2>/dev/null; then
    echo "[run_demo] Isaac Sim failed to start — see $SIM_LOG"
    # Kill what we started. Isaac is setsid'd, so exiting alone left it
    # running untracked: the session read "failed" while Isaac went on loading
    # (and spawned a second Kit for the URDF import), and on a 15 GB laptop that
    # ran the machine out of memory (2026-10-09).
    stop_pipeline
    exit 1
  fi
  sleep 5
done
if [[ $READY -ne 1 ]]; then
  echo "[run_demo] WARNING: sim not confirmed ready after timeout; continuing anyway (check $SIM_LOG)."
else
  echo "[run_demo] Isaac Sim is up and publishing."
fi

# ---- 2. ROS 2 side: SLAM + Nav2 + dashboard + task manager (one launch) ----
DELETE_DB_ON_START=true
if [[ "$LOCALIZE" == "true" ]]; then
  echo "[run_demo] LOCALIZATION mode — reusing the map at $MAP_DB (not modified)."
elif [[ "$RESUME" == "true" ]]; then
  DELETE_DB_ON_START=false
  echo "[run_demo] RESUME mapping — extending the existing map at $MAP_DB."
else
  echo "[run_demo] MAPPING mode — building a fresh map into $MAP_DB."
fi
echo "[run_demo] launching RTAB-Map + Nav2 + web dashboard + task manager..."
# Prepend the system path so rosbridge_websocket's `#!/usr/bin/env python3`
# shebang resolves to /usr/bin/python3 even if this script was started from a
# conda-active shell (conda's python breaks rclpy's compiled extension — see
# launch/sortbots_webui.launch.py's docstring).
# In console mode the dashboard stack is already up and outside this pipeline,
# so the bringup must NOT start a second one — two rosbridges would fight over
# port 9090 and the loser dies silently.
WEBUI=true; [[ "$KEEP_CONSOLE" == "true" ]] && WEBUI=false
setsid "$ROS_BASH" -c "source '$ROS_SETUP'; \
  export PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin':\"\$PATH\"; \
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}; \
  exec ros2 launch '$REPO_ROOT/launch/sortbots_bringup.launch.py' \
       robot_id:=$ROBOT_ID robot_ids:=$ROBOT_IDS scene:=$SCENE \
       use_sim_time:=true rviz:=false \
       webui:=$WEBUI dashboard_port:=$DASHBOARD_PORT \
       localization:=$LOCALIZE database_path:='$MAP_DB' \
       delete_db_on_start:=$DELETE_DB_ON_START shared_map:=$SHARED_MAP \
       explore:=true explore_autostart:=$EXPLORE perception:=$PERCEPTION \
       dynamic_seg:=$DYNAMIC_SEG seg_policy:=$SEG_POLICY recon_source:=$RECON_SOURCE share_tracks:=$SHARE_TRACKS \
       speed_plan:=$SPEED_PLAN" \
  >"$BRINGUP_LOG" 2>&1 &
BRINGUP_PID=$!  # setsid execs, as for SIM_PID; ros_bash.sh stays up as long as the launch does
sleep 12
# The sleep alone used to be the whole check, so a bringup that died in its
# first seconds (bad launch argument, missing package) still printed "up" and
# the dashboard sat at `running` with nothing behind it (2026-10-06).
if ! kill -0 "$BRINGUP_PID" 2>/dev/null; then
  echo "ERROR: the ROS 2 bringup exited during startup. Tail of $BRINGUP_LOG:"
  tail -n 15 "$BRINGUP_LOG" | sed 's/^/    /'
  stop_pipeline
  exit 1
fi
echo "[run_demo] ROS 2 stack up (see $BRINGUP_LOG)."

# Echo the dashboard URL to this console too (the launch prints it into the
# bringup log; webui_url.py needs no ROS, just tailscale).
python3 "$REPO_ROOT/scripts/webui_url.py" --port "$DASHBOARD_PORT" 2>/dev/null || \
  echo "[run_demo] dashboard: http://localhost:$DASHBOARD_PORT/"

# ---- 3. WASD teleop (its own terminal window) ----
TELEOP_CMD="source '$ROS_SETUP'; \
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}; \
  python3 '$REPO_ROOT/scripts/wasd_teleop.py' --robot-id $ROBOT_ID"
if [[ $TELEOP -eq 1 ]]; then
  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="SortBots WASD teleop" -- \
      "$ROS_BASH" -c "$TELEOP_CMD; echo; echo 'teleop exited — press Enter to close'; read" \
      >/dev/null 2>&1 &
    echo "[run_demo] opened a WASD teleop window."
  else
    echo "[run_demo] no gnome-terminal; drive from a new terminal with:"
    echo "    $ROS_BASH -c \"source $ROS_SETUP && python3 $REPO_ROOT/scripts/wasd_teleop.py --robot-id $ROBOT_ID\""
  fi
fi

cat <<EOF

============================================================
  SortBots warehouse SLAM demo is UP
    * Isaac Sim         : NVIDIA warehouse + $ROBOT_IDS ($HEADLESS)
    * Web dashboard     : http://localhost:$DASHBOARD_PORT/  (or the tailnet URL above)
        - live SLAM map + trail, Nav2 path/costmap overlays, SLAM status
        - drag on the map to send a Nav2 goal; drive pad; pickup->dropoff dispatch
    * Nav2 + RTAB-Map   : running headless (rviz off; the dashboard replaces it)
    * Map               : $MAP_DB $( [[ "$LOCALIZE" == "true" ]] && echo "(localization — read-only)" || { [[ "$RESUME" == "true" ]] && echo "(resumed — extending existing map)" || echo "(mapping — rebuilt this run)"; } )
$( [[ $EXPLORE == "true" ]] && echo "    * Explorer          : autonomous frontier exploration — no human input needed" \
                             || echo "    * Explorer          : idle — the dashboard's Explore button (or X+click) starts it" )
$( [[ $TELEOP -eq 1 ]] && echo "    * WASD teleop       : w/s fwd-back  a/d turn  q/e strafe  space stop  k quit" )
$( [[ -n "$WORLD_ARGS" ]] && echo "    * World             : ${WORLD_ARGS#--world } (configs/worlds/; true poses on /sim/ground_truth)" )
  Logs : $SIM_LOG
         $BRINGUP_LOG
  Stop : scripts/run_demo.sh stop
============================================================
EOF
