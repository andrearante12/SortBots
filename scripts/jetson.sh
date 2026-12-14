#!/usr/bin/env bash
# SortBots on the real robot (Jetson Orin Nano + RealSense D435) — host-side
# wrapper around the Jazzy container in docker/jetson/.
#
#   scripts/jetson.sh build     # build the image (first time ~10-20 min)
#   scripts/jetson.sh console   # start the dashboard console in the container
#   scripts/jetson.sh shell     # a shell in the running container, ROS sourced
#   scripts/jetson.sh bridge start BUNDLE   # fleet topics onto the mesh: nodes/fleet_udp.py (docs/commsim.md step 7)
#   scripts/jetson.sh seg start # dynamic_segment's TensorRT server, on the host (stop | status)
#   scripts/jetson.sh vo start  # GPU visual odometry (cuVSLAM) server, on the host (stop | status)
#   scripts/jetson.sh cam start # CSI camera (Argus) as a local JPEG stream, on the host (stop | status)
#   scripts/jetson.sh record start [NAME]   # full recording for offline work (stop | status), docs/recording.md
#   scripts/jetson.sh logs      # follow the console's output
#   scripts/jetson.sh stop      # stop the robot pipeline, the console, the container
#   scripts/jetson.sh status    # container + camera + console at a glance
#   scripts/jetson.sh update    # pull main (fast-forward), rebuild if needed, restart the console
#
# On boot the console is started by sortbots-console.service, which
# scripts/jetson_host_setup.sh installs (once, with sudo).
#
# Then open http://<jetson>:8081/ (the console prints the tailnet URL when the
# host has tailscale) and start a scenario from the Scenarios tab — on the
# Jetson it lists only `platform: real` scenarios, which launch
# scripts/run_robot.sh instead of Isaac. See docs/real-robot.md.
#
# Run it on the HOST, from a plain shell — it only needs docker. Never source
# the host's /opt/ros/humble for SortBots: everything ROS runs in the container.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
IMAGE="${SORTBOTS_IMAGE:-sortbots-jetson:jazzy}"
NAME="${SORTBOTS_CONTAINER:-sortbots}"
PORT="${SORTBOTS_DASHBOARD_PORT:-8081}"

running() { [[ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" == "true" ]]; }

# The dashboard URL to open from anywhere: the host's MagicDNS name on the
# tailnet, else the LAN hostname. Plain http on purpose — see
# scripts/webui_url.py for why the 3-port dashboard can't sit behind https.
dashboard_url() {
  local dns
  dns=$(tailscale status --json 2>/dev/null | python3 -c \
    "import json,sys; print(json.load(sys.stdin)['Self']['DNSName'].rstrip('.'))" 2>/dev/null)
  echo "http://${dns:-$(hostname)}:$PORT/"
}

# Tailscale is the dashboard's ONLY perimeter (serve.py --control is an
# unauthenticated process launcher bound to 0.0.0.0), so share the host's
# tailscale CLI + daemon socket into the container read-only: that is what
# lets scripts/webui_url.py print the tailnet URL from in there. The binary is
# statically linked, so the host's copy runs fine on the container's 24.04.
TAILSCALE_MOUNTS=()
if [[ -x /usr/bin/tailscale && -S /var/run/tailscale/tailscaled.sock ]]; then
  TAILSCALE_MOUNTS=(-v /usr/bin/tailscale:/usr/bin/tailscale:ro
                    -v /var/run/tailscale:/var/run/tailscale:ro)
fi

preflight() {
  command -v docker >/dev/null || { echo "ERROR: docker not installed"; exit 1; }
  docker info >/dev/null 2>&1 || {
    echo "ERROR: can't talk to docker — is $USER in the docker group (re-login after adding)?"
    exit 1
  }
  docker image inspect "$IMAGE" >/dev/null 2>&1 || {
    echo "ERROR: image $IMAGE not built yet:  scripts/jetson.sh build"
    exit 1
  }
  # Without these, libusb in the container can open the D435 only as root:
  # the rules are what make /dev/bus/usb/*/* mode 0666 for Intel's VID.
  if [[ ! -f /etc/udev/rules.d/99-realsense-libusb.rules && \
        ! -f /lib/udev/rules.d/99-realsense-libusb.rules ]]; then
    echo "WARNING: no 99-realsense-libusb.rules on the host — the camera may be"
    echo "         unreadable from the container. See docs/real-robot.md (host setup)."
  fi
  # One process owns the camera. A host-side Humble realsense node (from
  # ros-humble-realsense2-camera) grabbing it first makes the container's
  # driver fail with "failed to set power state" / "Device or resource busy".
  if pgrep -f realsense2_camera_node >/dev/null 2>&1 && ! running; then
    echo "ERROR: a realsense2_camera_node is already running on the host and"
    echo "       owns the D435. Stop it first (pkill -f realsense2_camera_node)."
    exit 1
  fi
}

case "${1:-}" in
  build)
    exec docker build -t "$IMAGE" "$REPO_ROOT/docker/jetson"
    ;;

  console)
    preflight
    # Wait for NTP before starting anything that speaks DDS. The Orin has no RTC battery, so it
    # boots at the last saved time and NTP jumps the clock forward seconds later (40 min on
    # 2026-11-16). Fast DDS times participant liveness on the wall clock: rosbridge started
    # before the jump never discovered the robot pipeline started after it, and the page sat on
    # "Waiting for the robots" with every topic flowing inside the container. Twice.
    for _ in $(seq 120); do
      [[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" == "yes" ]] && break
      [[ $_ == 1 ]] && echo "[jetson] waiting for the clock to sync (NTP) before starting the console..."
      sleep 1
    done
    [[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" == "yes" ]] || \
      echo "[jetson] WARNING: clock still not NTP-synced after 2 min; starting anyway (a later jump can strand rosbridge)"
    # What the host is (power mode, L4T, CUDA/TensorRT, NTP): the container can't see it, so a
    # recording made from the operator view copies this file in (scripts/recording.py).
    /usr/bin/python3 "$SCRIPT_DIR/host_specs.py" --out "$REPO_ROOT/data/host/jetson_host.json" || true
    # The camera's host servers are for a robot with a camera: the support robot
    # (configs/robots.yaml role: support) has none, so it skips both. Same lookup as the
    # console's session.console_robot, by this host's name; unknown = worker, as before.
    ROLE=$(SORTBOTS_HOST="$(hostname)" python3 -c '
import os, sys, yaml
want, host = os.environ.get("SORTBOTS_ROBOT_ID"), os.environ["SORTBOTS_HOST"]
real = [r for r in (yaml.safe_load(open(sys.argv[1])) or {}).get("robots") or [] if "real" in (r.get("spawn") or {})]
pick = next((r for r in real if want and r.get("id") == want), None) or next((r for r in real if host in (r.get("hosts") or [])), None)
print((pick or {}).get("role", "worker"))' "$REPO_ROOT/configs/robots.yaml" 2>/dev/null || echo worker)
    if [[ "$ROLE" != "support" ]]; then
      # dynamic_seg is on by default for robot runs (webui/session.py REAL_RUN_DEFAULTS) and its
      # models run here on the host: bring the server up with the console, boot included. A
      # failure only warns: runs still start, without the movers masked.
      bash "$SCRIPT_DIR/jetson.sh" seg start || \
        echo "[jetson] WARNING: no dynamic_seg server; robot runs will log that they can't reach it"
      # Same for the GPU odometry server (runs that say odometry: cuvslam). Idle it holds only a
      # CUDA context; the tracker is made when a run's gpu_odometry.py connects.
      bash "$SCRIPT_DIR/jetson.sh" vo start || \
        echo "[jetson] WARNING: no cuvslam server; odometry: cuvslam runs will have no odometry"
    else
      echo "[jetson] support robot (no depth camera): not starting the seg and vo servers"
      # Its CSI camera, if it has one (configs/robots.yaml camera: csi): the drive view.
      if [[ -e /dev/video0 ]]; then
        bash "$SCRIPT_DIR/jetson.sh" cam start || \
          echo "[jetson] WARNING: no cam server; the camera tile will stay empty"
      fi
      # The engine server, for the monocular mapping prototype's depth model, once its
      # engine is built (scripts/dynamic_seg_models.sh engines). Idle it holds a CUDA context.
      if [[ -f "$REPO_ROOT/models/mono_depth.engine" ]]; then
        bash "$SCRIPT_DIR/jetson.sh" seg start || \
          echo "[jetson] WARNING: no engine server; real_support_map will have no depth"
      fi
    fi
    if running; then
      echo "[jetson] container '$NAME' is already running:  scripts/jetson.sh logs"
      exit 0
    fi
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    mkdir -p "$HOME/.ros"
    MEDIA_MAJOR=$(awk '$2 == "media" {print $1}' /proc/devices)
    [[ -n "$MEDIA_MAJOR" ]] || { echo "ERROR: no 'media' major in /proc/devices — uvcvideo not loaded?"; exit 1; }
    # --network host: the dashboard's three ports (8080/8081/9090) are served
    #   straight from the host, and webui_url.py sees the real interfaces.
    # --ipc host: Fast DDS shared-memory transport between the nodes.
    # /dev bind + device-cgroup rules: the ROS-packaged librealsense on Jazzy
    #   is built with the V4L2 backend (NOT RSUSB — checked 2026-09-28: its
    #   .so carries v4l_uvc_device and "No RealSense devices were found!" with
    #   only /dev/bus/usb passed). It opens the host kernel's uvcvideo nodes,
    #   /dev/video* (major 81) and /dev/media* (dynamic major, read from
    #   /proc/devices), plus usb (189) for resets. Binding all of /dev rather
    #   than --device per node is what survives re-enumeration: the D435
    #   drops and reappears on every hardware reset the driver issues, and a
    #   --device snapshot would lose it. 166/188 are ttyACM/ttyUSB: the servo
    #   boards (nodes/base_driver.py opens the wheels' by /dev/serial/by-id).
    # --user: files the pipeline writes into the repo (data/sessions, maps/)
    #   stay owned by you, not root. HOME points at the bind-mounted ~/.ros's
    #   parent so run_robot.sh's ~/.ros/sortbots_<id>.db is the host's.
    # --group-add: --user uid:gid drops supplementary groups, and the checkout is
    #   shared through the owner's group (setgid, g+w). Without them a teammate's
    #   console couldn't create data/sessions/<id> ("Permission denied" on every
    #   scenario start, seen 2026-11-21 with gilbert's console on andre's checkout).
    # ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: the dashboard runs HERE, so no
    #   DDS traffic needs to leave the Jetson — and a desktop sim on the same
    #   LAN, which also publishes /robot_0/*, can't cross-talk with the robot.
    # FASTRTPS_DEFAULT_PROFILES_FILE: shared-memory segment big enough for a
    #   whole D435 frame (configs/dds/fastdds_large_shm.xml explains why).
    # SORTBOTS_HOST: which robot this Jetson is (configs/robots.yaml `hosts:`; the container's
    #   own hostname is the container's). SORTBOTS_ROBOT_ID set here overrides it.
    # ROS_STATIC_PEERS: the workstation that runs offloaded SLAM
    #   (SORTBOTS_WORKSTATION=<its address> scripts/jetson.sh console), the one
    #   exception to LOCALHOST discovery. Unset = robot stays private.
    docker run -d --name "$NAME" \
      --runtime nvidia \
      --network host --ipc host \
      --device-cgroup-rule 'c 189:* rmw' \
      --device-cgroup-rule 'c 81:* rmw' \
      --device-cgroup-rule "c $MEDIA_MAJOR:* rmw" \
      --device-cgroup-rule 'c 166:* rmw' \
      --device-cgroup-rule 'c 188:* rmw' \
      -v /dev:/dev \
      -v /run/udev:/run/udev:ro \
      --user "$(id -u):$(id -g)" \
      $(for g in $(id -G); do printf -- '--group-add %s ' "$g"; done) \
      -e HOME="$HOME" \
      -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      -e ROS_STATIC_PEERS="${SORTBOTS_WORKSTATION:-}" \
      -e FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_ROOT/configs/dds/fastdds_large_shm.xml" \
      -e SORTBOTS_PLATFORM=real \
      -e SORTBOTS_HOST="$(hostname)" \
      -e SORTBOTS_ROBOT_ID="${SORTBOTS_ROBOT_ID:-}" \
      -e SORTBOTS_FLEET_BUNDLE="${SORTBOTS_FLEET_BUNDLE:-}" \
      -v "$HOME/.ros:$HOME/.ros" \
      -v "$REPO_ROOT:$REPO_ROOT" \
      "${TAILSCALE_MOUNTS[@]}" \
      -w "$REPO_ROOT" \
      "$IMAGE" \
      bash "$REPO_ROOT/scripts/run_console.sh" --port "$PORT" >/dev/null || exit 1
    echo "[jetson] console starting in container '$NAME'."
    echo "         dashboard: $(dashboard_url)   logs: scripts/jetson.sh logs"
    echo "         (from any device signed in to the same Tailscale tailnet)"
    # At boot (systemd sets INVOCATION_ID), start this robot's autostart scenario once the
    # console answers, so the robot comes up in the operator view on its own. A manual
    # `jetson.sh console` leaves the robot stack to the operator, as before. Which scenario:
    # the robot's own `autostart` in configs/robots.yaml (the support robot's camera-less
    # stack), else configs/jetson.yaml's (the worker's).
    scenario=$(sed -n 's/^autostart:[[:space:]]*\([A-Za-z0-9_-]*\).*/\1/p' "$REPO_ROOT/configs/jetson.yaml" 2>/dev/null)
    if [[ -n "${INVOCATION_ID:-}" ]]; then
      for _ in $(seq 60); do
        curl -fsS -o /dev/null "http://localhost:$PORT/api/session" 2>/dev/null && break
        sleep 1
      done
      own=$(curl -fsS "http://localhost:$PORT/api/consoles" 2>/dev/null | python3 -c \
        'import json,re,sys; a=((json.load(sys.stdin).get("robot") or {}).get("autostart") or ""); print(a if re.fullmatch(r"[A-Za-z0-9_-]+", a) else "")' 2>/dev/null)
      [[ -n "$own" ]] && scenario=$own
    fi
    if [[ -n "${INVOCATION_ID:-}" && -n "$scenario" ]]; then
      if curl -fsS -X POST -H 'Content-Type: application/json' -d "{\"scenario\": \"$scenario\"}" \
           "http://localhost:$PORT/api/session/start" -o /dev/null 2>/dev/null; then
        echo "[jetson] boot: robot stack starting ($scenario)"
      else
        echo "[jetson] boot: could not start $scenario (start it from the operator view)"
      fi
    fi
    ;;

  shell)
    running || { echo "[jetson] container '$NAME' is not running:  scripts/jetson.sh console"; exit 1; }
    exec docker exec -it -w "$REPO_ROOT" "$NAME" \
      bash -c "source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; exec bash -i"
    ;;

  bridge)
    # The fleet topics onto the mesh, inside the container, on the console's
    # DDS (--ipc host + the shm profile above): nodes/fleet_udp.py, plus the
    # zenoh bridge only if the bundle still has a bridge.json5 (it needs the
    # image's glibc). BUNDLE is this robot's commsim.hw.deploy folder; it must be
    # under the repo or ~/.ros, the only host paths the container sees.
    running || { echo "[jetson] container '$NAME' is not running:  scripts/jetson.sh console"; exit 1; }
    case "${2:-}" in
      start)
        [[ -n "${3:-}" ]] || { echo "usage: scripts/jetson.sh bridge start BUNDLE_DIR"; exit 2; }
        bundle=$(realpath "$3")
        [[ "$bundle" == "$REPO_ROOT"/* || "$bundle" == "$HOME/.ros"/* ]] || {
          echo "ERROR: $bundle isn't visible in the container: put it under $REPO_ROOT or ~/.ros"; exit 1; }
        exec docker exec "$NAME" "$REPO_ROOT/scripts/fleet_bridge.sh" start "$bundle" ;;
      stop|status)
        exec docker exec "$NAME" "$REPO_ROOT/scripts/fleet_bridge.sh" "$2" ;;
      *) echo "usage: scripts/jetson.sh bridge start BUNDLE_DIR | stop | status"; exit 2 ;;
    esac
    ;;

  seg)
    # dynamic_segment's TensorRT engines, on the HOST (scripts/dynamic_seg_server.py):
    # the container has no TensorRT, the host's python3 does (JetPack). cuda-python
    # goes into models/.pylib (gitignored, beside the engines) on first start.
    SEG_PID=/tmp/sortbots_seg_server.pid SEG_LOG=/tmp/sortbots_seg_server.log
    seg_up() { [[ -f "$SEG_PID" ]] && kill -0 "$(cat "$SEG_PID")" 2>/dev/null; }
    case "${2:-status}" in
      start)
        seg_up && { echo "[jetson] seg server already running (pid $(cat "$SEG_PID"))"; exit 0; }
        ls "$REPO_ROOT"/models/*.engine >/dev/null 2>&1 || {
          echo "[jetson] no engines in $REPO_ROOT/models: scripts/dynamic_seg_models.sh engines"; exit 1; }
        /usr/bin/python3 -c 'import tensorrt' 2>/dev/null || {
          echo "[jetson] the host's python3 has no tensorrt (python3-libnvinfer)"; exit 1; }
        if ! PYTHONPATH="$REPO_ROOT/models/.pylib" /usr/bin/python3 -c 'import cuda' 2>/dev/null; then
          echo "[jetson] installing cuda-python into models/.pylib"
          /usr/bin/python3 -m pip install -q --target "$REPO_ROOT/models/.pylib" "cuda-python>=12.6,<12.7" || exit 1
        fi
        PYTHONPATH="$REPO_ROOT/models/.pylib" setsid /usr/bin/python3 "$REPO_ROOT/scripts/dynamic_seg_server.py" \
          >"$SEG_LOG" 2>&1 < /dev/null &
        echo $! > "$SEG_PID"
        sleep 2
        seg_up && echo "[jetson] seg server up (pid $(cat "$SEG_PID")), log $SEG_LOG" \
               || { echo "[jetson] seg server died:"; tail -20 "$SEG_LOG"; exit 1; } ;;
      stop)
        seg_up && kill "$(cat "$SEG_PID")" && echo "[jetson] seg server stopped" || echo "[jetson] seg server not running"
        rm -f "$SEG_PID" ;;
      status)
        seg_up && echo "[jetson] seg server running (pid $(cat "$SEG_PID"))" || echo "[jetson] seg server not running"
        [[ -f "$SEG_LOG" ]] && tail -5 "$SEG_LOG" ;;
      *) echo "usage: scripts/jetson.sh seg start | stop | status"; exit 2 ;;
    esac
    ;;

  cam)
    # A CSI ribbon camera (the support robot's IMX219, 2026-12-04), on the HOST: it goes through
    # NVIDIA's Argus (nvarguscamerasrc + nvargus-daemon + the ISP), which the Jazzy container
    # doesn't have. Served as multipart JPEG on 127.0.0.1:$CAM_PORT; nodes/csi_camera.py in the
    # container publishes it on /<id>/camera/rgb. Localhost only: the operator view gets frames
    # through ROS and serve.py's snapshot proxy, never from here.
    CAM_PID=/tmp/sortbots_cam_server.pid CAM_LOG=/tmp/sortbots_cam_server.log
    CAM_PORT="${SORTBOTS_CAM_PORT:-7330}"
    # 1640x1232 is the IMX219's full-FOV 30 fps mode; scaled to 640x480 (same 4:3) and 15 fps,
    # which is plenty for a drive view and keeps the JPEG/ROS cost small on the Orin.
    # flip-method: 0 as mounted 2026-12-04 (the test frame was upright); 2 = rotate 180.
    CAM_FLIP="${SORTBOTS_CAM_FLIP:-0}"
    cam_up() { [[ -f "$CAM_PID" ]] && kill -0 "$(cat "$CAM_PID")" 2>/dev/null; }
    case "${2:-status}" in
      start)
        cam_up && { echo "[jetson] cam server already running (pid $(cat "$CAM_PID"))"; exit 0; }
        [[ -e /dev/video0 ]] || { echo "[jetson] no /dev/video0: is the CSI camera's overlay enabled (jetson-io) and the ribbon in?"; exit 1; }
        # Restarted whenever it exits: a short or corrupt frame on the CSI link (Argus logs
        # "VI Error in frame ... PIX_SHORT", a loose or flexing ribbon) ends the stream cleanly,
        # and before this loop the camera stayed dead until someone ran cam start again
        # (2026-12-06, 25 min in). csi_camera.py reconnects by itself.
        setsid bash -c '
          while true; do
            echo "[cam] starting $(date +%T)"
            gst-launch-1.0 -q nvarguscamerasrc sensor-id=0 \
              ! "video/x-raw(memory:NVMM),width=1640,height=1232,framerate=30/1" \
              ! nvvidconv flip-method="$0" ! "video/x-raw(memory:NVMM),width=640,height=480" \
              ! nvjpegenc quality=80 ! videorate drop-only=true ! "image/jpeg,framerate=15/1" \
              ! multipartmux boundary=sortbotsframe ! tcpserversink host=127.0.0.1 port="$1" sync=false
            echo "[cam] pipeline exited ($?) $(date +%T); restarting in 2 s"
            sleep 2
          done' "$CAM_FLIP" "$CAM_PORT" >"$CAM_LOG" 2>&1 < /dev/null &
        echo $! > "$CAM_PID"
        sleep 3
        cam_up && echo "[jetson] cam server up (pid $(cat "$CAM_PID")) on 127.0.0.1:$CAM_PORT, log $CAM_LOG" \
               || { echo "[jetson] cam server died:"; tail -20 "$CAM_LOG"; exit 1; } ;;
      stop)
        # The loop and its gst-launch share a process group (setsid): stop both, or the
        # loop's next turn would start a fresh pipeline.
        cam_up && kill -- -"$(cat "$CAM_PID")" && echo "[jetson] cam server stopped" || echo "[jetson] cam server not running"
        rm -f "$CAM_PID" ;;
      status)
        cam_up && echo "[jetson] cam server running (pid $(cat "$CAM_PID"))" || echo "[jetson] cam server not running"
        [[ -f "$CAM_LOG" ]] && tail -5 "$CAM_LOG" ;;
      *) echo "usage: scripts/jetson.sh cam start | stop | status"; exit 2 ;;
    esac
    ;;

  vo)
    # gpu_odometry's tracker (scripts/cuvslam_server.py), on the HOST: cuVSLAM ships for
    # JetPack 6 only as a py3.10 wheel built against the host's CUDA 12.6, which the Jazzy
    # container has neither of. The wheel goes into models/.cuvslam (gitignored) on first start.
    VO_PID=/tmp/sortbots_vo_server.pid VO_LOG=/tmp/sortbots_vo_server.log
    VO_LIB="$REPO_ROOT/models/.cuvslam"
    VO_WHEEL_VER=17.0.1
    VO_WHEEL="cuvslam-${VO_WHEEL_VER}+cu12-cp310-cp310-manylinux_2_35_aarch64.whl"
    vo_up() { [[ -f "$VO_PID" ]] && kill -0 "$(cat "$VO_PID")" 2>/dev/null; }
    case "${2:-status}" in
      start)
        vo_up && { echo "[jetson] vo server already running (pid $(cat "$VO_PID"))"; exit 0; }
        if ! PYTHONPATH="$VO_LIB" /usr/bin/python3 -c 'import cuvslam' 2>/dev/null; then
          echo "[jetson] installing cuvslam $VO_WHEEL_VER into models/.cuvslam (NVIDIA's release wheel, ~110 MB)"
          cache="$HOME/.cache/sortbots/wheels"; mkdir -p "$cache"
          if [[ ! -f "$cache/$VO_WHEEL" ]]; then
            curl -fsSL -o "$cache/$VO_WHEEL.part" \
              "https://github.com/nvidia-isaac/cuVSLAM/releases/download/v$VO_WHEEL_VER/${VO_WHEEL/+/%2B}" || exit 1
            mv "$cache/$VO_WHEEL.part" "$cache/$VO_WHEEL"
          fi
          /usr/bin/python3 -m pip install -q --target "$VO_LIB" "$cache/$VO_WHEEL" || exit 1
        fi
        PYTHONPATH="$VO_LIB" setsid /usr/bin/python3 "$REPO_ROOT/scripts/cuvslam_server.py" \
          >"$VO_LOG" 2>&1 < /dev/null &
        echo $! > "$VO_PID"
        sleep 3
        vo_up && echo "[jetson] vo server up (pid $(cat "$VO_PID")), log $VO_LOG" \
              || { echo "[jetson] vo server died:"; tail -20 "$VO_LOG"; exit 1; } ;;
      stop)
        vo_up && kill "$(cat "$VO_PID")" && echo "[jetson] vo server stopped" || echo "[jetson] vo server not running"
        rm -f "$VO_PID" ;;
      status)
        vo_up && echo "[jetson] vo server running (pid $(cat "$VO_PID"))" || echo "[jetson] vo server not running"
        [[ -f "$VO_LOG" ]] && tail -5 "$VO_LOG" ;;
      *) echo "usage: scripts/jetson.sh vo start | stop | status"; exit 2 ;;
    esac
    ;;

  record)
    # A full recording (scripts/recording.py) of whatever runs now: a scenario from the
    # operator view, the Robot view's driving, or nothing but the drivers. The recorder runs
    # in the container (it needs ROS); tegrastats runs here beside it, since only the host
    # sees the power rails and EMC load. Stopping sends one SIGINT and waits for the bag,
    # the end-of-run graph and the map database copy to finish.
    REC_TS_PID=/tmp/sortbots_tegrastats.pid
    rec_up() { running && docker exec "$NAME" pgrep -f "scripts/recording.py record" >/dev/null 2>&1; }
    case "${2:-status}" in
      start)
        running || { echo "[jetson] container '$NAME' is not running:  scripts/jetson.sh console"; exit 1; }
        rec_up && { echo "[jetson] already recording:  scripts/jetson.sh record status"; exit 1; }
        name="${3:-$(date +%Y%m%d_%H%M%S)}"
        out="$REPO_ROOT/data/recordings/$name"
        [[ -e "$out/bag" ]] && { echo "[jetson] $out already holds a recording; pick another NAME"; exit 1; }
        mkdir -p "$out"
        /usr/bin/python3 "$SCRIPT_DIR/host_specs.py" --out "$REPO_ROOT/data/host/jetson_host.json" || true
        docker exec -d -w "$REPO_ROOT" "$NAME" bash -c \
          "source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; \
           exec python3 scripts/recording.py record --output '$out' ${*:4} >>'$out/recorder.out' 2>&1"
        if command -v tegrastats >/dev/null; then
          setsid tegrastats --interval 1000 --logfile "$out/tegrastats.log" >/dev/null 2>&1 < /dev/null &
          echo $! > "$REC_TS_PID"
        fi
        sleep 3
        if rec_up; then
          echo "[jetson] recording -> $out"
          echo "         stop: scripts/jetson.sh record stop   (raw RGB-D is ~1 GB a minute)"
        else
          echo "[jetson] the recorder did not start:"; tail -20 "$out/recorder.out" 2>/dev/null
          [[ -f "$REC_TS_PID" ]] && kill "$(cat "$REC_TS_PID")" 2>/dev/null; rm -f "$REC_TS_PID"
          exit 1
        fi ;;
      stop)
        if rec_up; then
          docker exec "$NAME" pkill -INT -f "scripts/recording.py record"
          echo -n "[jetson] finishing the recording"
          for _ in $(seq 240); do rec_up || break; echo -n .; sleep 1; done; echo
          rec_up && echo "[jetson] WARNING: the recorder is still finishing after 4 min; see its recorder.log"
        else
          echo "[jetson] not recording"
        fi
        [[ -f "$REC_TS_PID" ]] && kill "$(cat "$REC_TS_PID")" 2>/dev/null; rm -f "$REC_TS_PID"
        last=$(ls -1td "$REPO_ROOT"/data/recordings/*/ 2>/dev/null | head -1)
        [[ -n "$last" ]] && { tail -1 "$last/recorder.log" 2>/dev/null; du -sh "$last"; } ;;
      status)
        rec_up && echo "[jetson] recording" || echo "[jetson] not recording"
        last=$(ls -1td "$REPO_ROOT"/data/recordings/*/ 2>/dev/null | head -1)
        [[ -n "$last" ]] && { echo "  latest: $last ($(du -sh "$last" | cut -f1))"; tail -2 "$last/recorder.log" 2>/dev/null; }
        df -h "$REPO_ROOT" | tail -1 | awk '{print "  disk: " $4 " free of " $2}' ;;
      *) echo "usage: scripts/jetson.sh record start [NAME [recording.py record options]] | stop | status"; exit 2 ;;
    esac
    ;;

  logs)
    exec docker logs -f "$NAME"
    ;;

  stop)
    if running; then
      # run_console.sh stop takes the robot pipeline down too (it calls
      # run_robot.sh stop on this platform), then the container itself.
      docker exec "$NAME" bash "$REPO_ROOT/scripts/run_console.sh" stop || true
      # The container shares the host's /dev/shm (--ipc host): Fast DDS
      # segments of killed processes outlive it and stay in RAM. Clean the
      # zombies (segments no live process holds) before the container goes.
      docker exec "$NAME" bash -c "source /opt/ros/jazzy/setup.bash; fastdds shm clean" \
        >/dev/null 2>&1 || true
    fi
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    echo "[jetson] stopped."
    ;;

  status)
    if running; then echo "container : $NAME running"; else echo "container : not running"; fi
    if lsusb 2>/dev/null | grep -qi "8086:0b07"; then echo "camera    : D435 on USB"
    else echo "camera    : D435 NOT found on USB"; fi
    if curl -fsS -o /dev/null "http://localhost:$PORT/api/scenarios" 2>/dev/null; then
      echo "dashboard : $(dashboard_url)"
    else
      echo "dashboard : not answering on :$PORT"
    fi
    ;;

  update)
    # The Jetson's checkout is a deploy copy of BRANCH (default main): only
    # ever fast-forwarded, never merged into, so an update can't leave it
    # half-merged with nobody at a keyboard to fix it. Uncommitted tracked
    # changes block it — the machine is shared, and a switch or pull would
    # otherwise carry someone's edits along or refuse halfway.
    # Not at boot. A boot keeps the checkout as it was (branch and commit): the
    # robot comes back running what it ran, and a branch under test isn't swapped
    # for main by a power blip (2026-11-16). Older installs of
    # sortbots-console.service still call `update` before `console`; systemd sets
    # INVOCATION_ID for its services, so that call is recognised and skipped.
    if [[ -n "${INVOCATION_ID:-}" ]]; then
      echo "[jetson] boot: keeping $(git -C "$REPO_ROOT" branch --show-current) @ $(git -C "$REPO_ROOT" log --oneline -1) (update is manual)"
      exit 0
    fi
    branch="${2:-${SORTBOTS_BRANCH:-main}}"
    cd "$REPO_ROOT" || exit 1
    if ! git diff --quiet || ! git diff --cached --quiet; then
      echo "ERROR: uncommitted changes in $REPO_ROOT — commit or stash them first:"
      git status --short --untracked-files=no
      exit 1
    fi
    # A switch over files this user can't replace half-applies: HEAD moves,
    # those files keep the old branch's content (seen 2026-11-16 — other
    # users' files in a non-setgid checkout). Refuse up front instead.
    unwritable=$(find . -path ./.git -prune -o \( -type d ! -writable \) -print -quit 2>/dev/null)
    if [[ -n "$unwritable" ]]; then
      echo "ERROR: $unwritable (and maybe more) isn't writable by $USER — fix ownership first:"
      echo "       sudo scripts/jetson_host_setup.sh   (step 7 makes the checkout group-shared)"
      exit 1
    fi
    old=$(git rev-parse HEAD)
    git fetch origin "$branch" || exit 1
    if [[ "$(git branch --show-current)" != "$branch" ]]; then
      echo "[jetson] switching $(git branch --show-current) -> $branch"
      git switch "$branch" 2>/dev/null || git switch -c "$branch" --track "origin/$branch" || exit 1
    fi
    git merge --ff-only "origin/$branch" || {
      echo "ERROR: local $branch has diverged from origin/$branch; not touching it."; exit 1; }
    new=$(git rev-parse HEAD)
    if [[ "$old" == "$new" ]]; then
      echo "[jetson] already at $(git log --oneline -1)"
    else
      echo "[jetson] $(git log --oneline -1)"
    fi
    # git lfs (maps/) only if the host has it; the console doesn't need it.
    git lfs version >/dev/null 2>&1 && git lfs pull origin >/dev/null 2>&1 || true
    if [[ "$old" != "$new" ]] && ! git diff --quiet "$old" "$new" -- docker/jetson; then
      echo "[jetson] docker/jetson changed — rebuilding $IMAGE"
      docker build -t "$IMAGE" "$REPO_ROOT/docker/jetson" || exit 1
    fi
    # Restart only what was running: the new code is on disk, but the
    # container's processes still run the old. A stopped console stays stopped.
    if running; then
      "$0" stop && "$0" console
    fi
    ;;

  *)
    sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'
    [[ -z "${1:-}" || "${1:-}" == "-h" || "${1:-}" == "--help" ]] && exit 0
    exit 2
    ;;
# `update` rewrites this very file mid-run, and bash reads scripts as it goes:
# exiting on the same line as esac means nothing after the parsed case is ever
# read from the (possibly new) file.
esac; exit $?
