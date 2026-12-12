#!/usr/bin/env bash
# The fleet gateway on the operator laptop: everything the robots need from it
# and everything the operator sees of them, in one command.
#
#   scripts/gateway.sh build                 # the image (docker/gateway), once
#   scripts/gateway.sh start BUNDLE          # relay + gateway + console
#   scripts/gateway.sh status                # what runs, and the board in one line
#   scripts/gateway.sh request PICKUP DROPOFF   # a task, without the browser
#   scripts/gateway.sh logs                  # follow the gateway's fleet_tasks
#   scripts/gateway.sh stop
#
# BUNDLE is the gateway's folder from commsim.hw.deploy (docs/commsim.md).
# `start` runs:
#   - nodes/fleet_udp.py, the radio side (scripts/fleet_bridge.sh start BUNDLE)
#   - nodes/fleet_tasks.py --gateway: announces tasks, keeps /fleet/task_board,
#     with its tasks in $STATE_DIR so a restart does not orphan them
#   - rosbridge + webui/serve.py, read-only: open http://localhost:8081/. The
#     robot list, liveness, battery, tasks and alarms all come from the board.
# All on the bundle's ROS domain (42), localhost discovery only, so an Isaac
# sim on this laptop (domain 0) never sees the real fleet or the other way.
#
# Tasks name waypoints. The gateway reads this checkout's
# data/nav_waypoints.json ("real" set) and the robot reads its own: they must
# hold the same names at the same places. Copy the robot's file here before
# a demo (docs/commsim.md, "Demo").
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
IMAGE="${SORTBOTS_GATEWAY_IMAGE:-sortbots-gateway:jazzy}"
NAME=sortbots-gateway
STATE_DIR="${SORTBOTS_GATEWAY_STATE:-$HOME/.local/state/sortbots}"
PORT=8081

die() { echo "ERROR: $*" >&2; exit 1; }
up() { [[ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" == "true" ]]; }

# Run a command in the gateway container with ROS sourced. -i only with a
# stdin to pass, or `status` from a script would hang.
in_ros() { docker exec "$NAME" bash -c "source /opt/ros/jazzy/setup.bash && $1"; }

case "${1:-}" in
  build)
    docker build -t "$IMAGE" "$REPO_ROOT/docker/gateway"
    ;;
  start)
    [[ -n "${2:-}" ]] || die "usage: $0 start BUNDLE_DIR"
    b=$(realpath "$2")
    [[ "$(sed -n 's/^SORTBOTS_ROBOT_ID=//p' "$b/fleet.env" 2>/dev/null)" == "gateway" ]] \
      || die "$b is not the gateway's bundle (fleet.env SORTBOTS_ROBOT_ID)"
    dom=$(sed -n 's/^ROS_DOMAIN_ID=//p' "$b/fleet.env")
    docker image inspect "$IMAGE" >/dev/null 2>&1 || die "no $IMAGE: $0 build"
    up && { echo "[gateway] already running"; exit 0; }
    for p in $PORT 9090; do
      ss -ltn "sport = :$p" | grep -q LISTEN && die "port $p in use (a sim console? scripts/run_console.sh stop)"
    done
    "$SCRIPT_DIR/fleet_bridge.sh" start "$b" || exit 1
    mkdir -p "$STATE_DIR"
    # SORTBOTS_NAV_WAYPOINTS (nodes/waypoints.py) passes through: a demo can
    # point both ends at one copied file instead of the checkout's.
    wp=()
    if [[ -n "${SORTBOTS_NAV_WAYPOINTS:-}" ]]; then
      f=$(realpath "$SORTBOTS_NAV_WAYPOINTS")
      wp=(-e SORTBOTS_NAV_WAYPOINTS="$f" -v "$f:$f")
    fi
    docker rm -f "$NAME" >/dev/null 2>&1
    # FASTDDS_BUILTIN_TRANSPORTS=UDPv4: shared memory between this container
    # and the relay's dropped 92-100% of Status (2026-11-12, fleet_bridge.sh).
    # --init reaps: a killed child must not linger as a zombie.
    docker run -d --init --name "$NAME" --network host \
      --memory 1g --memory-swap 1g --user "$(id -u):$(id -g)" -e HOME=/tmp \
      -e ROS_DOMAIN_ID="$dom" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
      -e SORTBOTS_PLATFORM=real -e PYTHONUNBUFFERED=1 "${wp[@]}" \
      -v "$REPO_ROOT:$REPO_ROOT" -v "$STATE_DIR:$STATE_DIR" -v "$b:$b:ro" -w "$REPO_ROOT" \
      "$IMAGE" bash -c "source /opt/ros/jazzy/setup.bash
        python3 nodes/fleet_tasks.py --gateway --platform real --bundle '$b' \
            --state-file '$STATE_DIR/fleet_gateway.json' > /tmp/gateway.log 2>&1 &
        ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:=9090 \
            > /tmp/rosbridge.log 2>&1 &
        python3 webui/serve.py --port $PORT --platform real > /tmp/serve.log 2>&1 &
        wait -n; echo 'a gateway process exited:'; tail -5 /tmp/*.log; exit 1" >/dev/null || exit 1
    sleep 4
    up || { docker logs "$NAME" 2>&1 | tail -20; die "the gateway container exited"; }
    docker exec "$NAME" tail -n 3 /tmp/gateway.log
    echo "[gateway] running. Operator view: http://localhost:$PORT/   state: $STATE_DIR"
    ;;
  stop)
    docker rm -f "$NAME" >/dev/null 2>&1 && echo "[gateway] stopped"
    "$SCRIPT_DIR/fleet_bridge.sh" stop
    ;;
  status)
    rc=0
    "$SCRIPT_DIR/fleet_bridge.sh" status || rc=1
    if up; then
      echo "[gateway] running"
      # One board, summarised: is the link up, and what does the fleet hold?
      in_ros "timeout 4 ros2 topic echo --once --field data /fleet/task_board std_msgs/msg/String" \
        2>/dev/null | python3 -c '
import json, sys
raw = sys.stdin.read().strip()
if not raw:
    sys.exit("[board] nothing on /fleet/task_board yet")
b = json.loads(raw.splitlines()[0].strip("\x27\""))
for r in b["robots"]:
    print("[board] %s: %s, heard %s s ago, battery %s, owns %s" % (
        r["id"], "alive" if r["alive"] else "SILENT", r["last_heard_s"],
        r["battery_pct"], r["owned"]))
for t in b["tasks"]:
    print("[board] task %s %s->%s: %s %s" % (
        t["task_id"], t["pickup"], t["dropoff"], t["state"], t["owner"] or ""))
act = [a["text"] for a in b["alarms"] if a["active"]]
print("[board] %d robot(s), %d task(s), active alarms: %s" % (
    len(b["robots"]), len(b["tasks"]), act or "none"))
' || rc=1
    else
      echo "[gateway] not running"; rc=1
    fi
    exit $rc
    ;;
  request)
    [[ -n "${2:-}" && -n "${3:-}" ]] || die "usage: $0 request PICKUP DROPOFF"
    up || die "the gateway is not running"
    msg=$(python3 -c 'import json,sys; print(json.dumps({"data": json.dumps({"pickup": sys.argv[1], "dropoff": sys.argv[2]})}))' "$2" "$3")
    in_ros "ros2 topic pub --once -w 0 /fleet/task_request std_msgs/msg/String '$msg'" >/dev/null
    sleep 1
    docker exec "$NAME" grep -E "announced|rejected" /tmp/gateway.log | tail -1
    ;;
  logs)
    docker exec "$NAME" tail -n 50 -F /tmp/gateway.log
    ;;
  *)
    sed -n 2,25p "$0"; exit 2
    ;;
esac
