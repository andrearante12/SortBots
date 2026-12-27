#!/usr/bin/env bash
# The fleet topics on/off the mesh: the ONLY way ROS traffic leaves a host.
#
#   scripts/fleet_bridge.sh start BUNDLE     # background, logs in /tmp/sortbots_fleet_*.log
#   scripts/fleet_bridge.sh stop | status
#   scripts/fleet_bridge.sh relay BUNDLE     # nodes/fleet_udp.py, foreground
#   scripts/fleet_bridge.sh run   BUNDLE     # zenoh bridge, foreground (only if the bundle has one)
#   scripts/fleet_bridge.sh install          # fetch the pinned bridge binary (laptop; the Jetson image has it)
#
# BUNDLE is one node's folder from commsim.hw.deploy (docs/commsim.md).
# fleet_udp.json lists the topics nodes/fleet_udp.py carries as UDP between
# the hosts; with base.yaml's transports that is all three (/fleet/status,
# /fleet/tasks, /fleet/intent) and the bundle has no bridge.json5, so no
# zenoh bridge runs. A bundle generated with tasks_transport or
# status_transport tcp also has a bridge.json5 for the rest, and `start`
# then runs zenoh-bridge-ros2dds as well. fleet.env says which ROS domain the
# local stack is on and which --robot-id this host must run.
#
# The relay runs with fleet.env's SORTBOTS_ROBOT_ID — NOT the bundle's folder
# name: robot_1's bundle is the host that runs robot_0. Where this host has
# no ROS (the gateway laptop) it runs in a ros:jazzy-ros-base container on
# the host network.
#
# Robots: run it INSIDE the Jazzy container (scripts/jetson.sh bridge ...).
# (1.10.1 needed glibc 2.38 and the JetPack 6 host has 2.35; 1.5.1 is only
# verified in the container.)
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 1.5.1, not 1.10.x: 1.6+ leaks a route every time a remote subscriber goes
# away and comes back (upstream #722/#570/#700, fix in unmerged PR #738), so
# each restart or session drop adds one more copy of every fleet message —
# measured 2026-11-12: 1x, 2x, ... 7x on 1.10.1, 1x every run on 1.5.1.
# Wi-Fi blips drop the session several times a day, so on 1.10.x the copies
# (and the airtime) only grow. Move up once #738 is in a release.
# 1.5.1 has the mirror bug: after a remote subscriber restarts (or a reroute
# stalls the session) it stops delivering to that host for good, until the
# far bridge restarts (2026-11-13). That is why the default bundles have no
# bridge at all (nodes/fleet_udp.py); this is only for tcp transports.
VERSION=1.5.1
# sha256 of the release's standalone zips (GitHub's asset digests, checked
# 2026-11-12). The aarch64 one is repeated in docker/jetson/Dockerfile
# (outside its build context).
declare -A SHA256=(
  [x86_64]=abb86124d0650e8aaa39959d066b54931893bd34db326c287362fc88b2697dd8
  [aarch64]=9bced19b07ea902c72ae403f2ab7221bb12f6378fb9fce4de4c9018f0cb78cdb
)
INSTALL_DIR="${SORTBOTS_BRIDGE_DIR:-$HOME/.local/share/sortbots/zenoh-bridge-ros2dds-$VERSION}"
LOG=/tmp/sortbots_fleet_bridge.log
PIDFILE=/tmp/sortbots_fleet_bridge.pid
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_SETUP=/opt/ros/jazzy/setup.bash
RELAY_LOG=/tmp/sortbots_fleet_udp.log
RELAY_PIDFILE=/tmp/sortbots_fleet_udp.pid
RELAY_CONTAINER=sortbots-fleet-udp
RELAY_IMAGE="${SORTBOTS_RELAY_IMAGE:-ros:jazzy-ros-base}"

find_bin() {
  local c
  for c in "${SORTBOTS_ZENOH_BRIDGE:-}" /opt/zenoh-bridge-ros2dds/zenoh-bridge-ros2dds \
           "$INSTALL_DIR/zenoh-bridge-ros2dds"; do
    [[ -n "$c" && -x "$c" ]] && { echo "$c"; return 0; }
  done
  echo "ERROR: no zenoh-bridge-ros2dds: scripts/fleet_bridge.sh install" >&2
  return 1
}

check_bundle() {
  local b="$1"
  [[ -f "$b/fleet_udp.json" && -f "$b/fleet.env" ]] || {
    echo "ERROR: $b has no fleet_udp.json/fleet.env — regenerate it with commsim.hw.deploy" >&2; exit 1; }
  # Relay and bridge both bind this host's fleet address; without it (netplan
  # not applied, router unplugged) they fail with a less obvious error.
  local ip
  ip=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["bind"].rsplit(":",1)[0])' "$b/fleet_udp.json")
  ip route get "$ip" 2>/dev/null | grep -q '^local ' || {
    echo "ERROR: this host has no $ip — run the bundle's apply-host.sh and plug into the router" >&2; exit 1; }
}

run_bridge() {
  local b="$1" bin
  bin=$(find_bin) || exit 1
  check_bundle "$b"
  # No CYCLONEDDS_URI. 1.10.1 needed Cyclone pinned to loopback (its
  # LOCALHOST mode advertised the campus Wi-Fi and Fast DDS never answered,
  # 2026-10-15), but 1.5.1 with that override discovers NO local node, with or
  # without an explicit 127.0.0.1 peer (2026-11-12). Without it, 1.5.1's
  # LOCALHOST mode joins no DDS multicast group on any interface (ip maddr,
  # laptop and Jetson) and fleet topics cross both ways.
  unset CYCLONEDDS_URI
  # Else it assumes 'iron' for the ros_discovery_info format.
  export ROS_DISTRO=jazzy
  echo "[fleet_bridge] $(grep -h '^SORTBOTS_ROBOT_ID=\|^ROS_DOMAIN_ID=' "$b/fleet.env" | tr '\n' ' ')"
  exec "$bin" -c "$b/bridge.json5"
}

# kill -0 succeeds on a zombie: in a container whose PID 1 never reaps (sleep
# infinity), a killed relay stayed <defunct>, `start` said "already running"
# and Status stopped for good (2026-11-13). A zombie is not running.
alive() { local s; s=$(ps -o stat= -p "$1" 2>/dev/null); [[ -n "$s" && "$s" != Z* ]]; }

env_get() { sed -n "s/^$2=//p" "$1/fleet.env" | head -1; }

# The generator splits the fleet topics between the two
# (commsim/core/fleet.py udp_topics): reading the bundle, not base.yaml,
# keeps a topic from ever crossing by both, or neither.
relay_needed() {
  python3 -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1])).get("topics") else 1)' "$1/fleet_udp.json"
}
bridge_needed() { [[ -f "$1/bridge.json5" ]]; }

run_relay() {
  local b="$1" id dom
  id=$(env_get "$b" SORTBOTS_ROBOT_ID); dom=$(env_get "$b" ROS_DOMAIN_ID)
  [[ -n "$id" && -n "$dom" && -f "$b/fleet_udp.json" ]] || {
    echo "ERROR: $b needs SORTBOTS_ROBOT_ID/ROS_DOMAIN_ID in fleet.env and fleet_udp.json" >&2; exit 1; }
  [[ -f "$ROS_SETUP" ]] || { echo "ERROR: no $ROS_SETUP here" >&2; exit 1; }
  export ROS_DOMAIN_ID="$dom"
  # Same discovery as the robot container (scripts/jetson.sh): the relay's
  # ROS side is this host only; its UDP side binds the fleet address only.
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  echo "[fleet_udp] SORTBOTS_ROBOT_ID=$id ROS_DOMAIN_ID=$dom"
  # ROS sourced in its own shell (never in the caller's: see CLAUDE.md), with
  # system python first so conda's python3 can't shadow rclpy.
  exec bash -c 'source "$0" && export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$PATH \
    && exec python3 "$1" --robot-id "$2" --bundle "$3"' \
    "$ROS_SETUP" "$REPO_ROOT/nodes/fleet_udp.py" "$id" "$b"
}

relay_running() {
  if [[ -f "$ROS_SETUP" ]]; then
    [[ -f "$RELAY_PIDFILE" ]] && alive "$(cat "$RELAY_PIDFILE")"
  else
    [[ "$(docker inspect -f '{{.State.Running}}' "$RELAY_CONTAINER" 2>/dev/null)" == "true" ]]
  fi
}

start_relay() {
  local b="$1"
  relay_running && { echo "[fleet_udp] already running"; return 0; }
  if [[ -f "$ROS_SETUP" ]]; then
    setsid "$SCRIPT_DIR/fleet_bridge.sh" relay "$b" > "$RELAY_LOG" 2>&1 < /dev/null &
    echo $! > "$RELAY_PIDFILE"
  elif command -v docker >/dev/null; then
    # No ROS on this host. FASTDDS_BUILTIN_TRANSPORTS=UDPv4: Fast DDS
    # shared memory between separate containers dropped 92-100% of Status
    # (2026-11-12), so the relay must not depend on it to reach other
    # containers' nodes (the gateway's fleet_tasks).
    docker rm -f "$RELAY_CONTAINER" >/dev/null 2>&1
    docker run -d --rm --name "$RELAY_CONTAINER" --network host \
      --memory 512m --memory-swap 512m --user "$(id -u):$(id -g)" -e HOME=/tmp \
      -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
      -v "$REPO_ROOT:$REPO_ROOT:ro" -v "$b:$b:ro" -w "$REPO_ROOT" \
      "$RELAY_IMAGE" "$REPO_ROOT/scripts/fleet_bridge.sh" relay "$b" >/dev/null || return 1
  else
    echo "ERROR: nodes/fleet_udp.py needs ROS ($ROS_SETUP) or docker on this host"; return 1
  fi
  sleep 3
  relay_running || { echo "ERROR: fleet_udp exited:"; relay_logs | tail -20; return 1; }
  echo "[fleet_udp] running (log: $(relay_where))"
}

relay_logs() { if [[ -f "$ROS_SETUP" ]]; then cat "$RELAY_LOG" 2>/dev/null; else docker logs "$RELAY_CONTAINER" 2>&1; fi; }
relay_where() { if [[ -f "$ROS_SETUP" ]]; then echo "$RELAY_LOG"; else echo "docker logs $RELAY_CONTAINER"; fi; }

stop_relay() {
  if [[ -f "$ROS_SETUP" ]]; then
    relay_running && kill "$(cat "$RELAY_PIDFILE")"
    rm -f "$RELAY_PIDFILE"
  elif command -v docker >/dev/null; then
    docker rm -f "$RELAY_CONTAINER" >/dev/null 2>&1
  fi
}

running() { [[ -f "$PIDFILE" ]] && alive "$(cat "$PIDFILE")"; }

case "${1:-}" in
  install)
    arch=$(uname -m)
    [[ -n "${SHA256[$arch]:-}" ]] || { echo "ERROR: no pinned build for $arch"; exit 1; }
    zip="zenoh-plugin-ros2dds-$VERSION-$arch-unknown-linux-gnu-standalone.zip"
    tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
    curl -fsSL -o "$tmp/$zip" \
      "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/$VERSION/$zip" || exit 1
    echo "${SHA256[$arch]}  $tmp/$zip" | sha256sum -c --quiet - || { echo "ERROR: checksum mismatch"; exit 1; }
    mkdir -p "$INSTALL_DIR" && unzip -oq "$tmp/$zip" -d "$INSTALL_DIR" || exit 1
    "$INSTALL_DIR/zenoh-bridge-ros2dds" --version 2>/dev/null | tail -1
    ;;
  run)
    [[ -n "${2:-}" ]] || { echo "usage: $0 run BUNDLE_DIR"; exit 2; }
    bridge_needed "$2" || { echo "ERROR: $2 has no bridge.json5: fleet_udp carries every fleet topic" >&2; exit 1; }
    run_bridge "$2"
    ;;
  relay)
    [[ -n "${2:-}" ]] || { echo "usage: $0 relay BUNDLE_DIR"; exit 2; }
    run_relay "$(realpath "$2")"
    ;;
  start)
    [[ -n "${2:-}" ]] || { echo "usage: $0 start BUNDLE_DIR"; exit 2; }
    b=$(realpath "$2")
    check_bundle "$b"
    if ! bridge_needed "$b"; then
      # A bridge left running from an older bundle would carry the same
      # topics again: every peer would get every message twice.
      running && { kill "$(cat "$PIDFILE")"; echo "[fleet_bridge] stopped: this bundle has no bridge.json5"; }
      rm -f "$PIDFILE"
    elif running; then
      echo "[fleet_bridge] already running (pid $(cat "$PIDFILE"))"
    else
      find_bin >/dev/null || exit 1
      setsid "$SCRIPT_DIR/fleet_bridge.sh" run "$b" > "$LOG" 2>&1 < /dev/null &
      echo $! > "$PIDFILE"
      sleep 2
      running || { echo "ERROR: bridge exited:"; tail -20 "$LOG"; exit 1; }
      echo "[fleet_bridge] running (pid $(cat "$PIDFILE"), log $LOG)"
    fi
    if relay_needed "$b"; then
      start_relay "$b" || exit 1
    else
      echo "[fleet_udp] the bridge carries every fleet topic (all transports tcp): no UDP relay"
    fi
    ;;
  stop)
    running && kill "$(cat "$PIDFILE")"
    rm -f "$PIDFILE"
    stop_relay
    echo "[fleet_bridge] stopped (fleet_udp and bridge)"
    ;;
  status)
    rc=0
    if relay_running; then echo "[fleet_udp] running (log: $(relay_where))"; else echo "[fleet_udp] not running"; rc=1; fi
    if running; then echo "[fleet_bridge] running (pid $(cat "$PIDFILE"))"; else echo "[fleet_bridge] not running"; fi
    exit $rc
    ;;
  *)
    sed -n 2,26p "$0"; exit 2
    ;;
esac
