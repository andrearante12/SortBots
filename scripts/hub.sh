#!/usr/bin/env bash
# The fleet hub: one operator view for every real robot (serve.py --hub, webui/hub.py).
#
#   scripts/hub.sh start     # serve it on :8081, in the background (log /tmp/sortbots_hub.log)
#   scripts/hub.sh stop | status | logs
#   scripts/hub.sh install   # a systemd --user service, so it comes back after a reboot
#                            # (needs `loginctl enable-linger $USER` once, as root)
#
# Runs on any machine on the tailnet with python3 + PyYAML + NumPy (nucbox, 2026-12-06): no ROS,
# no docker. The robots are configs/consoles.yaml's real entries with a `robot:`; the page
# connects to each robot's rosbridge (<its console host>:9090) itself, so the browser needs the
# tailnet too. Each robot keeps its own console for scenarios, maps and power.
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PORT="${SORTBOTS_HUB_PORT:-8081}"
LOG=/tmp/sortbots_hub.log
PID=/tmp/sortbots_hub.pid
UNIT="$HOME/.config/systemd/user/sortbots-hub.service"

up() { [[ -f "$PID" ]] && kill -0 "$(cat "$PID")" 2>/dev/null; }
url() {
  local dns
  dns=$(tailscale status --self --json 2>/dev/null | python3 -c 'import json,sys; print(json.load(sys.stdin)["Self"]["DNSName"].rstrip("."))' 2>/dev/null)
  echo "http://${dns:-$(hostname)}:$PORT/"
}

case "${1:-status}" in
  start)
    up && { echo "[hub] already running (pid $(cat "$PID")): $(url)"; exit 0; }
    # System python, not a conda one that happens to lead PATH (CLAUDE.md): serve.py needs
    # only PyYAML and NumPy, which the distro's python3 has.
    setsid /usr/bin/python3 "$REPO_ROOT/webui/serve.py" --hub --port "$PORT" >"$LOG" 2>&1 < /dev/null &
    echo $! > "$PID"
    sleep 2
    up && echo "[hub] up (pid $(cat "$PID")): $(url)" || { echo "[hub] died:"; tail -20 "$LOG"; exit 1; } ;;
  run)    # foreground, for the systemd unit
    exec /usr/bin/python3 "$REPO_ROOT/webui/serve.py" --hub --port "$PORT" ;;
  stop)
    up && kill "$(cat "$PID")" && echo "[hub] stopped" || echo "[hub] not running"
    rm -f "$PID" ;;
  status)
    if up; then echo "[hub] running (pid $(cat "$PID")): $(url)"
    elif systemctl --user is-active --quiet sortbots-hub 2>/dev/null; then echo "[hub] running (systemd): $(url)"
    else echo "[hub] not running"; fi ;;
  logs)
    [[ -f "$LOG" ]] && tail -f "$LOG" || journalctl --user -u sortbots-hub -f ;;
  install)
    mkdir -p "$(dirname "$UNIT")"
    cat > "$UNIT" <<EOF
[Unit]
Description=SortBots fleet hub (one operator view for every robot)
After=network-online.target

[Service]
ExecStart=$REPO_ROOT/scripts/hub.sh run
Restart=on-failure
RestartSec=3

[Install]
WantedBy=default.target
EOF
    "$0" stop >/dev/null 2>&1
    systemctl --user daemon-reload && systemctl --user enable --now sortbots-hub
    echo "[hub] installed: $(url)"
    loginctl show-user "$USER" -p Linger 2>/dev/null | grep -q yes || \
      echo "[hub] for it to start at boot with nobody logged in: sudo loginctl enable-linger $USER" ;;
  *) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
