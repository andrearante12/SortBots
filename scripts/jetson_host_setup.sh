#!/usr/bin/env bash
# One-time Jetson host setup so the robot comes back by itself after any
# reboot or power cut: on Wi-Fi, on the tailnet, and serving the dashboard.
#
#   sudo scripts/jetson_host_setup.sh [WIFI_CONNECTION]   # default: eduroam
#
# Idempotent — rerun it after pulling a new version. It never touches Wi-Fi
# credentials: the NetworkManager profile must already exist and work.
# What it installs, and the failure each piece prevents (all seen 2026-11-16):
#
#  1. Wi-Fi profile: retry forever. NM's default gives up after 4 failed
#     attempts and leaves the robot offline until someone reboots it.
#  2. Wi-Fi power save off. With it on, an idle Jetson stops answering
#     inbound SSH/Tailscale until it sends something itself.
#  3. Persistent journal. The default is RAM-only, so the logs of whatever
#     took the robot down vanish with the reboot that brings it back.
#  4. tailscaled after network-online. Started before Wi-Fi, its first login
#     fails and backs off; with the clock-jump of a board that has no RTC
#     battery (it boots at the last saved time, then NTP jumps it) the robot
#     sat off the tailnet ~2 min after Wi-Fi was already up.
#  5. sortbots-net-watchdog.timer: every minute, re-up Wi-Fi if it's down,
#     restart tailscaled if it has been offline two checks running.
#  6. sortbots-console.service: `scripts/jetson.sh console` at boot as the
#     repo's owner, so http://<jetson>:8081/ is up without anyone logging in,
#     on whatever branch and commit are checked out. Boot never pulls: a power
#     blip must not swap a branch under test for main (2026-11-16). Update by
#     hand with `scripts/jetson.sh update [BRANCH]`.
#  8. sortbots-efi-watchdog.service: about 1 boot in 4 (2026-11-16), a call into the board's
#     UEFI firmware (efi_rts_wq) never returns. It pins a CPU in the kernel, tailscaled hangs
#     unkillably behind it, and the console waits on tailscaled, so the robot looks alive (LED,
#     fan, Wi-Fi) but is unreachable. The service follows the kernel log for that one signature
#     and forces a reboot (sysrq b; with the firmware lock held, the kernel resets through PSCI
#     instead), logging each one to /var/lib/sortbots/efi-resets.log first. The reboot watchdog
#     also drops to 60 s: a reboot stuck the same way waited out systemd's 10 min default.
#     Don't reach for `efi=noruntime` instead: with it this board never got as far as the
#     journal (2026-11-28); it took a firmware reflash and an initrd boot to undo.
#  9. logind keeps the owner's shared memory. The robot stack runs as the owner, but in a
#     system service, not a login: with logind's default RemoveIPC=yes, the moment the
#     owner's last SSH session closed, logind deleted every /dev/shm file of theirs, Fast DDS's
#     live segments included. Nodes already talking kept going; anything that joined later
#     (rosbridge's restarts, a page, `ros2 topic echo`) found the publishers and got no data.
#     That was the "stuck after boot" seen since 2026-11-16 (found 2026-11-19). Lingering
#     keeps the owner logged in for logind's purposes; RemoveIPC=no covers the rest.
# 10. sortbots-poweroff.path: the operator view's Power off button. The console's container has
#     no say over the host, so serve.py drops data/poweroff.request and this shuts the Jetson
#     down cleanly. Pulling the battery instead risks what it is writing, and doing it to a
#     Jetson that is still booting counts as a failed boot: after a few in a row the firmware
#     marked the SD system unbootable ("OS chain A status" in its setup menu) and booted a
#     recovery kernel that hung (2026-11-29). Only a fresh request counts, so a file left by a
#     power cut can't shut the robot down on its next boot.
#  7. The checkout is shared by every user (all in the owner's group), but
#     without setgid dirs each user's new files land in THEIR group: 247 of
#     liam's files were unwritable to andre, and a branch switch half-applied
#     — HEAD moved, those files didn't. Group-own everything, g+rwX, setgid
#     dirs, and core.sharedRepository so .git stays shared too.
set -euo pipefail

[[ $(id -u) == 0 ]] || { echo "run with sudo: sudo $0 $*"; exit 1; }
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="${SORTBOTS_REPO:-$(cd "$SCRIPT_DIR/.." && pwd)}"
# Run from a copy (/tmp/setup.sh), "the repo" was / and step 7 ran chgrp -R over the whole
# filesystem as root (2026-11-19). Refuse anything that isn't a SortBots checkout.
if [[ ! -d "$REPO_ROOT/.git" || ! -x "$REPO_ROOT/scripts/jetson.sh" ]]; then
  echo "[setup] $REPO_ROOT is not a SortBots checkout: run scripts/jetson_host_setup.sh from"
  echo "        the repo, or set SORTBOTS_REPO=/path/to/SortBots for a copy of this script."
  exit 1
fi
OWNER="$(stat -c %U "$REPO_ROOT")"
WIFI="${1:-eduroam}"
WIFI_DEV="$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')"

echo "[setup] repo $REPO_ROOT (owner $OWNER), wifi '$WIFI' on ${WIFI_DEV:-?}"

# 1 + 2 ----------------------------------------------------------------------
nmcli -t -f NAME con show | grep -qx "$WIFI" || {
  echo "ERROR: no NetworkManager connection '$WIFI' — create and test it first"; exit 1; }
nmcli con modify "$WIFI" connection.autoconnect yes connection.autoconnect-retries 0 \
  connection.autoconnect-priority 10 802-11-wireless.powersave 2
cat > /etc/NetworkManager/conf.d/99-sortbots-wifi-powersave.conf <<'EOF'
[connection]
wifi.powersave = 2
EOF
[[ -n "$WIFI_DEV" ]] && iw dev "$WIFI_DEV" set power_save off 2>/dev/null || true

# 3 --------------------------------------------------------------------------
mkdir -p /etc/systemd/journald.conf.d /var/log/journal
cat > /etc/systemd/journald.conf.d/sortbots-persistent.conf <<'EOF'
[Journal]
Storage=persistent
SystemMaxUse=300M
EOF
systemd-tmpfiles --create --prefix /var/log/journal
systemctl restart systemd-journald
# A restart alone keeps writing to /run until the next boot; flush moves it now.
journalctl --flush

# 4 --------------------------------------------------------------------------
systemctl enable NetworkManager-wait-online.service >/dev/null 2>&1 || true
mkdir -p /etc/systemd/system/tailscaled.service.d
cat > /etc/systemd/system/tailscaled.service.d/sortbots-wait-online.conf <<'EOF'
[Unit]
Wants=network-online.target
After=network-online.target time-sync.target
EOF

# 5 --------------------------------------------------------------------------
cat > /usr/local/sbin/sortbots-net-watchdog <<EOF
#!/bin/bash
# Installed by $REPO_ROOT/scripts/jetson_host_setup.sh — edit that, not this.
WIFI='$WIFI'; DEV='$WIFI_DEV'; FLAG=/run/sortbots-net-watchdog.offline
if ! nmcli -t -f DEVICE,STATE dev | grep -q "^\$DEV:connected\$"; then
    # dev connect, not con up \$WIFI: NM picks the best saved network in range,
    # so a robot carried somewhere without \$WIFI still joins the others.
    logger -t net-watchdog "\$DEV not connected, asking NetworkManager to reconnect"
    nmcli radio wifi on
    timeout 60 nmcli dev connect "\$DEV" >/dev/null 2>&1 || true
    exit 0
fi
iw dev "\$DEV" set power_save off 2>/dev/null || true
# Two offline checks in a row before acting: one can be a login in progress.
if tailscale status --json 2>/dev/null | python3 -c 'import sys,json; sys.exit(0 if json.load(sys.stdin)["Self"].get("Online", True) else 1)'; then
    rm -f "\$FLAG"
elif [[ -e "\$FLAG" ]]; then
    logger -t net-watchdog "tailscale offline for 2 checks with wifi up, restarting tailscaled"
    rm -f "\$FLAG"; systemctl restart tailscaled
else
    touch "\$FLAG"
fi
EOF
chmod 755 /usr/local/sbin/sortbots-net-watchdog
cat > /etc/systemd/system/sortbots-net-watchdog.service <<'EOF'
[Unit]
Description=SortBots: keep Wi-Fi and Tailscale up
After=NetworkManager.service tailscaled.service
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/sortbots-net-watchdog
EOF
cat > /etc/systemd/system/sortbots-net-watchdog.timer <<'EOF'
[Unit]
Description=SortBots: network watchdog every 30 s
[Timer]
OnBootSec=45
OnUnitActiveSec=30
[Install]
WantedBy=timers.target
EOF

# 6 --------------------------------------------------------------------------
# oneshot + RemainAfterExit: jetson.sh console starts a detached container and
# returns. Docker owns the process from there; the unit just says "started".
cat > /etc/systemd/system/sortbots-console.service <<EOF
[Unit]
Description=SortBots dashboard console (docker container 'sortbots')
Wants=network-online.target tailscaled.service
After=network-online.target docker.service tailscaled.service
Requires=docker.service
[Service]
Type=oneshot
RemainAfterExit=yes
User=$OWNER
WorkingDirectory=$REPO_ROOT
ExecStart=$REPO_ROOT/scripts/jetson.sh console
ExecStop=$REPO_ROOT/scripts/jetson.sh stop
TimeoutStartSec=120
[Install]
WantedBy=multi-user.target
EOF

# 7 --------------------------------------------------------------------------
GROUP="$(stat -c %G "$REPO_ROOT")"
chgrp -R "$GROUP" "$REPO_ROOT"
chmod -R g+rwX "$REPO_ROOT"
find "$REPO_ROOT" -type d -exec chmod g+s {} +
sudo -u "$OWNER" git -C "$REPO_ROOT" config core.sharedRepository group

# 8 --------------------------------------------------------------------------
mkdir -p /var/lib/sortbots /etc/systemd/system.conf.d
cat > /usr/local/sbin/sortbots-efi-watchdog <<'WDOG'
#!/bin/bash
# Installed by scripts/jetson_host_setup.sh (step 8): edit that, not this.
# Waits for the kernel's RCU stall report naming the UEFI runtime-services workqueue (a firmware
# call that never returned), then forces a reboot. Nothing else triggers it.
# The stall dump's own line, not the bare word: systemd can log a unit's start message into the
# kernel log early in boot, and a unit description mentioning the word would trigger this.
# /dev/kmsg itself, not `dmesg --follow | grep`: into a pipe dmesg block-buffers, the stall
# line never reached grep, and a hung boot (2026-11-19 15:15) sat unreachable with this running.
# A read can end with EPIPE when the ring buffer wraps; open it again (a match is this boot's).
# Through cat, not `grep < /dev/kmsg`: grep lseeks its stdin (SEEK_CUR), /dev/kmsg answers
# EINVAL, and grep quit with "Invalid argument" every second, so this never caught a stall
# (found 2026-11-28, after a week of hung boots). cat only reads, one record at a time, so
# nothing sits in a buffer; the process substitution keeps bash from waiting on cat after a match.
until grep -m1 -q "Workqueue: efi_rts_wq" < <(cat /dev/kmsg); do sleep 1; done
# The reboot first, on a timer: anything below may block behind the same stuck firmware call.
( sleep 10; echo b > /proc/sysrq-trigger ) &
echo "$(date -Is) uptime $(cut -d' ' -f1 /proc/uptime)s: efi_rts_wq stall, forced reboot" >> /var/lib/sortbots/efi-resets.log
timeout 3 logger -p user.crit -t efi-watchdog "UEFI runtime call stuck (efi_rts_wq RCU stall): forcing a reboot"
timeout 3 journalctl --sync 2>/dev/null; echo s > /proc/sysrq-trigger; sleep 2
echo b > /proc/sysrq-trigger
WDOG
chmod 755 /usr/local/sbin/sortbots-efi-watchdog
cat > /etc/systemd/system/sortbots-efi-watchdog.service <<'UNIT'
[Unit]
Description=SortBots: reboot when a UEFI firmware call hangs
After=local-fs.target systemd-journald.service
[Service]
Type=simple
ExecStart=/usr/local/sbin/sortbots-efi-watchdog
Restart=on-failure
[Install]
WantedBy=multi-user.target
UNIT
# 9 --------------------------------------------------------------------------
mkdir -p /etc/systemd/logind.conf.d
cat > /etc/systemd/logind.conf.d/sortbots-keep-ipc.conf <<'CONF'
[Login]
# The robot stack's Fast DDS segments in /dev/shm belong to the owner; don't delete them
# when the owner's last SSH session closes (scripts/jetson_host_setup.sh step 9).
RemoveIPC=no
CONF
loginctl enable-linger "$OWNER"

cat > /etc/systemd/system.conf.d/sortbots-watchdog.conf <<'CONF'
[Manager]
# A reboot stuck in the firmware waited out the 10 min default before the hardware reset it.
RebootWatchdogSec=60s
CONF

# 10 -------------------------------------------------------------------------
REQUEST="$REPO_ROOT/data/poweroff.request"
cat > /usr/local/sbin/sortbots-poweroff <<PWR
#!/bin/sh
# Installed by scripts/jetson_host_setup.sh (step 10): edit that, not this.
f="$REQUEST"
t=\$(stat -c %Y "\$f" 2>/dev/null) || exit 0
rm -f "\$f"   # first, always: a request left in place would fire again on the next boot
age=\$(( \$(date +%s) - t ))
# Older than two minutes, or from the "future": left over from before a power cut, or written
# before this was installed. This board has no RTC battery and boots at the last saved time
# until NTP jumps it, so an old file can look like either.
if [ "\$age" -lt -5 ] || [ "\$age" -gt 120 ]; then
  logger -t sortbots-poweroff "ignored a stale power-off request (\${age}s old)"
  exit 0
fi
logger -t sortbots-poweroff "power off requested from the operator view"
sleep 3   # the page's answer, and the session's own stop, get out first
systemctl poweroff
PWR
chmod 755 /usr/local/sbin/sortbots-poweroff
cat > /etc/systemd/system/sortbots-poweroff.service <<'UNIT'
[Unit]
Description=SortBots: power off when the operator view asks
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/sortbots-poweroff
UNIT
cat > /etc/systemd/system/sortbots-poweroff.path <<UNIT
[Unit]
Description=SortBots: watch for the operator view's power-off request
[Path]
PathExists=$REQUEST
[Install]
WantedBy=multi-user.target
UNIT

systemctl daemon-reload
systemctl reload NetworkManager
systemctl enable docker tailscaled >/dev/null
systemctl enable --now sortbots-net-watchdog.timer
systemctl enable sortbots-console.service
systemctl enable sortbots-efi-watchdog.service >/dev/null
systemctl enable --now sortbots-poweroff.path >/dev/null
# restart, not --now: a rerun rewrites the script, and --now leaves the old copy running
systemctl restart sortbots-efi-watchdog.service
systemctl daemon-reexec   # picks up RebootWatchdogSec
# Start it now too, unless a console is already up (jetson.sh console is a
# no-op then, so this is safe either way).
systemctl start sortbots-console.service || echo "WARNING: console didn't start — journalctl -u sortbots-console"

echo "[setup] done:"
echo "  wifi     : $(nmcli -g connection.autoconnect,connection.autoconnect-retries con show "$WIFI" | tr '\n' ' ')(autoconnect, retries 0=forever)"
echo "  journal  : $(ls -d /var/log/journal/*/ >/dev/null 2>&1 && echo persistent || echo 'NOT persistent yet')"
echo "  watchdog : $(systemctl is-active sortbots-net-watchdog.timer)"
echo "  console  : $(systemctl is-enabled sortbots-console.service), $(systemctl is-active sortbots-console.service)"
echo "  keep ipc : linger $(loginctl show-user "$OWNER" -p Linger --value), RemoveIPC=no from the next logind start"
echo "  efi wdog : $(systemctl is-active sortbots-efi-watchdog.service) (forced reboots so far: $(wc -l < /var/lib/sortbots/efi-resets.log 2>/dev/null || echo 0))"
echo "  poweroff : $(systemctl is-active sortbots-poweroff.path) (operator view → REAL chip → Power off)"
echo "Also: Tailscale admin console → Machines → $(hostname) → Disable key expiry."
