#!/usr/bin/env bash
# One navigation test on the robot, always recorded: a rosbag of the run plus the load on
# every process, saved under data/recordings/nav_<time>_<LABEL>/, then the CPU summary.
# Run on the Jetson HOST with a --nav scenario up (real_nav), standing or while a goal runs.
#
#   scripts/nav_test.sh LABEL [--seconds 60] [--full] [-- recording.py record options]
#   scripts/nav_test.sh base_standing
#   scripts/nav_test.sh base_driving --seconds 90      # queue the goal, then start this
#
# No test without a bag: the recording is checked once it stops (a closed bag, a complete
# manifest), and a test that saved none exits 3 instead of printing numbers nobody can go
# back to. Compare two tests with
#   scripts/recording.py load data/recordings/<before> data/recordings/<after>
#
# Default recording: every topic but camera/rgb and camera/depth, uncompressed, no map
# database copy (--no-images --no-compress --no-db). The raw images are ~1 GB a minute and
# recording them costs a core for zstd or an SD card that can't keep up without it
# (docs/recording.md), which would be measured as the stack's load. Everything navigation
# reads and writes is still in: /tf, odometry, the obstacle cloud, both costmaps, the plan,
# the cmd_vel chain, the collision monitor's state, task status, /rosout and every node's
# parameters. --full records the images too (and the database), for a run to replay through
# the stack; compare CPU only between tests recorded the same way.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

LABEL=""; SECONDS_N=60; FULL=false; NEED_NAV=true; EXTRA=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --seconds) SECONDS_N="$2"; shift 2;;
    --full)    FULL=true; shift;;
    # For a comparison run of the stack without Nav2 (how much of the load is navigation).
    --no-nav-check) NEED_NAV=false; shift;;
    -h|--help) sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'; exit 0;;
    --) shift; EXTRA=("$@"); break;;
    -*) echo "[nav_test] unknown option: $1"; exit 2;;
    *)  [[ -z "$LABEL" ]] || { echo "[nav_test] one LABEL, got '$LABEL' and '$1'"; exit 2; }
        LABEL="$1"; shift;;
  esac
done
[[ "$LABEL" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "[nav_test] LABEL is letters, digits, _ and - (got '$LABEL')"; exit 2; }
[[ "$SECONDS_N" =~ ^[0-9]+$ && "$SECONDS_N" -ge 10 ]] || { echo "[nav_test] --seconds is a whole number, 10 or more"; exit 2; }

# The container's processes are in the host's /proc, so this sees Nav2 from out here.
if [[ "$NEED_NAV" == "true" ]] && ! pgrep -f "nav2_controller/controller_server" >/dev/null; then
  echo "[nav_test] Nav2 isn't running: start a --nav scenario (real_nav) first,"
  echo "           or pass --no-nav-check to record the stack without it."
  exit 1
fi

NAME="nav_$(date +%Y%m%d_%H%M%S)_$LABEL"
OUT="$REPO_ROOT/data/recordings/$NAME"
# --duration-s: the recorder also stops by itself a little after this script would have
# stopped it. Run over SSH, a dropped connection kills this script mid-wait, and a recorder
# nobody stops fills the SD card down to its 5 GB floor.
OPTS=(--duration-s "$((SECONDS_N + 45))")
[[ "$FULL" == "true" ]] || OPTS+=(--no-images --no-compress --no-db)

"$SCRIPT_DIR/jetson.sh" record start "$NAME" "${OPTS[@]}" "${EXTRA[@]}" || exit 1

# Ctrl-C ends the wait, not the test: the recording still has to be stopped and closed.
trap 'echo; echo "[nav_test] interrupted: closing the recording"; STOP=1' INT
STOP=0
echo "[nav_test] $NAME: recording for $SECONDS_N s (Ctrl-C to end early)"
for ((i = 0; i < SECONDS_N && STOP == 0; i++)); do sleep 1; done
trap - INT

"$SCRIPT_DIR/jetson.sh" record stop

# rosbag2 writes metadata.yaml only when it closes the bag, and the recorder marks its
# manifest complete last: both, or the run was not saved.
if [[ ! -s "$OUT/bag/metadata.yaml" ]] || ! grep -q '"status": "complete"' "$OUT/manifest.json" 2>/dev/null; then
  echo "[nav_test] ERROR: NO BAG SAVED for $NAME (no closed bag under $OUT)."
  echo "           This test does not count. See $OUT/recorder.log and recorder.out, then run it again."
  exit 3
fi

echo
/usr/bin/python3 "$SCRIPT_DIR/recording.py" load "$OUT" --json "$OUT/load.json"
echo
echo "[nav_test] saved: $OUT ($(du -sh "$OUT" | cut -f1))"
echo "           copy it off:  rsync -a --info=progress2 jetson-orin:SortBots/data/recordings/$NAME data/recordings/"
