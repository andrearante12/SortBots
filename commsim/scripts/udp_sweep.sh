#!/usr/bin/env bash
# Task protocol over nodes/fleet_udp.py vs zenoh in the DES (2026-11-13): the
# robots dropped zenoh-bridge-ros2dds for fleet_udp, so the sweeps behind
# "about 20 robots, 110/120 scenarios" (fix_sweep.sh) no longer modeled the
# deployed transport. Every run pins both transports. Status is UDP in all of
# them (adopted 2026-10-04); only the task protocol differs.
#   tcp  = zenoh TCP sessions, the old model (baseline, same commit)
#   udp  = fleet_udp acked streams, design variants V3/V4 (+live: with the
#          proposed per-peer liveness)
#   HW   = variant HW: what the robots send today (all-to-all, 5 Hz Status,
#          measured JSON sizes, no map/obstacle traffic)
#   commsim/scripts/udp_sweep.sh [OUT_DIR] [JOBS]
set -euo pipefail
cd "$(dirname "$0")/../.."
OUT=${1:-commsim/results/UDP_SWEEP}
J=${2:-14}
PY=/usr/bin/python3
SC="$PY -m commsim.des.scenarios --status-transport udp --jobs $J"
RUN="$PY -m commsim.des.run --status-transport udp --jobs $J"
NS="10 12 14 16 18 20 22 24 26 28 30"
DEMO="--configs commsim/configs/demo.yaml commsim/configs/hw_lab.yaml commsim/configs/hw_measured.yaml --layout open_floor"

LIVE="--set udp_liveness=true"
# 1. the 120 failure scenarios (V4 + V3, n 10/15, seeds 1-3): zenoh, fleet_udp
#    as deployed, and fleet_udp with the proposed per-peer liveness (sim.py
#    udp_liveness: neighbor-only Status needs it for the quorum)
$SC --variants V4 V3 --n 10 15 --seeds 1 2 3 --tasks-transport tcp --tag tcp --out $OUT/scen
$SC --variants V4 V3 --n 10 15 --seeds 1 2 3 --tasks-transport udp --tag udp --out $OUT/scen
$SC --variants V4 V3 --n 10 15 --seeds 1 2 3 --tasks-transport udp $LIVE --tag udp+live --out $OUT/scen
# 2. more seeds, and the deployed behavior (HW: Status to every peer)
for T in tcp udp; do
  X=""; [ $T = udp ] && X="$LIVE"
  $SC --variants V4 --n 10 15 --seeds 4 5 6 7 8 9 10 --tasks-transport $T $X --tag $T-more --out $OUT/scen
done
$SC --variants HW --n 2 5 10 15 --seeds 1 2 3 4 5 --tasks-transport udp --tag hw --layout open_floor --out $OUT/scen
$SC --variants HW --n 10 15 --seeds 1 2 3 4 5 --tasks-transport udp --tag hw-wh --out $OUT/scen
# 3. the demo: one robot (and two) + gateway, lab channel, task every ~30 s
$SC --variants HW --n 1 2 --seeds $(seq 1 20) --tasks-transport udp --tag demo $DEMO --out $OUT/scen_demo
# 4. capacity until a majority of seeds fail
$RUN --variants V3 V4 --suffix /tcp --tasks-transport tcp --seeds 1 2 3 --n $NS --until-fail --out $OUT/sweep
$RUN --variants V3 V4 --suffix /udp+live --tasks-transport udp $LIVE --seeds 1 2 3 --n $NS --until-fail --out $OUT/sweep
$RUN --variants V3 V4 --suffix /tcp --tasks-transport tcp --seeds 1 2 3 --bg 0.15 0.30 --n $NS --until-fail --out $OUT/sweep_bg
$RUN --variants V3 V4 --suffix /udp+live --tasks-transport udp $LIVE --seeds 1 2 3 --bg 0.15 0.30 --n $NS --until-fail --out $OUT/sweep_bg
# HW from n=10: a sparser fleet in the racked warehouse is out of range of
# itself (coverage, not transport; conn_frac 0.33-0.92 at n=2)
$RUN --variants HW --tasks-transport udp --seeds 1 2 3 --bg 0 0.15 0.30 --n 10 12 14 16 18 20 22 24 --until-fail --out $OUT/sweep_hw
$RUN --variants HW --tasks-transport udp --seeds 1 2 3 --bg 0 0.30 --n 2 4 6 8 10 12 14 16 --layout open_floor --until-fail --out $OUT/sweep_hw_open
$RUN --variants HW --tasks-transport udp --seeds $(seq 1 10) --n 1 2 --steady 600 $DEMO --label demo --out $OUT/sweep_demo
