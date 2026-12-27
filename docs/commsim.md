# Fleet comms (`commsim/`)

The fleet has no central coordinator, so ownership and liveness are decided over the
radio. commsim tested that design to failure before any radios were bought. The
design is a self-healing Wi-Fi mesh (802.11s + batman-adv), Zenoh, and the auction +
lease protocol. As first written, it failed at every fleet size. After four fixes it
supported about 20 robots in simulation and passed 110 of 120 failure scenarios, and
the same `core/protocol.py` runs on the robots.

Since 2026-11-13 the robots carry the fleet topics over plain UDP
(`nodes/fleet_udp.py`), not Zenoh: the bridge failed on the routers (step 7). The
DES models it (`commsim/scripts/udp_sweep.sh`, same commit, 3 seeds):

| | Zenoh (tasks over TCP) | fleet_udp |
|---|---|---|
| failure scenarios, V3+V4 n=10/15 | 106 / 120 | 113 / 120 with per-peer liveness, 92 without |
| same, V4, 7 more seeds | 138 / 154 | 150 / 154 |
| capacity, V4, background 0 / 15 / 30 % | 22 / 20 / 14 robots | 26 / 24 / 18 |
| as deployed (HW: Status to every peer at 5 Hz) | | 219 / 220 open floor, n=2-15; capacity 18 / 14 / 12 (warehouse) |
| demo: 1-2 robots + gateway, lab channel, 10 min x 20 | | 20 / 20 clean, no resends |

Neighbor-only Status (V3+) needs the per-peer liveness the Zenoh sessions used to
give (`sim.py` `udp_liveness`, not yet in fleet_udp): without it a robot hears too
few peers for the quorum and drops its tasks. The deployed relay sends Status to
every peer, so it doesn't need it, but that caps it near 12-18 robots.

**Shared obstacle tracks** (`/fleet/tracks`, `nodes/track_share.py`, issue #62) are
modelled in the HW variant as `ObstacleTracks`: best effort, one unicast per peer per
snapshot. The budget is the `fleet_tracks` block of `configs/base.yaml`: at most 2
snapshots a second of at most 8 tracks, 66 bytes of envelope plus 135 a track
(measured from the encoder, kept equal by `commsim/tests/des_test.py`), and only while a
robot has a moving track to report. `link_loss` and `degraded`, HW, n=10, 3 seeds,
2026-12-06:

| Load | Airtime share | busy (2.4 GHz) | Control p95 | Status delivery | Scenarios passed |
|---|---|---|---|---|---|
| tracks off | 0 | 0.19–0.20 | 15 ms | 0.99 | 5 / 6 |
| typical (30 % of the time, 2 tracks) | 10 % | 0.20 | 14 ms | 0.97–0.98 | 6 / 6 |
| the cap (every robot, 8 tracks, always) | 45 % | 0.33–0.38 | 25–83 ms | 0.92–0.99 | 4 / 6 |

At the typical load tracks arrive 97–99 % of the time with a p95 of 15 ms. `link_loss`
at n=10 already fails one seed in three with no tracks at all, so the pass counts are
noisy; the trend that is not noise is the airtime. Message size is not the lever (3
tracks instead of 8 still takes 30 %), because the cost is one unicast per peer per
snapshot, the same n² that caps Status. Halving the rate is what brings the cap back
inside (4 tracks at 1 Hz: 21 %, 6 / 6). Past about ten robots, lower `hz` or share by
region first. Each scenario row now also records `tracks_delivery`, `tracks_p95_ms` and
`tracks_airtime`.

| Fix (now the default) | Problem it solved |
|---|---|
| leases renewed by a fleet-wide beacon | robots reclaimed tasks still being carried |
| only the lower robot ID dials | two TCP sessions per pair wasted a third to a half of the airtime |
| status timeout 6 s, Zenoh lease 4 s | one broken link made healthy robots look silent |
| Status subscriber queue depth 32 | 15% of Status messages lost on a clean link |

There are two cross-checked tools. Median latency agrees within 3–10%.

- **`emu/`** runs the real stack in network namespaces over `mac80211_hwsim`, inside
  an Ubuntu 24.04 VM (`commsim/vm/provision_vm.sh`, created with Multipass).
- **`des/`** is a discrete-event model, used for scale and failure sweeps on the host.

**Confirmed picks and completes** (2026-11-17, team decision): no pick without the
majority knowing, and no completion lost. An owner at the shelf announces the pick and
waits (task_manager `AWAIT_PICK`) until a majority has acked. A Complete is repeated
until every peer it hears has acked. Two backstops cover the rest: a node that knows
how a task ended answers anyone still talking about it, and a node whose committed
owner is missing asks (`TaskQuery`, backing off). The new wire types are `Ack` and
`TaskQuery`; acks and repeats are addressed. `Params.confirmed_picks` /
`confirmed_completes` are off by default so the DES and `spec_original.yaml`
reproduce, and on in `configs/fleet_tasks.yaml` and fleetsim. Measured in fleetsim
([fleetsim.md](fleetsim.md)); the DES and the emulation stubs don't carry the new
types yet.

All radio numbers are **placeholders** until real hardware is measured. Run
everything with `/usr/bin/python3` from the repo root.

```bash
/usr/bin/python3 -m commsim.des.run --variants V3 V4 --n 10 15 20 --seeds 1 2 3 --until-fail --out commsim/results/mine
/usr/bin/python3 -m commsim.des.scenarios --variants V4 --n 10 --seeds 1 --out commsim/results/scen
/usr/bin/python3 -m commsim.des.crosscheck [n10]          # model vs emulation (commsim/measurements/)
commsim/scripts/fix_sweep.sh                               # full before/after comparison (~1 h)
sudo python3 -m commsim.emu.mesh up --n 3 --line           # in the VM
```

Configs: `configs/base.yaml` (the recommended design), `hw_lab.yaml` (2 robots +
gateway, dual band), `hw_measured.yaml` (lab router measurements, layered last),
`spec_original.yaml` (as first written).

**Real routers** (OpenWrt, one per robot):

1. Build images with the mesh packages: `python3 -m commsim.hw.firmware --out DIR`.
2. Flash each router.
3. Generate per-node bundles. Bundles hold the mesh key, so keep them in
   `commsim/results/`:
   ```bash
   python3 -m commsim.hw.deploy commsim/configs/base.yaml commsim/configs/hw_lab.yaml \
       --mesh-key-file KEY --out commsim/results/hw
   ```
4. `scp` and run `router-setup.sh` on each router.
5. Run `sudo ./apply-host.sh` on each host.
6. Check: `batctl n`, ping across the mesh, `commsim/scripts/check_isolation.sh`.
7. `scripts/jetson.sh bridge start BUNDLE` on a robot, or
   `scripts/fleet_bridge.sh start BUNDLE` on the gateway, puts only `/fleet/*`
   on the mesh. `nodes/fleet_udp.py` carries them as UDP. Status is best effort,
   newest wins, and so are shared obstacle tracks (`/fleet/tracks`). Tasks and
   intent are acked, resent and delivered in order.
   zenoh-bridge-ros2dds runs only for a bundle generated with
   `tasks_transport: tcp` or `status_transport: tcp`. Bridge 1.5.1 stopped
   delivering after a peer restart or a stalled reroute, and 1.6+ duplicates
   every message; `nodes/fleet_udp.py` has the details.
8. Measure (`commsim/hw/probe.py`, `commsim/hw/router_stats.sh`) and put the numbers
   in `configs/hw_measured.yaml`. First run, 2 routers, one hop, 2026-11-09:
   `commsim/measurements/hw_lab_2026-11-09/`.

## Demo: one robot + gateway

The link, the robot's status and the task auction, shown on the gateway laptop's
operator view. The routers are already set up (steps 1-6 above).

1. **Robot:** `scripts/jetson.sh bridge start BUNDLE`, then the `real_fleet_demo`
   scenario (`docs/real-robot.md`): `real_nav` (a saved map, localize, Nav2,
   task_manager) whose fleet_tasks bids in the auction. Pick a saved map that has
   waypoints, and wait for RTAB-Map to localize before requesting a task. Keep
   the E-STOP in reach. `run_robot.sh --fleet-tasks` without `--nav` bids too,
   but nothing drives what it wins (link and auction only, no Nav2 CPU).
2. **Same waypoints on both ends.** Tasks name waypoints. The gateway resolves the
   names from its own `data/nav_waypoints.json` (`real` set), and the robot from
   its own copy, which loading the saved map rewrites with that map's set. So
   copy the robot's file to the laptop **after** the map is loaded, or point the
   gateway at the copy with `SORTBOTS_NAV_WAYPOINTS`. A name the gateway doesn't
   have is rejected. A name at a different place makes the bid wrong.
3. **Gateway laptop** (needs only docker):
   ```bash
   scripts/gateway.sh build                              # once
   scripts/gateway.sh start commsim/results/hw/gateway   # relay + gateway + console
   scripts/gateway.sh status                             # robot alive? tasks?
   ```
   Open `http://localhost:8081/`. The robot appears from the board with its
   liveness and battery. A task sent to "Any robot" goes through the auction, and
   its row follows the board: bidding, the winner, the robot driving to the pickup
   and then the dropoff, done. Without the browser, use
   `scripts/gateway.sh request A B`.
4. **Expect these behaviors:**
   - The gateway is the robot's only peer. A gateway down for more than 6 s
     makes the robot call itself isolated. Past 10 s (the task lease) without a
     majority, it stops an uncommitted task, and the task is re-auctioned once the
     gateway is back. This is the quorum doing its job. Keep gateway restarts
     short, or the robot will drop its task.
   - A restarted gateway restores its open and claimed tasks from
     `~/.local/state/sortbots/fleet_gateway.json`. That file is ignored if it is
     older than 5 minutes, because robots forget finished tasks after that. A task
     the robot finished while the gateway was down is closed on the board when
     the gateway re-announces it, about 12 s after the restart. It also leaves
     a `lease_expired` alarm to acknowledge. A gateway started without that file
     sees the robot's tasks by ID only: no names, and no re-auction if the robot
     lets go. Cancel those from the board.
   - The lone robot needs a direct radio path to the gateway. There's no relay.

Checked on the two lab routers on 2026-11-14 (fake pose, no Nav2): link up, robot
alive at 0.0-0.2 s, task won about 1 s after the request. After a gateway
restart the task came back with its names. A task finished while the gateway was
down was closed and not run twice. Not yet run: a won task driven by Nav2
(`real_fleet_demo`, needs the camera and the base).
