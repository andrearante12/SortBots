"""One simulated robot: its own map, planner, local layer, task FSM and its
task side — by default the real fleet task auction (nodes/fleet_tasks.py
FleetTasks, in-process), or whatever `dispatch.method` gives it
(fleetsim/dispatch/: the seam is `self.core`, a RobotAgent).

What is real and what stands in:

  REAL      the auction, leases, commit, retry and restart rules —
            FleetTasks + commsim/core/protocol.py, imported, not copied.
  STAND-IN  task_manager.py: same states (IDLE -> NAV_TO_PICKUP [-> AWAIT_PICK] -> PICKING ->
            NAV_TO_DROPOFF -> PLACING -> DONE / FAILED / CANCELLED), same
            fixed dwell (per robot type: pick_s, place_s), same status JSON
            fields FleetTasks reads.
  STAND-IN  Nav2: global A* on the robot's own belief (planner.py), a path
            follower that drives the smoothed path exactly (rotating in
            place at sharp turns), and a local layer, behind a seam
            (fleetsim/local/, `nav.local`): by default one that stops for
            what the robot can see or hear about, replans around it after
            `block_replan_s`, and gives up after `block_fail_s`.
  STAND-IN  RTAB-Map + obstacle_detector: sensing.py.

With `intent.enabled`, each robot also announces where its path takes it
and when, and the lower-priority robot of a predicted conflict holds at a
safe point until it clears (fleetsim/intent.py), or with `intent.plan:
spacetime` plans its path in space and time around the robots that outrank
it (fleetsim/spacetime.py). With `intent.map_check` it also checks each
intent it hears against its own map and sends the peer what it knows where
the two differ. The robots don't do any of this yet: /fleet/intent today
carries a goal and a straight corridor.

With `traffic.keep_right` its A* keeps to the right lane of two-way
corridors, and with `traffic.passages` it claims single-lane passages
before driving into them and holds short of one another robot holds
(fleetsim/traffic.py). The robots don't do either yet.

Peers are known three ways, as on the robots: seen in the camera cone,
heard in their /fleet/status (pose, at the status rate, subject to the
network), and as obstacle notices a peer shared. Never from ground truth,
unless a perfect-information knob says so (fleetsim/info.py).
"""
from __future__ import annotations

import json
import math
import random
import sys
from collections import deque
from pathlib import Path

import numpy as np

from . import intent as I
from . import local as LOCAL
from . import spacetime as ST
from . import traffic as TR
from .belief import Belief
from .planner import INF, OCC, UNKNOWN, Costmap, path_length
from .sensing import Sensor

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "nodes"))
import mover_predict as MP  # noqa: E402

ACTIVE = {"NAV_TO_PICKUP", "AWAIT_PICK", "PICKING", "NAV_TO_DROPOFF", "PLACING"}
# Space-time planning (fleetsim/spacetime.py): conflicts are checked this far
# into intent.spacetime.window_s (Robot._meets), and a robot more than SYNC_S
# ahead of its plan's schedule at a vertex waits there (Robot._smooth_timed).
CHECK_FRAC = 0.75
SYNC_S = 0.75
CHECK_SLACK_M = 0.2  # ...and counts a peer this much closer than sep_m (Robot._check_m)


def _who(j: int) -> str:
    """An intent's owner, for an event: a peer, or (below 0) a mover the
    robot predicted itself (`Robot._mover_intents`)."""
    return f"robot_{j}" if j >= 0 else f"actor_{-1 - j}"


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class PathOracle:
    """Stands in for nodes/grid_dist.GridDistance under FleetTasks: bids
    measure drive distance with the SAME planner and belief the robot will
    drive on, so a bid and the drive it promises agree. Cached per costmap
    version; beyond `straight_beyond_m` (the base bid radius — a robot
    that far only bids in a widened rebid round) the straight line stands,
    because one A* per robot per announce is the dominant cost at scale."""

    def __init__(self, robot: "Robot", straight_beyond_m: float, enabled: bool):
        self.r = robot
        self.beyond = straight_beyond_m
        self.enabled = enabled
        self._cache: dict = {}
        self._ver = -1

    def path_length(self, a, b) -> float | None:
        if not self.enabled or math.dist(a, b) > self.beyond:
            return None
        cm = self.r.cost
        if cm.version != self._ver:
            self._cache.clear()
            self._ver = cm.version
        g = cm.grid
        key = (g.index(*a), g.index(*b))
        if key not in self._cache:
            p = cm.plan(a, b, goal_tol_m=self.r.nav["goal_tolerance_m"],
                        max_expansions=self.r.nav["max_expansions"])
            self._cache[key] = None if p is None else path_length(p)
        return self._cache[key]


class Robot:
    def __init__(self, sim, k: int, home: tuple, prior):
        self.sim = sim
        self.k = k
        self.node = k + 1            # network node id == FleetTasks wire id
        self.rid = f"robot_{k}"
        cfg = sim.cfg
        self.nav = cfg["nav"]
        self.rcfg = cfg["robots"]
        self.body_r = float(self.rcfg["footprint_radius_m"])
        # Its robot type (config.robot_profiles): untyped, the base robots.*
        # values and tasks.dwell_s, exactly what was read here before types.
        self.profile = sim.profiles[k]
        self.vmax = self.profile["max_speed_mps"]
        self.accel = self.profile["accel_mps2"]
        self.yaw_rate = self.profile["yaw_rate_rps"]
        self.pick_s = self.profile["pick_s"]
        self.place_s = self.profile["place_s"]
        self.caps = frozenset(self.profile["capabilities"])
        self.home = tuple(home)
        self.x, self.y, self.yaw, self.v = float(home[0]), float(home[1]), 0.0, 0.0
        self.alive = True
        self.rng = random.Random(sim.seed * 7919 + k)
        g = sim.grid
        self.belief = Belief(g, float(cfg["map_share"]["tile_m"]), prior)
        self.cost = Costmap(g, self.belief.state, self.nav, self.body_r)
        tc = cfg["traffic"]
        if tc["keep_right"]["enabled"]:
            TR.attach_lanes(self.cost, tc["keep_right"], float(tc["single_lane_m"]))
        self.sensor = Sensor(g, cfg["sensing"])
        self._new_core()
        # navigation
        self.goal = None
        self.purpose = None
        self.path: list[tuple[float, float]] = []
        self.path_idx: list[int] = []
        self.seg = 0
        self.plan_failed_since = None
        self.blocked_since = None         # the open stop (the local layer's STOP) began
        self.blocked_by = None
        self.next_replan_ok = 0.0
        self.next_periodic = 0.0
        self.replan_due = None
        self._retry_n = 0
        self.pause_until = 0.0
        self.overlay = LOCAL.Overlay(self)  # what the local layer replans around
        self.local = LOCAL.build(self)      # nav.local (fleetsim/local/)
        # task FSM (task_manager stand-in)
        self.queue: deque = deque()
        self.task = None
        self.state = "IDLE"
        self.dwell_until = None
        self.idle_since = 0.0
        # perception
        self.dets: list[tuple] = []       # (kind, ident, x, y, t, vx, vy)
        self._det_prev: dict = {}         # (kind, ident) -> (x, y, t), for velocity
        self.remote_obs: list[dict] = []  # obstacle notices from peers
        self.bumps: list[tuple] = []      # where it physically bumped into something
        self._last_share = -math.inf
        self.resync_wait: dict = {}       # (origin, tile) -> time a resync may go again
        # Tiles where own sensing flipped a known cell (the world moved) and
        # that flip is not published yet: map_share.events sends them at once,
        # and subscriptions send them to every robot (fleetsim/mapshare.py).
        self.flip_tiles: set = set()
        self.next_event = 0.0             # when the next event publish may go
        # path intents (fleetsim/intent.py)
        self.icfg = cfg["intent"]
        self.intents: dict[int, dict] = {}  # peer k -> {"prio", "pts" (n, 3) abs, "at"}
        self._intent_dirty = False
        self.hold = None                    # {"peer", "since"} while yielding
        self.yield_leg_s = 0.0              # spent yielding on this leg (aging)
        self.yield_cool: dict[int, float] = {}  # peer k -> until when we don't yield to it
        # space-time planning (intent.plan: spacetime; fleetsim/spacetime.py)
        ic = self.icfg
        self.stc = ic["spacetime"] if ic["enabled"] and ic["plan"] == "spacetime" else None
        self.st_waits: dict[int, float] = {}  # path vertex -> when to leave it (a planned wait)
        self.st_key = None                    # the reservations the path was planned against
        self.st_wait_since = None             # in a planned wait since
        self.next_st_replan = 0.0
        self._res = (None, None)              # (key, Reservations): rebuilt when an intent changes
        self._shape = None                    # spacetime.Shape, made on first use
        self._ctg = None                      # spacetime.CostToGo for this goal and costmap
        # intent map check (intent.map_check)
        self.mcfg = ic["map_check"] if ic["enabled"] and ic["map_check"]["enabled"] else None
        # movers predicted as intents (`_mover_intents`)
        self.mvcfg = ic["movers"] if ic["enabled"] and ic["movers"]["enabled"] else None
        if self.mvcfg is not None:
            self.mv_tracks = LOCAL.Tracks(self.mvcfg["vel_smoothing"], 0.5, 1.0)
        self.fix_wait: dict = {}              # (peer k, tile) -> when a fix may go again
        # the announced shape: thinned by what it moves when either is on
        self._max_dev = float(ic["spacetime"]["max_dev_m"]) \
            if self.stc is not None or self.mcfg is not None else None
        # schedules, phase-shifted per robot so the fleet doesn't tick in lockstep
        ph = self.rng.random()
        self.next_sense = ph / float(cfg["sensing"]["hz"])
        self._scan_pose = None
        self.next_status = ph / float(cfg["status"]["hz"])
        self.next_intent = ph / float(cfg["intent"]["hz"])
        self.next_intent_check = ph / float(cfg["intent"]["check_hz"])
        self.next_map_pub = ph * float(cfg["map_share"]["publish_s"])
        self.next_refresh = float(cfg["map_share"]["refresh_s"]) * (0.5 + ph)
        self.refresh_ptr = 0
        self.tokens = 0.0
        self.counters = {"replans": 0, "replan_sensed": 0, "replan_shared": 0,
                         "replan_blocked": 0, "plan_fail": 0, "blocked_s": 0.0,
                         "stuck": 0, "shared_changed": 0, "yields": 0, "yield_s": 0.0}
        # single-lane passages (fleetsim/traffic.py): None when off, and then
        # no counters either, so a default run's summary is what it was
        self.pass_hold = None               # {"peer", "box", "since"} while held short of one
        self.traffic = None
        if tc["passages"]["enabled"]:
            self.traffic = TR.PassageAgent(self, tc["passages"], float(tc["single_lane_m"]))
            self.counters.update(pass_holds=0, pass_hold_s=0.0)
        if self.stc is not None:
            self.counters.update(st_plans=0, st_fallbacks=0, st_waits=0, st_wait_s=0.0,
                                 replan_intent=0)
        if self.mcfg is not None:
            self.counters.update(fix_sent=0, fix_cells=0, fix_changed=0, fix_replies=0,
                                 replan_fix=0)

    def _new_core(self) -> None:
        """A fresh task side (start, or a reboot): fleetsim/dispatch picks it."""
        self.core = self.sim.dispatch.robot_agent(self)

    # ---- the task-agent seam (fleetsim/dispatch) ----------------------------

    def core_call(self, fn, *a, **kw):
        fn(*a, **kw)
        self.sim.handle_actions(self, self.core.drain())

    def mode(self) -> str:
        if not self.alive:
            return "dead"
        if self.state in ACTIVE:
            return "task"
        return "home" if self.purpose == "home" else "idle"

    # ---- task FSM -----------------------------------------------------------

    def dispatch(self, payload: dict) -> None:
        names = (payload["pickup"], payload["dropoff"])
        if any(n not in self.sim.waypoints for n in names):
            self._status(rejected={"task_id": payload["task_id"], "reason": "unknown waypoint"})
            return
        self.queue.append(payload)
        self.sim.record({"s": "dispatch", "rid": self.rid, "task_id": payload["task_id"],
                         "pickup": payload["pickup"], "dropoff": payload["dropoff"]})
        if self.purpose == "home":
            self._clear_goal()
        self._status()

    def cancel(self, which: str) -> None:
        if which == "all":
            self.queue.clear()
        else:
            self.queue = deque(t for t in self.queue if t["task_id"] != which)
        if self.task is not None and which in ("all", self.task["task_id"]):
            self._clear_goal()
            self._end_task("CANCELLED")
        else:
            self._status()

    def permit_pick(self, task_id: str) -> None:
        """/<robot>/pick_permit: the majority acked, task_manager may pick."""
        if self.task is not None and self.task["task_id"] == task_id and self.state == "AWAIT_PICK":
            self.dwell_until = self.sim.now + self.pick_s
            self._set_state("PICKING")

    def _set_state(self, state: str, **extra) -> None:
        self.state = state
        self._status(**extra)

    def _status(self, **extra) -> None:
        st = {"task_id": self.task["task_id"] if self.task else None, "state": self.state,
              "queue_depth": len(self.queue),
              "queue": [{"task_id": t["task_id"]} for t in self.queue], **extra}
        if self.task:
            st["task"] = {"task_id": self.task["task_id"], "pickup": self.task["pickup"],
                          "dropoff": self.task["dropoff"]}
            self.sim.record({"s": "task", "rid": self.rid, "task_id": self.task["task_id"],
                             "state": self.state})
        self.core_call(self.core.on_task_status, json.dumps(st), self.sim.now)

    def _end_task(self, final: str) -> None:
        self._set_state(final)
        self.task = None
        self.state = "IDLE"
        self.idle_since = self.sim.now
        self._status()

    def _fsm(self, now: float) -> None:
        if self.state in ("PICKING", "PLACING") and now >= self.dwell_until:
            if self.state == "PICKING":
                # One physical item per task: a second robot sent to the same
                # shelf (a reclaim during a split) finds it gone, and the
                # pick fails as task_manager's would.
                if not self.sim.take_item(self.task["task_id"], self.rid):
                    self.sim.record({"s": "nav", "rid": self.rid, "event": "empty_shelf",
                                     "task_id": self.task["task_id"]})
                    self._end_task("FAILED")
                    return
                if self.sim.zones is not None:
                    self.sim.zones.on_pickup(self, self.sim.waypoint_xy(self.task["pickup"]))
                self._set_state("NAV_TO_DROPOFF")
                self.set_goal(self.sim.waypoint_xy(self.task["dropoff"]), "task")
            else:
                self.sim.place_item(self.task["task_id"])
                self._end_task("DONE")
            return
        if self.state == "IDLE" and self.queue:
            self.task = self.queue.popleft()
            if self.purpose == "home":
                self._clear_goal()
            if self.task.get("carrying") and self.sim.item_at(self.task["task_id"]) == self.rid:
                self._set_state("NAV_TO_DROPOFF")
                self.set_goal(self.sim.waypoint_xy(self.task["dropoff"]), "task")
            else:
                self._set_state("NAV_TO_PICKUP")
                self.set_goal(self.sim.waypoint_xy(self.task["pickup"]), "task")
            return
        home_s = self.nav["return_home_s"]
        if self.state == "IDLE" and self.goal is None and home_s is not None \
                and now - self.idle_since >= float(home_s):
            # zones.mode: its zone's idle spot, as this robot works the zones
            # out from who it hears (fleetsim/zones.py); else its home spot.
            spot = self.home if self.sim.zones is None else self.sim.zones.idle_spot(self)
            if math.dist((self.x, self.y), spot) > 0.5:
                self.set_goal(spot, "home")

    def _nav_done(self, ok: bool) -> None:
        purpose = self.purpose
        self._clear_goal()
        if purpose == "home":
            self.idle_since = self.sim.now
            return
        if not ok:
            self._end_task("FAILED")
        elif self.state == "NAV_TO_PICKUP":
            if self.task.get("await_pick"):
                self._set_state("AWAIT_PICK")  # FleetTasks sends ("pick", id) when it may
            else:
                self.dwell_until = self.sim.now + self.pick_s
                self._set_state("PICKING")
        elif self.state == "NAV_TO_DROPOFF":
            self.dwell_until = self.sim.now + self.place_s
            self._set_state("PLACING")

    # ---- navigation ---------------------------------------------------------

    # ---- path intents ---------------------------------------------------------

    def prio(self) -> tuple:
        """(task class, -aging bucket, index): lower outranks. Carrying beats
        fetching beats everything else; yielding climbs within the class."""
        cls = 0 if self.state in ("NAV_TO_DROPOFF", "PLACING") else \
            1 if self.state in ("NAV_TO_PICKUP", "AWAIT_PICK", "PICKING") else 2
        return (cls, -int(self.yield_leg_s // float(self.icfg["aging_s"])), self.k)

    def _v_nom(self) -> float:
        return self.vmax * float(self.icfg["speed_factor"])

    def _own_pts(self) -> list:
        return [(self.x, self.y)] + self.path[self.seg + 1:] if self.path else [(self.x, self.y)]

    def _announce(self, now: float) -> None:
        """Rebuild the intent; send it now (transport: message) or leave it
        for the next Status to carry (transport: status)."""
        c = self.icfg
        changed = self._intent_dirty
        moving = self.goal is not None and self.path and self.hold is None and self.pass_hold is None
        ended = False
        if moving and self.stc is not None:
            # As it will be driven: planned waits, and the follower's own
            # stops at corners (intent.timed), which a peer plans around.
            hz = float(c["horizon_s"])
            full = self._timed(now, hz)
            pts = I.thin(full, int(c["max_pts"]), self._max_dev)
            ended = full[-1][2] < hz - 1e-6 and pts[-1][:2] == [round(full[-1][0], 2),
                                                               round(full[-1][1], 2)]
        elif moving:
            pts = I.announce(self._own_pts(), self._v_nom(), float(c["horizon_s"]),
                             int(c["max_pts"]), self._max_dev)
        else:
            pts = [[round(self.x, 2), round(self.y, 2), 0.0]]
        self.intent_msg = {"k": self.k, "prio": list(self.prio()), "pts": pts, "built": now}
        if self.stc is not None:
            self.intent_msg["end"] = ended  # its path ends inside: it stops there (its goal)
        if c["transport"] == "message":
            self.sim.share_intent(self, self.intent_msg)
        self.next_intent = now + 1.0 / float(c["hz"])
        self._intent_dirty = False
        if changed and self.sim.cfg["record"]["intents"]:
            # Only when it changed (a path, a hold, a wait): between changes
            # the replay walks the last one on by its own times. Every
            # re-announce recorded would be one event per robot per second.
            self.sim.record({"s": "intent", "rid": self.rid, "pts": pts, "end": ended,
                             "hold": self.hold is not None or self.pass_hold is not None})

    def intent_for_status(self, now: float) -> dict | None:
        """What this Status carries: the intent, offsets re-based to now."""
        m = getattr(self, "intent_msg", None)
        if m is None or not self.icfg["enabled"] or self.icfg["transport"] != "status":
            return None
        # Once per rebuild (a new path, a hold, or hz): every 3 Hz Status
        # carrying the points added 40 % to the 50-robot fleet's bytes.
        if m.get("carried"):
            return None
        m["carried"] = True
        age = now - m["built"]
        return {**m, "pts": [[x, y, round(dt - age, 2)] for x, y, dt in m["pts"]]}

    def on_intent(self, m: dict, now: float, truth: bool = False) -> None:
        if self.sim.peers_truth and not truth:
            return  # info.peers: truth delivers every intent itself; the radio's copy is late
        p = np.array(m["pts"], dtype=float).reshape(-1, 3)
        p[:, 2] += now  # offsets from the send: re-based on OUR clock at arrival
        self.intents[int(m["k"])] = {"prio": tuple(m["prio"]), "pts": p, "at": now,
                                     "end": bool(m.get("end")), "msg": m}
        if self.mcfg is not None:
            self._map_check(int(m["k"]), p, now)

    def _check_intents(self, now: float) -> None:
        """Hold if a peer that outranks us will be where we are about to be,
        and there is a safe spot to wait at and the wait is short."""
        c = self.icfg
        self.next_intent_check = now + 1.0 / float(c["check_hz"])
        ttl = float(c["ttl_s"])
        self.intents = {k: v for k, v in self.intents.items() if now - v["at"] <= ttl}
        if self.goal is None or not self.path:
            self._end_hold(now)
            return
        if self.stc is not None:
            self._check_st(now)
            return
        ds = float(c["sample_s"])
        taus, own = I.along(self._own_pts(), self._v_nom(), float(c["horizon_s"]), ds)
        times = now + taus
        me, sep = self.prio(), float(c["sep_m"])
        want = None
        for j, it in self.intents.items():
            if not I.outranks(it["prio"], me) or now < self.yield_cool.get(j, -math.inf):
                continue
            hit = I.first_conflict(own, times, it["pts"], sep)
            if hit is None:
                continue
            i = I.safe_hold(own, hit, it["pts"], now, float(c["clear_m"]), ds)
            if i is None:
                continue  # we stand in its way already: the local layer's
            # The wait starts when we reach the hold spot, not now: measured
            # from now, a conflict 15 s out always looked like a long wait.
            if I.clears_at(own, times, it["pts"], sep, hit) - taus[i] > float(c["max_wait_s"]):
                continue  # a long passage (or it stops there): the local layer's swerve
            if i <= 1:  # at (or a sample from) the last safe spot
                want = j
                break
        self._set_hold(want, now)

    def _set_hold(self, want: int | None, now: float) -> None:
        if want is None:
            self._end_hold(now)
        elif self.hold is None or self.hold["peer"] != want:
            self._end_hold(now)
            self.hold = {"peer": want, "since": now}
            self.counters["yields"] += 1
            self.sim.record({"s": "nav", "rid": self.rid, "event": "yield", "to": _who(want)})
            self._intent_dirty = True  # we stand still now: say so

    def _end_hold(self, now: float) -> None:
        if self.hold is None:
            return
        self.sim.record({"s": "nav", "rid": self.rid, "event": "yield_end",
                         "after_s": round(now - self.hold["since"], 2)})
        self.hold = None
        self._intent_dirty = True

    # ---- space-time planning (intent.plan: spacetime; fleetsim/spacetime.py) ----

    def _st_speed(self) -> float:
        return self.vmax * float(self.stc["speed_factor"])

    def _timed(self, now: float, horizon_s: float) -> list:
        """Where this robot will be, and when, for horizon_s: the rest of its
        path with its planned waits, driven as the follower drives it."""
        waits = {}
        for vtx, leave in self.st_waits.items():
            if vtx > self.seg:
                waits[vtx - self.seg] = leave - now
            elif vtx == self.seg and math.dist((self.x, self.y), self.path[vtx]) <= 0.15:
                waits[0] = leave - now
        return I.timed(self._own_pts(), self._st_speed(), horizon_s, waits, yaw0=self.yaw,
                       v0=self.v, yaw_rate=self.yaw_rate, accel=self.accel)

    def _reservations(self, now: float) -> tuple:
        """(Reservations, key) of the fresh intents of the peers this robot
        plans around, or (None, None) when there are none: those that
        outrank it, and any standing still whatever its rank (it plans
        around no one, so if this robot doesn't go round it, no one does,
        and the local layer stops it there: bench_narrow, robots going home
        stopped for parked ones). The key names the intents (peer, when
        heard), so a new one rebuilds them; each peer's part is worked out
        once per intent."""
        me, ttl = self.prio(), float(self.icfg["ttl_s"])
        peers = [(j, it) for j, it in sorted(self.intents.items())
                 if (len(it["pts"]) < 2 or I.outranks(it["prio"], me))
                 and now - it["at"] <= ttl and now >= self.yield_cool.get(j, -math.inf)]
        if not peers:
            return None, None
        key = tuple((j, it["at"]) for j, it in peers)
        if self._res[0] == key:
            return self._res[1], key
        if self._shape is None:
            sc = self.stc
            self._shape = ST.Shape(self.sim.grid, float(sc["sep_m"]), float(sc["pad_s"]),
                                   float(sc["pad_per_s"]), float(sc["stand_s"]),
                                   float(sc["end_s"]), float(sc["lead_s"]), float(sc["trail_s"]))
        parts = []
        for j, it in peers:
            # One message reaches every robot that hears it as one object:
            # its part is worked out once, in its own offsets, for all of
            # them (each of 20 robots working out each of 19 peers' parts
            # was a fifth of a 20-robot run, 2026-11-28).
            m = it["msg"]
            if "_part" not in m:
                m["_part"] = self._shape.part(np.asarray(m["pts"], dtype=float).reshape(-1, 3),
                                              it["end"])
            parts.append((j, m["_part"], it["at"]))
        res = ST.Reservations(self.sim.grid, parts)
        self._res = (key, res)
        return res, key

    def _plan_path(self, now: float) -> tuple | None:
        """(the planner's cell path, the path to drive, planned waits
        {vertex: when to leave it}), or None (no path).

        Static A* first, as always. With space-time planning, that path is
        timed as it will be driven and checked against what the robots that
        outrank this one have announced; only if it meets one of them within
        the window does the space-time search run. Most plans meet none, and
        cost what they did."""
        nav = self.nav
        raw = self.cost.plan((self.x, self.y), self.goal,
                             goal_tol_m=float(nav["goal_tolerance_m"]),
                             max_expansions=int(nav["max_expansions"]))
        if raw is None:
            return None
        path = [(self.x, self.y)] + self._smooth(raw)[1:]
        if self.stc is None:
            return raw, path, {}
        res, key = self._reservations(now)
        self.st_key = key
        if res is None:
            return raw, path, {}
        v = self._st_speed()
        if self._meets(res, path, {}, now) is None:
            return raw, path, {}
        st = self._st_search(now, res, v)
        if st is None:
            self.counters["st_fallbacks"] += 1  # the static path, and the hold if it comes to it
            return raw, path, {}
        cells, leave, waits = st
        g = self.sim.grid
        raw = [g.centre_of(c) for c in cells]
        path, waits = self._smooth_timed(raw, leave, waits, res, now)
        return raw, path, waits

    def _meets(self, res, path: list, waits: dict, now: float, leaves: list | None = None):
        """(dt, peer) of the first reservation a path (from where the robot
        stands, its waits {vertex: leave at}) meets as it will be driven, in
        the first CHECK_FRAC of the window, or None. The rest of the window
        the search planned past and the next re-plan sees nearer: checking
        it re-planned for a conflict at the window's far edge every second
        as the window slid on (2026-11-28)."""
        span = float(self.stc["window_s"]) * CHECK_FRAC
        tl = I.timed(path, self._st_speed(), span, {k: t - now for k, t in waits.items()},
                     yaw0=self.yaw, v0=self.v, yaw_rate=self.yaw_rate, accel=self.accel,
                     leaves=leaves)
        taus, xy = I.along_timed(tl, span, float(self.icfg["sample_s"]))
        taus, xy = self._to_end(tl, taus, xy)
        hit = res.first_busy(xy, now + taus, self._check_m())
        return None if hit is None else (float(taus[hit[0]]), hit[1])

    @staticmethod
    def _to_end(tl: list, taus, xy):
        """Samples up to where the path ends. Standing at its goal after
        that is the peers' to plan round (it counts as standing still for
        them): checked, a peer passing the shelf a robot will pick at was a
        conflict no plan could get out of, re-planned for every second."""
        n = int(np.searchsorted(taus, tl[-1][2], side="right")) if len(tl) > 1 else 1
        return taus[:max(1, n)], xy[:max(1, n)]

    def _check_m(self) -> float:
        """How close a peer must come for the conflict check to count it: the
        planner and the timed smoother keep sep_m, the path as driven strays
        a cell or so from the planner's, and a graze of the margin re-planned
        for nothing: three quarters of the plans that met a peer as soon as
        made met it within a cell of the plan's place (2026-11-28)."""
        return float(self.stc["sep_m"]) - CHECK_SLACK_M

    def _smooth_timed(self, raw: list, leave: list, waits: dict, res,
                      now: float) -> tuple[list, dict]:
        """`_smooth` for a space-time plan, in time as well as space: the
        path as the robot will drive it, and the waits that keep it there.

        Greedy line of sight as `_smooth`, timing each run as intent.timed
        does (its turn in place, its start again after a stop), and inside
        the window a shortcut must also keep off the peers at the times the
        robot will drive it, and so must where it stands waiting. Where it
        would leave a vertex more than SYNC_S ahead of the plan, it waits
        there until the plan's time: a shortcut gets there sooner than the
        search's cell-by-cell steps (up to ~1.7 s over 10 m on a diagonal),
        and an optimal plan passes a peer with nothing to spare. Smoothed
        for walls alone, then timed, 535 of 620 space-time plans of
        bench_narrow at 20 robots met a peer as driven the moment they were
        made: the smoother straightened the sidesteps away, the shortcuts
        ran ahead of the plan, and a corner's turn made them late
        (2026-11-28). A planned wait's cell is kept as a vertex: the robot
        must stop THERE. Where nothing passes, the search's own next step.
        -> (path, {vertex: when to leave it})."""
        g, n = self.sim.grid, len(raw)
        pts = [(self.x, self.y)] + list(raw[1:])
        clear = self._shortcut_test(pts)
        v = self._st_speed()
        lim = math.radians(30.0)
        restart = v / (2.0 * self.accel)
        win_end = now + float(self.stc["window_s"])
        step = 0.5 * g.res
        half = step / v
        anchors = sorted(i for i in waits if 0 < i < n - 1)
        # The full margin, as the search keeps it; the check's slack is for
        # what the robot drives off this. Held to the check's slack instead,
        # shortcuts cut into the margin, robots passed closer, and the local
        # layer stopped them twice as long (bench_narrow, 20 robots,
        # 2026-11-28). Sampled at the check's moments rather than every half
        # cell, it was worse again: 162 s stopped for peers against 111 s.
        busy = res.busy

        def depart(i, j, t_arr, head):
            """(time it leaves pts[i] for pts[j], heading, the wait there or
            None), as intent.timed drives it: wait, turn, start."""
            a, b = pts[i], pts[j]
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            sync = waits.get(i)
            if sync is None and leave[i] < win_end and leave[i] - t_arr > SYNC_S:
                sync = leave[i]
            t, stall, wait = t_arr, 0.0, None
            if sync is not None and sync > t:
                t, wait, stall = sync, sync, restart
            turn = abs((h - head + math.pi) % (2 * math.pi) - math.pi)
            if turn > lim:
                stall += (turn - lim) / self.yaw_rate + (0.0 if stall else restart)
            if i == 0 and not stall:
                stall += (v - min(self.v, v)) ** 2 / (2.0 * self.accel * v)
            return t + stall, h, wait

        def free(i, j, t_arr, dep):
            if t_arr >= win_end:
                return True  # past the window: no peers planned for
            if dep - t_arr > 1e-6 and busy(g.index(*pts[i]), t_arr, dep) is not None:
                return False  # where it stands waiting
            a, b = pts[i], pts[j]
            d = math.dist(a, b)
            k = max(1, int(d / step))
            for s_ in range(1, k + 1):
                f = s_ / k
                t = dep + f * d / v
                if t > win_end:
                    return True
                c = g.index(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
                if c is not None and busy(c, t - half, t + half) is not None:
                    return False
            return True

        out, vwaits = [0], {}
        i, t, head = 0, now, self.yaw
        while i < n - 1:
            stop = next((a for a in anchors if a > i), n - 1)
            for j in range(stop, i, -1):
                if j > i + 1 and not clear(i, j):
                    continue
                dep, h, wait = depart(i, j, t, head)
                if j == i + 1 or free(i, j, t, dep):
                    break
            if wait is not None:
                vwaits[len(out) - 1] = wait
            t = dep + math.dist(pts[i], pts[j]) / v
            head = h
            out.append(j)
            i = j
        return [pts[k] for k in out], vwaits

    def _st_search(self, now: float, res, v: float) -> tuple | None:
        cm, nav, sc = self.cost, self.nav, self.stc
        e = cm.ends((self.x, self.y), self.goal, float(nav["goal_tolerance_m"]))
        if e is None or e[2] or e[0] == e[1]:
            return None  # a start in lethal space escapes on the static path first
        si, gi, _ = e
        ctg = self._ctg
        if ctg is None or ctg.goal != gi or ctg.version != cm.version:
            ctg = self._ctg = ST.CostToGo(cm, gi, si, int(nav["max_expansions"]))
        self.counters["st_plans"] += 1
        # The follower's stops (robot.py _follow): it starts again from rest
        # in v / 2a more than it would take at speed, and at a corner it also
        # turns in place until within 30 degrees of the new heading.
        states = ST.search(cm, si, gi, res, ctg, t0=now, v=v, window_s=float(sc["window_s"]),
                           wait_s=float(sc["wait_s"]), max_expansions=int(sc["max_expansions"]),
                           yaw_rate=self.yaw_rate, restart_s=v / (2.0 * self.accel))
        return None if states is None else ST.schedule(states)

    def _check_st(self, now: float) -> None:
        """Re-plan when what the path was planned against has changed and
        the path now meets an outranking peer, or waits for one that may
        have passed; if it still meets one, the hold."""
        c, sc = self.icfg, self.stc
        ds, win = float(c["sample_s"]), float(sc["window_s"])
        res, key = self._reservations(now)

        span = win * CHECK_FRAC

        def meets():
            if res is None:
                return None, None, None
            tl = self._timed(now, span)
            taus, own = self._to_end(tl, *I.along_timed(tl, span, ds))
            return taus, own, res.first_busy(own, now + taus, self._check_m())

        taus, own, hit = meets()
        # Re-plan for news only: a conflict with an intent the path was
        # already planned against comes out the same plan again (a third
        # of the re-plans for intents did, bench_narrow at 20 robots,
        # 2026-11-28); the hold below has it. A planned wait re-plans on
        # any change: the peer it waits for may have gone by.
        news = hit is not None and (hit[1], self.intents[hit[1]]["at"]) not in (self.st_key or ())
        if key != self.st_key and (news or self.st_waits) \
                and now >= self.next_replan_ok and now >= self.next_st_replan:
            self.next_st_replan = now + float(sc["replan_s"])
            self._replan("intent")
            if not self.path:
                self._end_hold(now)
                return
            taus, own, hit = meets()
        want = None
        if hit is not None:
            # Still in a peer's way: the search found nothing, or the path is
            # older than the intent and may not be re-planned yet.
            i_c, j = hit
            pts = self.intents[j]["pts"]
            i = I.safe_hold(own, i_c, pts, now, float(c["clear_m"]), ds)
            if i is not None and i <= 1 and \
                    I.clears_at(own, now + taus, pts, float(sc["sep_m"]), i_c) - taus[i] \
                    <= float(c["max_wait_s"]):
                want = j
        self._set_hold(want, now)

    def _planned_wait(self, dt: float, now: float) -> bool:
        """At a vertex the plan waits at, before its time: stand. Booked as a
        wait (nav `wait` / `wait_end`), and it ages the robot's priority as a
        hold does."""
        leave = self.st_waits.get(self.seg)
        if leave is not None and now < leave and \
                math.dist((self.x, self.y), self.path[self.seg]) <= 0.15:
            if self.st_wait_since is None:
                self.st_wait_since = now
                self.counters["st_waits"] += 1
                self.sim.record({"s": "nav", "rid": self.rid, "event": "wait",
                                 "for_s": round(leave - now, 2)})
            self.v = 0.0
            self.counters["st_wait_s"] += dt
            self.yield_leg_s += dt
            if now - self.st_wait_since >= float(self.icfg["yield_max_s"]):
                self._wait_timeout(now)
            return True
        if leave is not None and now >= leave:
            del self.st_waits[self.seg]
        self._end_wait(now)
        return False

    def _end_wait(self, now: float) -> None:
        if self.st_wait_since is None:
            return
        self.sim.record({"s": "nav", "rid": self.rid, "event": "wait_end",
                         "after_s": round(now - self.st_wait_since, 2)})
        self.st_wait_since = None

    def _wait_timeout(self, now: float) -> None:
        """Waiting yield_max_s in one go: something in the predictions is
        wrong (a peer that keeps announcing it is about to come, and
        doesn't). Stop planning around the peers it planned around for as
        long, as the hold does, and plan again."""
        for j, _at in self._res[0] or ():
            self.yield_cool[j] = now + float(self.icfg["yield_max_s"])
        self.sim.record({"s": "nav", "rid": self.rid, "event": "wait_timeout"})
        self.st_waits = {}
        self._end_wait(now)
        if self.replan_due is None:
            self.replan_due = "intent"

    # ---- intent map check (intent.map_check) -----------------------------------

    def _map_check(self, k: int, p: np.ndarray, now: float) -> None:
        """A peer's announced path through a cell this robot's map holds
        occupied: their maps differ there (it hasn't seen a pallet this robot
        has, or this robot's map is the stale one). Send it what this robot
        knows around those cells; it answers with what it knows newer.
        Nothing is sent while the maps agree."""
        if len(p) < 2:
            return
        g, b = self.sim.grid, self.belief
        seg = np.hypot(*np.diff(p[:, :2], axis=0).T)
        cum = np.r_[0.0, np.cumsum(seg)]
        if cum[-1] < 1e-6:
            return
        s = np.arange(0.0, cum[-1], 0.5 * g.res)
        xy = np.c_[np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])]
        cx = np.floor((xy[:, 0] - g.ox) / g.res).astype(np.int64)
        cy = np.floor((xy[:, 1] - g.oy) / g.res).astype(np.int64)
        inside = (cx >= 0) & (cy >= 0) & (cx < g.width) & (cy < g.height)
        idx = (cy * g.width + cx)[inside]
        hit = idx[b.s[idx] == OCC]
        if not len(hit):
            return
        tile = int(b.tile_of(hit[:1])[0])
        if now < self.fix_wait.get((k, tile), -math.inf):
            return
        mc = self.mcfg
        self.fix_wait[(k, tile)] = now + float(mc["backoff_s"])
        off = np.array([(dx, dy) for dx, dy, _ in g.disc_offsets(float(mc["radius_m"]))])
        hx, hy = np.unique(hit) % g.width, np.unique(hit) // g.width
        ax = (hx[:, None] + off[None, :, 0]).ravel()
        ay = (hy[:, None] + off[None, :, 1]).ravel()
        ok = (ax >= 0) & (ay >= 0) & (ax < g.width) & (ay < g.height)
        cells = np.unique(ay[ok] * g.width + ax[ok])
        cells = cells[b.s[cells] != UNKNOWN]
        self.counters["fix_sent"] += 1
        self.counters["fix_cells"] += len(cells)
        self.sim.record({"s": "nav", "rid": self.rid, "event": "map_fix", "to": f"robot_{k}",
                         "cells": int(len(cells))})
        self.sim.send_mapfix(self, k, cells, reply=False)

    def on_mapfix(self, src: int, reply: bool, idx: np.ndarray, st: np.ndarray,
                  ts: np.ndarray, now: float) -> None:
        """A peer's cells where its map and this robot's path differ: merge
        them (newest wins, as for any patch), and send back those this robot
        knows newer, once."""
        b = self.belief
        mine = b.s[idx]
        back = idx[(b.ts[idx] > ts) & (mine != st) & (mine != UNKNOWN)]
        changed = b.merge(idx, st, ts)
        if len(changed):
            self.counters["fix_changed"] += len(changed)
            self.sim.record({"s": "nav", "rid": self.rid, "event": "map_fixed",
                             "by": f"robot_{src}", "cells": int(len(changed))})
            self.on_belief_change(changed, "fix")
        if not reply and len(back):
            self.counters["fix_replies"] += 1
            self.sim.send_mapfix(self, src, back, reply=True)

    def _intent_tick(self, now: float) -> None:
        if self.hold is not None and now - self.hold["since"] >= float(self.icfg["yield_max_s"]):
            # Something in the prediction is wrong (it stopped, it replans in
            # a loop): stop deferring to that peer for as long again.
            j = self.hold["peer"]
            self.yield_cool[j] = now + float(self.icfg["yield_max_s"])
            self.sim.record({"s": "nav", "rid": self.rid, "event": "yield_timeout",
                             "to": _who(j)})
            self._end_hold(now)
        if now >= self.next_intent_check:
            self._check_intents(now)
        if self._intent_dirty or now >= self.next_intent:
            self._announce(now)

    def _record_path(self) -> None:
        self._intent_dirty = True  # every new path is re-announced
        if self.sim.learn is not None:
            self.sim.learn.on_path(self)  # recording only (fleetsim/maplearn.py)
        if self.traffic is not None:
            self.traffic.path_changed()  # where it crosses passages, re-cut on the next tick
        if self.sim.cfg["record"]["paths"]:
            self.sim.record({"s": "path", "rid": self.rid, "purpose": self.purpose,
                             "pts": [[round(x, 2), round(y, 2)] for x, y in self.path]})

    def _clear_goal(self) -> None:
        if self.path:
            self.path = []
            self._record_path()
        self.goal = self.purpose = None
        self.path, self.path_idx, self.seg = [], [], 0
        self.st_waits = {}
        self._end_wait(self.sim.now)
        self.plan_failed_since = self.blocked_since = self.blocked_by = None
        self.local.reset()
        self.replan_due = None
        self.v = 0.0

    def set_goal(self, xy, purpose: str) -> None:
        self._clear_goal()
        self.yield_leg_s = 0.0
        self.goal, self.purpose = tuple(xy), purpose
        self.next_periodic = self.sim.now + float(self.nav["replan_period_s"])
        self._replan("goal")

    def _replan(self, cause: str) -> bool:
        now = self.sim.now
        self.next_replan_ok = now + float(self.nav["min_replan_s"])
        self.replan_due = None
        if self.cost.lanes is not None:
            self.cost.lanes.refresh(now)  # walls changed since: re-cut the lanes (rate-limited)
        plan = self._plan_path(now)
        if cause != "goal":
            self.counters["replans"] += 1
            key = f"replan_{cause}"
            if key in self.counters:
                self.counters[key] += 1
            self.sim.record({"s": "nav", "rid": self.rid, "event": "replan", "cause": cause})
        if plan is None:
            if self.path:
                self.path = []
                self._record_path()
            self.path, self.path_idx = [], []
            self.st_waits = {}
            if self.plan_failed_since is None:
                self.plan_failed_since = now
                self.counters["plan_fail"] += 1
                self.sim.record({"s": "nav", "rid": self.rid, "event": "plan_failed",
                                 "cause": cause})
            return False
        self.plan_failed_since = None
        self._retry_n = 0
        path, self.path, self.st_waits = plan
        g = self.sim.grid
        self.path_idx = [i for i in (g.index(*p) for p in path) if i is not None]
        self.seg = 0
        self._record_path()
        return True

    def _smooth(self, pts: list) -> list:
        """Line-of-sight pruning: drop a cell-centre while the straight line
        from the last kept point to the next stays out of lethal space and
        out of the expensive half of the inflation, so the shortcut keeps
        about the clearance A* chose instead of hugging the wall. With
        keep-right it also may not run further left in a corridor than the
        A* path it replaces did (traffic.Lanes.follows): a taut line would
        put two robots going opposite ways back on one line."""
        if len(pts) <= 2:
            return list(pts)
        ln = self.cost.lanes
        clear = Robot._shortcut_test(self, pts)  # through the class: tests smooth on a stand-in
        if ln is not None:  # lanes: traffic.Lanes.prune
            return [pts[k] for k in ln.prune(pts, clear, self.vmax, self.yaw_rate, self.accel)]
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not clear(i, j):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _shortcut_test(self, pts: list):
        """`_smooth`'s test: clear(i0, i1), the straight line pts[i0] ->
        pts[i1] stays out of lethal space, the expensive half of the
        inflation and, with keep-right, the far side of the lane."""
        cm, g = self.cost, self.sim.grid
        cap = 1.0 + 0.5 * cm.weight
        step = 0.5 * g.res
        ln = cm.lanes
        cells = None if ln is None else [g.index(*p) for p in pts]

        def clear(i0, i1):
            a, b = pts[i0], pts[i1]
            n = max(1, int(math.dist(a, b) / step))
            lane = None if ln is None else ln.direction(a, b)
            for i in range(1, n):
                t = i / n
                j = g.index(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                if j is None or cm.mult[j] > cap:
                    return False
                if lane is not None and not ln.follows(j, cells[i0 + int(t * (i1 - i0) + 0.5)],
                                                       lane):
                    return False
            return True

        return clear

    def path_blocked_in_belief(self) -> bool:
        mult = self.cost.mult
        return any(mult[i] == INF for i in self.path_idx)

    def on_belief_change(self, changed: np.ndarray, cause: str) -> None:
        if not len(changed):
            return
        if self.sim.learn is not None:
            self.sim.learn.on_belief(self, changed, cause)  # recording only
        self.cost.update_cells(changed)
        if self.goal is not None and self.path and self.path_blocked_in_belief():
            self.replan_due = cause if self.replan_due is None else self.replan_due

    def ahead(self, dist_m: float) -> list:
        """The remaining path from here, cut at dist_m."""
        pts = [(self.x, self.y)]
        left = dist_m
        for p in self.path[self.seg + 1:]:
            d = math.dist(pts[-1], p)
            if d >= left:
                f = left / max(d, 1e-9)
                pts.append((pts[-1][0] + f * (p[0] - pts[-1][0]),
                            pts[-1][1] + f * (p[1] - pts[-1][1])))
                break
            pts.append(p)
            left -= d
        return pts

    def _drive(self, dt: float, now: float) -> None:
        if self.goal is None:
            return
        nav = self.nav
        if not self.path:
            if self.plan_failed_since is not None and \
                    now - self.plan_failed_since >= float(nav["plan_fail_s"]):
                self.sim.record({"s": "nav", "rid": self.rid, "event": "gave_up", "cause": "no_path"})
                self._nav_done(False)
            elif now >= self.next_replan_ok:
                # A failed search floods the whole reachable floor; back off
                # 0.5, 1, 2, 4 s between retries instead of paying that
                # every min_replan_s.
                self._replan("retry")
                if not self.path:
                    self._retry_n += 1
                    self.next_replan_ok = now + min(4.0, float(nav["min_replan_s"]) * 2 ** self._retry_n)
            return
        if self.replan_due is not None and now >= self.next_replan_ok:
            self._replan(self.replan_due)
            if not self.path:
                return
        elif now >= self.next_periodic:
            self.next_periodic = now + float(nav["replan_period_s"])
            if now >= self.next_replan_ok:
                self._replan("periodic")
                if not self.path:
                    return
        end = self.path[-1]
        if math.dist((self.x, self.y), end) <= 0.05 or self.seg >= len(self.path) - 1:
            ok = math.dist((self.x, self.y), self.goal) <= float(nav["goal_tolerance_m"]) + 0.05
            self._nav_done(ok)
            return
        if now < self.pause_until:
            self.v = 0.0
            return
        if (self.st_waits or self.st_wait_since is not None) and self._planned_wait(dt, now):
            return  # a wait the space-time plan has here (fleetsim/spacetime.py)
        if self.hold is not None:  # yielding to a peer's intent (fleetsim/intent.py)
            self.v = 0.0
            self.yield_leg_s += dt
            self.counters["yield_s"] += dt
            return
        if self.pass_hold is not None:  # short of a passage another robot holds (traffic.py)
            self.v = 0.0
            self.counters["pass_hold_s"] += dt
            return
        rate = float(nav["hiccup_rate_hz"])
        if rate > 0 and self.rng.random() < rate * dt:
            self.pause_until = now + float(nav["hiccup_s"])
            self.sim.record({"s": "nav", "rid": self.rid, "event": "recovery"})
            self.v = 0.0
            return
        # The local layer (fleetsim/local/, nav.local) decides; the robot
        # does it and keeps the books, the same for every method.
        d = self.local.decide(dt, now)
        if d.act == LOCAL.DRIVE:
            self.end_stop(now)
            if d.vel is None:
                self._follow(dt, d.speed)
            else:
                self._track(dt, d.vel)
            return
        self.v = 0.0
        if self.blocked_since is None:
            self.blocked_since, self.blocked_by = now, d.by
            self.sim.record({"s": "nav", "rid": self.rid, "event": "blocked", "by": d.by})
        self.counters["blocked_s"] += dt
        if d.act == LOCAL.GIVE_UP:
            self.counters["stuck"] += 1
            self.sim.record({"s": "nav", "rid": self.rid, "event": "gave_up", "cause": "blocked"})
            self._nav_done(False)
            return
        if d.around:
            for ox, oy, rad in d.around:
                self.overlay.add(ox, oy, rad, now)
            self._replan("blocked")

    def end_stop(self, now: float) -> None:
        """Close the open stop, if any (the local layer says drive on, or a
        hold starts: a held robot isn't checked for blockers)."""
        if self.blocked_since is None:
            return
        self.sim.record({"s": "nav", "rid": self.rid, "event": "unblocked",
                         "after_s": round(now - self.blocked_since, 2)})
        self.blocked_since = self.blocked_by = None
        self.local.reset()

    def _follow(self, dt: float, cap: float | None = None) -> None:
        """The path follower: drive the smoothed path exactly, no faster
        than `cap` when the local layer gave one (Decision.speed)."""
        # Heading: turn toward the current segment; drive only when roughly
        # facing it (rotate in place at a sharp corner, as a diff drive does).
        a, b = (self.x, self.y), self.path[self.seg + 1]
        want = math.atan2(b[1] - a[1], b[0] - a[0])
        err = wrap(want - self.yaw)
        turn = max(-self.yaw_rate * dt, min(self.yaw_rate * dt, err))
        self.yaw = wrap(self.yaw + turn)
        err = wrap(want - self.yaw)
        left = path_length([a] + self.path[self.seg + 1:])
        v_cap = min(self.vmax, math.sqrt(2 * self.accel * left))
        if cap is not None:
            v_cap = min(v_cap, cap)
        target = 0.0 if abs(err) > math.radians(30) else v_cap * math.cos(err)
        self.v = min(target, self.v + self.accel * dt) if target > self.v else target
        step = self.v * dt
        x, y, seg = self.x, self.y, self.seg
        while step > 1e-9 and seg < len(self.path) - 1:
            nxt = self.path[seg + 1]
            d = math.dist((x, y), nxt)
            if d <= step:
                x, y, step, seg = nxt[0], nxt[1], step - d, seg + 1
            else:
                f = step / d
                x, y, step = x + f * (nxt[0] - x), y + f * (nxt[1] - y), 0.0
        if (x, y) != (self.x, self.y):
            if self.sim.try_move(self, x, y):
                self.seg = seg
                # Turned past a corner: face the next segment over the
                # following steps rather than snapping.
            else:
                self.v = 0.0

    # ---- velocity commands (a local layer that answers with a velocity) -------

    def velocity(self) -> tuple[float, float]:
        """What the robot is doing: its speed along its heading."""
        return (self.v * math.cos(self.yaw), self.v * math.sin(self.yaw))

    def on_path(self, tol_m: float = 0.05) -> bool:
        """On the segment it is driving (not pushed off it by a dodge)."""
        return LOCAL.seg_dist((self.x, self.y), self.path[self.seg], self.path[self.seg + 1]) <= tol_m

    def preferred_velocity(self) -> tuple[float, float]:
        """The path follower's velocity: toward the next path point, at the
        speed `_follow` would drive (max speed, slow enough to stop at the
        end), whatever the heading."""
        a, b = (self.x, self.y), self.path[self.seg + 1]
        d = math.dist(a, b)
        if d < 1e-9:
            return (0.0, 0.0)
        v = min(self.vmax, math.sqrt(2 * self.accel * path_length([a] + self.path[self.seg + 1:])))
        return (v * (b[0] - a[0]) / d, v * (b[1] - a[1]) / d)

    def track_step(self, dt: float, vel: tuple[float, float]) -> tuple[float, float, float, float]:
        """The step `_track` would take toward `vel` from here, as (x, y,
        yaw, v), nothing applied: a diff drive turns toward the velocity at
        yaw_rate and drives the part of it along its heading (none while
        more than 30 degrees off: it turns in place first, as `_follow`
        does), accelerating at accel, braking at once. On the last segment
        it lands on the end when within the step (arrival wants 5 cm)."""
        vx, vy = vel
        sp = math.hypot(vx, vy)
        yaw, target = self.yaw, 0.0
        if sp > 1e-9:
            want = math.atan2(vy, vx)
            err = wrap(want - yaw)
            yaw = wrap(yaw + max(-self.yaw_rate * dt, min(self.yaw_rate * dt, err)))
            err = wrap(want - yaw)
            target = 0.0 if abs(err) > math.radians(30) else sp * math.cos(err)
        v = min(target, self.v + self.accel * dt) if target > self.v else target
        step = v * dt
        x, y = self.x + step * math.cos(yaw), self.y + step * math.sin(yaw)
        end = self.path[-1]
        if self.seg >= len(self.path) - 2 and math.dist((self.x, self.y), end) <= step:
            x, y = end
        return x, y, yaw, v

    def _track(self, dt: float, vel: tuple[float, float]) -> None:
        """Drive a world-frame velocity (`track_step`). The robot moves along
        its heading, not along the path, so path progress follows where it
        got to (`_progress`). It never drives from a cell its costmap holds
        free into a lethal one: the guard that keeps a velocity method off
        walls whatever it asked for."""
        x, y, self.yaw, self.v = self.track_step(dt, vel)
        if self.v * dt <= 1e-9:
            return
        g, mult = self.sim.grid, self.cost.mult
        i_to, i_at = g.index(x, y), g.index(self.x, self.y)
        if i_to is None or (mult[i_to] == INF and i_at is not None and mult[i_at] != INF):
            # Blocked by the guard: off its path (a dodge) the straight line to
            # the next path point can clip a corner, so plan again from here.
            self.v = 0.0
            if self.replan_due is None:
                self.replan_due = "guard"
            return
        if self.sim.try_move(self, x, y):
            self._progress()
        else:
            self.v = 0.0

    def _progress(self) -> None:
        """Advance `seg` past path points the robot has reached or passed
        (its projection on the segment is beyond the point), the end only
        by reaching it."""
        p, n = (self.x, self.y), len(self.path)
        while self.seg < n - 2:
            a, b = self.path[self.seg], self.path[self.seg + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy
            if math.dist(p, b) > 0.1 and L2 > 1e-12 and \
                    (p[0] - a[0]) * dx + (p[1] - a[1]) * dy < L2:
                break
            self.seg += 1

    # ---- sensing --------------------------------------------------------------

    def sense(self, now: float) -> None:
        sim = self.sim
        free, occ, dets = self.sensor.scan(self.x, self.y, self.yaw, sim.static_flat,
                                           sim.robot_owner_flat, sim.actor_owner_flat, self.node)
        changed = self.belief.observe(free, occ, now)
        if sim.track_flips and len(self.belief.flipped):
            self.flip_tiles.update(np.unique(self.belief.tile_of(self.belief.flipped)).tolist())
        self.on_belief_change(changed, "sensed")
        out = []
        for kind, ident, x, y in dets:
            prev = self._det_prev.get((kind, ident))
            vx = vy = 0.0
            if prev is not None and 0 < now - prev[2] <= 1.0:
                vx, vy = (x - prev[0]) / (now - prev[2]), (y - prev[1]) / (now - prev[2])
            self._det_prev[(kind, ident)] = (x, y, now)
            out.append((kind, ident, x, y, now, vx, vy))
        self.dets = out
        if self.mvcfg is not None:
            self._mover_intents(now)
        if sim.cfg["obstacle_share"]["enabled"]:
            self._share_movers(now)

    def _mover_intents(self, now: float) -> None:
        """Movers the camera sees, as intents: where each will be over
        intent.movers.horizon_s if it keeps its (smoothed) velocity, stopping
        at this robot's own costmap's walls (nodes/mover_predict.py's cv
        mode), under a priority nothing outranks: a mover never yields
        (simtest/world.py). The hold and the space-time search then treat it
        as they treat a peer that outranks this robot, so the robot waits
        short of a walker's line, or takes the other aisle, seconds before
        the local layer would have stopped it on that line. Keyed below 0
        (-1 - actor index), re-made on every scan it is seen in, and aged
        out by intent.ttl_s like any intent."""
        c = self.mvcfg
        self.mv_tracks.update(self.dets, now)
        for kind, ident, x, y, _t, _vx, _vy in self.dets:
            if kind != "actor":
                continue  # peers announce their own
            tr = self.mv_tracks.get(kind, ident, int(c["min_hits"]))
            if tr is None or math.hypot(tr[0], tr[1]) < float(c["min_speed_mps"]):
                continue
            cv = MP.predict((x, y), tr[:2], blocked=self.cost.lethal_xy,
                            cfg={"horizon_s": float(c["horizon_s"]), "step_s": float(c["step_s"])})[0]
            rel = [[round(float(px), 2), round(float(py), 2), round(float(t), 2)]
                   for (px, py), t in zip(cv["xy"], cv["t"])]
            p = np.array(rel, dtype=float)
            p[:, 2] += now
            self.intents[-1 - ident] = {"prio": (-1, 0, ident), "pts": p, "at": now, "end": False,
                                        "msg": {"pts": rel}}

    def _share_movers(self, now: float) -> None:
        """Movers the camera sees that are NOT a peer this robot knows from
        Status (on the robots, dynamic_obstacle_filter tells peers apart the
        same way: by their self-reported pose) go out as obstacle notices."""
        cfg = self.sim.cfg["obstacle_share"]
        st_ttl = float(self.sim.cfg["status"]["ttl_s"])
        known = self.sim.seen_xy[self.k][now - self.sim.seen_t[self.k] <= st_ttl]
        for kind, ident, x, y, t, vx, vy in self.dets:
            if len(known) and np.min(np.hypot(known[:, 0] - x, known[:, 1] - y)) < 0.6:
                continue
            if now - self._last_share < float(cfg["min_interval_s"]):
                continue
            self._last_share = now
            r = self.sim.actor_radius(ident) if kind == "actor" else self.body_r
            self.sim.share_obstacle(self, {"x": x, "y": y, "vx": vx, "vy": vy, "r": r,
                                           "t": now, "expiry_s": float(cfg["expiry_s"]),
                                           "id": f"{self.rid}:{kind}{ident}"})

    def on_obstacle(self, o: dict, now: float) -> None:
        self.remote_obs.append({**o, "expires": o["t"] + o["expiry_s"]})

    # ---- one step ---------------------------------------------------------------

    def step(self, dt: float, now: float) -> None:
        if not self.alive:
            return
        self.overlay.expire(now)
        if now >= self.next_sense:
            # A robot standing still sees the same static world: scan it at
            # idle_hz (still enough to notice a peer or mover coming).
            pose = (round(self.x, 3), round(self.y, 3), round(self.yaw, 3))
            still = pose == self._scan_pose and self.goal is None
            sc = self.sim.cfg["sensing"]
            self.next_sense = now + 1.0 / float(sc["idle_hz"] if still else sc["hz"])
            self._scan_pose = pose
            self.sense(now)
        self.core.set_pose((self.x, self.y), now)
        self.core_call(self.core.tick, now)
        self._fsm(now)
        if self.icfg["enabled"]:
            self._intent_tick(now)
        if self.traffic is not None:
            self.traffic.tick(now)
        self._drive(dt, now)
        if self.core.battery_pct is not None:
            self.core.drive(dt, self.v > 0.02)
