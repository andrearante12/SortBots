"""Zones and idle behaviour (`zones.mode`; docs/fleetsim.md "Zones and idle
spots"; issue #51).

Today an idle robot drives back to its home spot on the apron, far from
the shelves and, deep in the racks, out of the gateway's radio reach is
anywhere. Here each robot has a zone of the floor and an idle spot in it,
and (by mode) a preference for, or a claim on, the tasks that start there.
Design (2026-11-29):

  * Idle spots are chosen once per run, greedily and nested, from free
    cells on a `candidate_m` lattice: each next spot is the one that most
    cuts the demand-weighted drive distance from the pickups to the
    nearest spot (a k-median), less `traffic_m` x the share of dock <->
    pickup shortest paths that run through it (a robot parked on a main
    route is in everyone's way), among the cells at least `spacing_m` from
    the spots already chosen and, with `coverage: radio`, with a usable
    radio link (network.LinkModel) to the gateway or to a spot already
    chosen. So the first k spots are always a connected relay chain: an
    idle robot at any of them still hears the gateway's announcements.
  * No claims are sent. Every robot works out the same zones from what it
    already knows: the static layout, the spot order, and the robots it
    hears on Status (live within `live_ttl_s`). With m robots live, the
    first m spots are used, matched to robots greedily by distance from
    each robot's home (fixed, so every robot matches the same way); a
    waypoint's zone is the nearest spot by drive distance. Robots that
    hear different peers can disagree for a while; nothing breaks if they
    do, a task is just priced by two zones' rules.
  * Modes. `idle`: only the idle spot changes (it replaces nav's home
    spot). `soft`: also, the auction's bid (`fleetsim/dispatch/auction.py`)
    is priced by an affinity: `zone`, a task outside the bidder's own zone
    costs `weight` x the extra drive time from its spot to the pickup over
    the owner's from theirs; or `history`, a task in a tile the bidder has
    picked in lately costs up to `history_s` less (no zones in the bid at
    all: each robot grows its own area from where its tasks were). `hard`:
    a robot bids only in its own zone, except in a widened rebid round
    (nobody bid), or, with `help`, when it is idle and the zone's owner is
    busy.

The robots don't do any of this yet.
"""
from __future__ import annotations

import fnmatch
import math

import numpy as np

from .dispatch.costs import UNREACHED, DriveTimes
from .network import LinkModel

MODE_TASK = 1  # Sim.seen_mode: a peer's Status said it is working a task


class Plan:
    """The zones as one robot works them out for one set of live robots."""

    def __init__(self, z: "Zones", live: tuple):
        self.z = z
        self.live = live
        spots = z.order[:len(live)]
        homes = {k: z.sim.robots[k].home for k in live}
        pairs = sorted((math.dist(homes[k], z.cxy[c]), k, c) for k in live for c in spots)
        self.spot: dict[int, int] = {}  # robot k -> candidate index
        used: set = set()
        for _d, k, c in pairs:
            if k not in self.spot and c not in used:
                self.spot[k] = c
                used.add(c)
        self._owner: dict[int, int] = {}

    def spot_xy(self, k: int) -> tuple[float, float]:
        return self.z.cxy[self.spot[k]]

    def dist_m(self, cell: int, k: int) -> float:
        """Drive distance from robot k's idle spot to a cell (inf if none)."""
        d = self.z.spot_field(self.spot[k])[cell]
        return math.inf if d == UNREACHED else d * self.z.res / 1000.0

    def owner(self, cell: int) -> int:
        """The live robot whose zone a cell is in: nearest spot by drive."""
        o = self._owner.get(cell)
        if o is None:
            o = self._owner[cell] = min(self.live, key=lambda k: (self.dist_m(cell, k), k))
        return o


class Zones:
    def __init__(self, sim):
        c = sim.cfg["zones"]
        self.sim, self.c = sim, c
        self.mode = c["mode"]
        g = sim.grid
        self.res = g.res
        self.speed = float(sim.cfg["robots"]["max_speed_mps"])
        self.drive = DriveTimes(sim, live=False)
        self._spot_fields: dict[int, np.ndarray] = {}
        self._plans: dict[tuple, Plan] = {}
        self.demand = self._demand()
        self.cells, self.cxy = self._candidates()
        self.order = self._choose(sim.n)
        self.counts = {"plans": 0}
        # affinity: history, per robot: tile -> (weight, when last decayed)
        self.hist: list[dict] = [{} for _ in range(sim.n)]

    # ---- the static part, once per run -------------------------------------------

    def _demand(self) -> list[tuple[str, float]]:
        """Where tasks start, weighted: the scenario's arrival pattern (its
        `pickup_weights`, if any) or listed tasks, else every shelf. The
        operator knows where its stock is; the robots get it as config."""
        scn, names = self.sim.scn, list(self.sim.waypoints)
        arr = scn.get("task_arrival")
        w: dict[str, float] = {}
        if arr:
            picks = [n for n in names if fnmatch.fnmatch(n, arr.get("pickups", "*"))]
            for n in picks:
                w[n] = pickup_weight(arr, n)
        for t in scn.get("tasks") or []:
            w[t["pickup"]] = w.get(t["pickup"], 0.0) + 1.0
        if not w:
            w = {n: 1.0 for n in names if n.startswith("shelf")}
        total = sum(w.values()) or 1.0
        return [(n, v / total) for n, v in sorted(w.items()) if v > 0]

    def _candidates(self) -> tuple[np.ndarray, list]:
        """Free cells (where a robot's centre may be) on a candidate_m
        lattice, at least 1 m from every waypoint (not on a pick spot)."""
        g, step = self.sim.grid, float(self.c["candidate_m"])
        free = self.drive.free
        xs = np.arange(g.ox + step / 2, g.ox + g.width * g.res, step)
        ys = np.arange(g.oy + step / 2, g.oy + g.height * g.res, step)
        wp = np.array([self.sim.waypoint_xy(n) for n in self.sim.waypoints], dtype=float)
        cells, xy = [], []
        for y in ys:
            for x in xs:
                i = g.index(x, y)
                if i is None or not free[i]:
                    continue
                if len(wp) and np.min(np.hypot(wp[:, 0] - x, wp[:, 1] - y)) < 1.0:
                    continue
                cells.append(i)
                xy.append((float(x), float(y)))
        return np.array(cells, dtype=np.int64), xy

    def _choose(self, n: int) -> list[int]:
        """Up to n idle spots, as candidate indices, in the order chosen."""
        c = self.c
        cells, cxy = self.cells, np.array(self.cxy, dtype=float)
        if not len(cells):
            return []
        D = np.array([self._field_m(self.drive.field(name), cells) for name, _w in self.demand])
        w = np.array([wt for _n, wt in self.demand])
        traffic = self._traffic(cells)
        reach = np.isfinite(D).all(axis=0)
        best = np.full(len(self.demand), float(c["cap_m"]))
        linked = np.ones(len(cells), dtype=bool)
        lm = None
        if c["coverage"] == "radio":
            lm = LinkModel(self.sim.cfg["network"], self.sim.base_static, self.sim.grid)
            gw = np.array(self.sim.gateway_xy, dtype=float)
            linked = lm.usable(np.repeat(gw[None, :], len(cells), 0), cxy, True)
        far = np.ones(len(cells), dtype=bool)
        order: list[int] = []
        spacing = float(c["spacing_m"])
        for _ in range(n):
            ok = linked & far & reach
            if not ok.any():
                ok = far & reach  # nothing linked is left: cover demand anyway
                if not ok.any():
                    break
            gain = (w[:, None] * (best[:, None] - np.minimum(best[:, None], D))).sum(axis=0)
            score = np.where(ok, gain - float(c["traffic_m"]) * traffic, -np.inf)
            j = int(np.argmax(score))
            order.append(j)
            best = np.minimum(best, D[:, j])
            far &= np.hypot(cxy[:, 0] - cxy[j, 0], cxy[:, 1] - cxy[j, 1]) >= spacing
            if lm is not None:
                linked |= lm.usable(cxy, np.repeat(cxy[j][None, :], len(cells), 0))
        return order

    def _field_m(self, f: np.ndarray, cells: np.ndarray) -> np.ndarray:
        d = f[cells].astype(float)
        return np.where(d == UNREACHED, np.inf, d * self.res / 1000.0)

    def _traffic(self, cells: np.ndarray) -> np.ndarray:
        """Per candidate, the demand-weighted share of dock <-> pickup
        shortest paths that pass through it (within 5 % + 1 m of the
        shortest), the traffic a robot parked there would be in."""
        docks = [n for n in self.sim.waypoints if n.startswith("dock")]
        if not docks:
            return np.zeros(len(cells))
        out = np.zeros(len(cells))
        dfs = {d: self.drive.field(d) for d in docks}
        for name, wt in self.demand:
            fs = self.drive.field(name)
            src = self.drive.snap(self.sim.waypoint_xy(name))
            on = np.zeros(len(cells))
            for d in docks:
                fd = dfs[d]
                L = fd[src] if src is not None else UNREACHED
                if L == UNREACHED:
                    continue
                a, b = fd[cells], fs[cells]
                ok = (a != UNREACHED) & (b != UNREACHED)
                on += ok & (a + b <= 1.05 * L + 5000)  # 1/1000 cells: + 1 m
            out += wt * on / len(docks)
        return out

    def spot_field(self, j: int) -> np.ndarray:
        """Drive distances from idle spot j (candidate index), cached."""
        f = self._spot_fields.get(j)
        if f is None:
            f = self._spot_fields[j] = self.drive.field_from(int(self.cells[j]))
        return f

    # ---- a robot's view ----------------------------------------------------------

    def live_of(self, r) -> tuple:
        """The robots r counts as live: itself, and every peer it has heard
        on Status within live_ttl_s. Before live_ttl_s has passed, all of
        them: nobody has spoken yet."""
        sim, now = self.sim, self.sim.now
        ttl = float(self.c["live_ttl_s"])
        if now < ttl:
            return tuple(range(sim.n))
        heard = now - sim.seen_t[r.k] <= ttl
        heard[r.k] = True
        return tuple(int(k) for k in np.flatnonzero(heard))

    def plan(self, r) -> Plan:
        live = self.live_of(r)
        p = self._plans.get(live)
        if p is None:
            p = self._plans[live] = Plan(self, live)
            self.counts["plans"] += 1
        return p

    def _tile(self, xy) -> tuple[int, int]:
        t = float(self.c["history_tile_m"])
        return (int(math.floor(xy[0] / t)), int(math.floor(xy[1] / t)))

    def on_pickup(self, r, xy) -> None:
        """affinity: history: r picked at xy."""
        h, now = self.hist[r.k], self.sim.now
        tile = self._tile(xy)
        wt, at = h.get(tile, (0.0, now))
        h[tile] = (wt * 0.5 ** ((now - at) / float(self.c["history_half_s"])) + 1.0, now)

    def familiarity(self, r, xy) -> float:
        wt, at = self.hist[r.k].get(self._tile(xy), (0.0, self.sim.now))
        return wt * 0.5 ** ((self.sim.now - at) / float(self.c["history_half_s"]))

    def idle_spot(self, r) -> tuple[float, float]:
        p = self.plan(r)
        return p.spot_xy(r.k) if r.k in p.spot else r.home

    # ---- the auction's bid (soft, hard) ----------------------------------------

    def wrap_cost(self, r, core, fn):
        """FleetTasks' cost function with the zone rule on top: (travel s,
        distance m, task s) or None, as fn."""
        mode, c = self.mode, self.c
        weight, helps = float(c["weight"]), bool(c["help"])
        history, hist_s = c["affinity"] == "history", float(c["history_s"])

        def cost(pickup, dropoff=None, start=None):
            est = fn(pickup, dropoff) if start is None else fn(pickup, dropoff, start)
            if est is None or mode not in ("soft", "hard"):
                return est
            if mode == "soft" and history:
                f = self.familiarity(r, pickup)
                return (max(0.0, est[0] - hist_s * f / (1.0 + f)), *est[1:])
            cell = self.drive.snap(pickup)
            if cell is None:
                return est
            p = self.plan(r)
            if r.k not in p.spot:
                return est
            owner = p.owner(cell)
            if owner == r.k:
                return est
            if mode == "hard":
                t = core.alloc.tasks.get(core.alloc.pricing) if core.alloc.pricing is not None \
                    else None
                if t is not None and t.round >= 1:
                    return est  # a widened rebid: nobody in the zone bid
                idle = r.state == "IDLE" and not r.queue
                if helps and idle and self.sim.seen_mode[r.k, owner] == MODE_TASK:
                    return est  # its owner is busy and this robot has nothing to do
                return None
            extra = weight * max(0.0, p.dist_m(cell, r.k) - p.dist_m(cell, owner)) / self.speed
            return (est[0] + extra, *est[1:])

        return cost

    def snapshot(self, live: tuple) -> tuple[dict, np.ndarray]:
        """The zones of one live set, for the replay's Zones view: ({rid:
        its idle spot xy}, an int8 grid of each free cell's owner, robot
        index, -1 where no spot reaches). The sim records it for the robots
        actually alive; each robot works the zones out from the ones it
        hears, which can differ for a while."""
        p = self._plans.get(live) or Plan(self, live)
        ks = sorted(p.spot)
        g = self.sim.grid
        own = np.full(g.size, -1, dtype=np.int8)
        if ks:
            F = np.stack([self.spot_field(p.spot[k]) for k in ks]).astype(np.int64)
            F = np.where(F == UNREACHED, np.iinfo(np.int64).max, F)
            best = np.argmin(F, axis=0)
            ok = F[best, np.arange(g.size)] != np.iinfo(np.int64).max
            own = np.where(ok, np.array(ks, dtype=np.int8)[best], -1).astype(np.int8)
        spots = {f"robot_{k}": [round(v, 2) for v in p.spot_xy(k)] for k in ks}
        return spots, own.reshape(g.height, g.width)

    def summary(self) -> dict:
        return {"spots": len(self.order), "candidates": len(self.cells), **self.counts}


def pickup_weight(arr: dict, name: str) -> float:
    """task_arrival.pickup_weights: {glob: weight}, the first match wins;
    a pickup matching none weighs 1."""
    for pat, wt in (arr.get("pickup_weights") or {}).items():
        if fnmatch.fnmatch(name, pat):
            return float(wt)
    return 1.0


def build(sim) -> Zones | None:
    return None if sim.cfg["zones"]["mode"] == "off" else Zones(sim)
