"""Space-time planning against path intents (`intent.plan: spacetime`).

The hold (fleetsim/intent.py) decides only WHEN the lower-priority robot of
a predicted conflict moves: it waits at a safe point on the path it already
has. Here it also decides WHERE: it plans its path in space and time around
the intents of the robots that outrank it, so it can take another aisle, or
wait where waiting is cheaper, and announce that plan in turn. Design
(2026-11-28; docs/fleetsim.md "Space-time planning"):

  * Prioritised planning, decentralised. Each robot plans against the
    intents it has heard from the robots that outrank it (`Robot.prio`, the
    hold's order) and ignores the rest: they plan around it. No message is
    added; the intents already carry timed points. Nothing is agreed, so a
    lost or stale intent can still leave two robots planning into each
    other: the local layer stays the backstop, as it is for the hold.
  * `Reservations`: per cell, the time intervals in which an outranking
    peer is announced within `sep_m` of it, padded by `pad_s` plus
    `pad_per_s` per second ahead of the announcement (the prediction's
    error grows with how far ahead it looks), and optionally widened by
    `lead_s` before and `trail_s` after (the local layer stops a robot for
    a peer within reach of the path it has ahead; measured, they made no
    difference, so 0). A peer standing still counts whatever its rank (it
    plans around no one) and is taken where it stands for `stand_s`; a peer
    whose path ends inside its announcement (its goal) stays there `end_s`
    past its arrival. Parts are worked out once per intent message, in its
    own offsets, and shared by every robot that hears it.
  * `search`: A* over (cell, time) on the robot's own costmap: the eight
    moves and a wait of `wait_s`, each move timed at the predicted speed,
    a change of direction of 90 degrees or more (a corner the smoother
    keeps) costing the stop, turn in place and start it takes the
    follower (`turn_table`). Only the first `window_s` are planned around
    peers; past it
    the search is the static one (RHCR's windowed planning: the window is
    re-planned as intents change). A wait costs what driving for as long
    would, so a wait and a detour compare in the same units.
  * `CostToGo`: the search's heuristic, the exact static cost from a cell
    to the goal, from a backward A* resumed whenever it is asked for a cell
    it hasn't reached (WHCA*'s Reverse Resumable A*, Silver 2005). With an
    exact heuristic the search runs straight down the static path wherever
    no peer is in the way, and only spreads where one is.

The robot (fleetsim/robot.py `_plan_path`) plans statically first and runs
the search only when that path, timed as it will be driven, meets a
reservation: most plans meet none, and cost what they did. A search's path
is then smoothed in time as well as space (`Robot._smooth_timed`): a
shortcut must keep off the peers at the times the robot will drive it, and
where it would run ahead of the plan's schedule the robot waits to keep it.
Smoothed for walls alone, the sidesteps were straightened away and the
shortcuts ran ahead of the plan into the peers it had been planned around.
"""
from __future__ import annotations

import heapq
import math

import numpy as np


# Touching is not meeting, in `first_busy`: sample times are on a 0.25 s grid
# and reservation edges on a 0.1 s one, so an edge falls exactly on a sample
# often, and rounding then decided the tie (2026-11-28).
TIE_S = 1e-6


class Shape:
    """How a peer's intent becomes reservations: the spacetime config's
    sep_m, pads, lead and trail, stand_s and end_s."""

    def __init__(self, grid, sep_m: float, pad_s: float, pad_per_s: float, stand_s: float,
                 end_s: float, lead_s: float = 0.0, trail_s: float = 0.0, ds: float = 0.2):
        self.grid = grid
        self.sep = float(sep_m)
        self.pad = float(pad_s)
        self.pad_per = float(pad_per_s)
        self.lead = float(lead_s)
        self.trail = float(trail_s)
        self.stand = float(stand_s)
        self.end = float(end_s)
        self.ds = float(ds)
        r = int(math.ceil(self.sep / grid.res)) + 1
        oy, ox = np.mgrid[-r:r + 1, -r:r + 1]
        self._off = np.c_[ox.ravel(), oy.ravel()]

    def part(self, pts_abs: np.ndarray, ended: bool = False) -> tuple:
        """One peer's intent, [[x, y, t], ...] on the planner's clock, as
        (cells sorted, from, until, closest): one interval per cell, its
        first to its last moment there, and how close it comes to the cell's
        centre. A peer that comes back past a cell (out of a dead end) holds
        it in between too, which only errs on the safe side."""
        p = np.asarray(pts_abs, dtype=float).reshape(-1, 3)
        none = (np.zeros(0, np.int64), np.zeros(0), np.zeros(0), np.zeros(0))
        if not len(p):
            return none
        t0 = p[0, 2]
        if len(p) < 2 or p[-1, 2] - t0 < 1e-6:
            times = np.array([t0, t0 + self.stand])
            xy = np.repeat(p[:1, :2], 2, axis=0)
        else:
            times = np.arange(t0, p[-1, 2], self.ds)
            times = np.r_[times, p[-1, 2]]
            xy = np.c_[np.interp(times, p[:, 2], p[:, 0]), np.interp(times, p[:, 2], p[:, 1])]
            if ended and self.end > 0:
                times = np.r_[times, p[-1, 2] + self.end]
                xy = np.r_[xy, p[-1:, :2]]
        g = self.grid
        cx = np.floor((xy[:, 0] - g.ox) / g.res).astype(np.int64)
        cy = np.floor((xy[:, 1] - g.oy) / g.res).astype(np.int64)
        ax = cx[:, None] + self._off[None, :, 0]
        ay = cy[:, None] + self._off[None, :, 1]
        d = np.hypot(g.ox + (ax + 0.5) * g.res - xy[:, :1], g.oy + (ay + 0.5) * g.res - xy[:, 1:])
        ok = (d < self.sep) & (ax >= 0) & (ay >= 0) & (ax < g.width) & (ay < g.height)
        if not ok.any():
            return none
        cells = (ay * g.width + ax)[ok]
        ts = np.broadcast_to(times[:, None], ok.shape)[ok]
        dd = d[ok]
        order = np.argsort(cells, kind="stable")
        cells, ts, dd = cells[order], ts[order], dd[order]
        uniq, first = np.unique(cells, return_index=True)
        lo = np.minimum.reduceat(ts, first)
        hi = np.maximum.reduceat(ts, first)
        lo = lo - (self.lead + self.pad + self.pad_per * (lo - t0))
        hi = hi + (self.trail + self.pad + self.pad_per * (hi - t0))
        return uniq, lo, hi, np.minimum.reduceat(dd, first)


class Reservations:
    """Where the peers a robot plans around have said they will be, and
    when: per peer, `Shape.part` arrays. A trajectory is checked against the
    arrays at once (`first_busy`, the 4 Hz conflict check); the per-cell
    table the search asks (`busy`) is built the first time it is asked.
    Parts are worked out once per intent heard (Robot._reservations caches
    them): rebuilding every peer's whole set whenever any one of them spoke
    was most of a space-time run's time (2026-11-28, parked robots speak
    every second)."""

    def __init__(self, grid, parts: list):
        """parts: [(peer, (cells, from, until, closest), base)], times in the
        part being `base` earlier than on the planner's clock: a part is
        worked out once per intent sent, in the intent's own offsets, and
        every robot that hears it shifts it to when it heard it."""
        self.grid = grid
        self.parts = [(k, c, lo, hi, dmin, float(base))
                      for k, (c, lo, hi, dmin), base in parts if len(c)]
        self._iv: dict[int, list] | None = None

    @property
    def iv(self) -> dict[int, list]:
        if self._iv is None:
            iv: dict[int, list] = {}
            for k, c, lo, hi, dmin, base in self.parts:
                for j, a, b, dm in zip(c.tolist(), (lo + base).tolist(), (hi + base).tolist(),
                                       dmin.tolist()):
                    lst = iv.get(j)
                    if lst is None:
                        iv[j] = [(a, b, k, dm)]
                    else:
                        lst.append((a, b, k, dm))
            self._iv = iv
        return self._iv

    def busy(self, j: int, t0: float, t1: float) -> int | None:
        """The peer holding cell j at some moment in [t0, t1], or None."""
        lst = self.iv.get(j)
        if lst:
            for a, b, k, _dm in lst:
                if a < t1 and b > t0:
                    return k
        return None

    def first_busy(self, xy: np.ndarray, times: np.ndarray,
                   within_m: float | None = None) -> tuple[int, int] | None:
        """(sample index, peer) of the first sample of a timed trajectory that
        meets a reservation, or None. Each sample stands for the time up to
        the next one. `within_m`: only where the peer comes that close to the
        cell, not the whole sep_m (the conflict check's slack)."""
        g = self.grid
        if not len(xy) or not self.parts:
            return None
        cx = np.floor((xy[:, 0] - g.ox) / g.res).astype(np.int64)
        cy = np.floor((xy[:, 1] - g.oy) / g.res).astype(np.int64)
        inside = (cx >= 0) & (cy >= 0) & (cx < g.width) & (cy < g.height)
        idx = np.where(inside, cy * g.width + cx, -1)
        t = np.asarray(times, dtype=float)
        dt = t[1] - t[0] if len(t) > 1 else 0.0
        best = None
        for k, c, lo, hi, dmin, base in self.parts:
            at = np.minimum(np.searchsorted(c, idx), len(c) - 1)
            tb = t - base
            m = (c[at] == idx) & (lo[at] < tb + dt - TIE_S) & (hi[at] > tb + TIE_S)
            if within_m is not None:
                m &= dmin[at] < within_m
            hit = np.flatnonzero(m)
            if len(hit) and (best is None or hit[0] < best[0]):
                best = (int(hit[0]), k)
        return best


class CostToGo:
    """Exact static cost from a cell to the goal, on the costmap as it was
    when this was made: a backward A* from the goal toward `toward`,
    resumed for any cell asked for that it hasn't closed. Costs are the
    forward search's: a step into cell j in direction d costs step x the
    d-array's multiplier at j (planner.Costmap.use_step_arrays)."""

    def __init__(self, cm, goal: int, toward: int, max_expansions: int):
        g = cm.grid
        self.w, self.h = g.width, g.height
        self.wint, self.nbrs = cm.wint, cm._nbrs
        self.goal = goal
        self.version = cm.version
        self.tx, self.ty = toward % self.w, toward // self.w
        self.gx, self.gy = goal % self.w, goal // self.w
        self.best = {goal: 0}
        self.closed: dict[int, int] = {}
        self.heap = [(self._oct(goal, self.tx, self.ty), 0, goal)]
        self.left = int(max_expansions)

    def _oct(self, i: int, tx: int, ty: int) -> int:
        ax, ay = abs(i % self.w - tx), abs(i // self.w - ty)
        return 1000 * (1000 * ax + 414 * ay) if ax > ay else 1000 * (1000 * ay + 414 * ax)

    def __call__(self, j: int) -> int:
        c = self.closed.get(j)
        if c is not None:
            return c
        w, h, wint, nbrs = self.w, self.h, self.wint, self.nbrs
        best, closed, heap = self.best, self.closed, self.heap
        tx, ty = self.tx, self.ty
        pop, push = heapq.heappop, heapq.heappush
        while heap and self.left > 0:
            _f, gs, i = pop(heap)
            if i in closed or gs > best[i]:
                continue
            closed[i] = gs
            self.left -= 1
            x, y = i % w, i // w
            for dx, dy, step, wd in nbrs:
                # the forward step p -> i in direction (dx, dy)
                px, py = x - dx, y - dy
                if px < 0 or py < 0 or px >= w or py >= h:
                    continue
                p = py * w + px
                if wint[p] == 0 or p in closed:
                    continue
                wi = wd[i]
                if wi == 0:
                    continue
                if step > 1000 and (wint[py * w + x] == 0 or wint[y * w + px] == 0):
                    continue
                ng = gs + step * wi
                old = best.get(p)
                if old is None or ng < old:
                    best[p] = ng
                    push(heap, (ng + self._oct(p, tx, ty), ng, p))
            if i == j:
                return gs
        # Out of budget (or unreachable): octile to the goal never overestimates.
        return self._oct(j, self.gx, self.gy)


def turn_table(nbrs, yaw_rate: float | None, restart_s: float) -> list[list[float]]:
    """What changing from move direction a to b adds to the time: for 90
    degrees and more (a corner the smoother keeps), the follower's stop,
    turn in place down to 30 degrees, and start again (robot.py _follow).
    45 degrees adds nothing: on the grid that is the staircase of a slanted
    line, which the smoother straightens. A dodge (out and back, 180
    degrees) is ~3 s of turning; costed at 90 degrees' 1.5 s, the robots
    drove such plans seconds behind them (2026-11-28)."""
    lim = math.radians(30.0)
    out = []
    for a in nbrs:
        row = []
        for b in nbrs:
            dot = (a[0] * b[0] + a[1] * b[1]) / (math.hypot(a[0], a[1]) * math.hypot(b[0], b[1]))
            ang = math.acos(max(-1.0, min(1.0, dot)))
            row.append((ang - lim) / yaw_rate + restart_s
                       if yaw_rate and ang > math.radians(60.0) else 0.0)
        out.append(row)
    return out


def search(cm, si: int, gi: int, res: Reservations, h: CostToGo, *, t0: float, v: float,
           window_s: float, wait_s: float, max_expansions: int, yaw_rate: float | None = None,
           restart_s: float = 0.0) -> list[tuple[int, float]] | None:
    """[(cell, time), ...] from si at t0 to gi, a repeated cell being a wait
    there, or None (no plan within max_expansions). With yaw_rate, sharp
    changes of direction cost their turn (`turn_table`); `restart_s`: what
    starting again after a stop adds."""
    g = cm.grid
    w, ht = g.width, g.height
    wint, nbrs = cm.wint, cm._nbrs
    dur = [g.res * (step / 1000.0) / v for _dx, _dy, step, _wd in nbrs]
    turn = turn_table(nbrs, yaw_rate, restart_s)
    wait_cost = int(round(wait_s * v / g.res * 1_000_000))
    nb = int(window_s / wait_s) + 2
    start = si * nb
    best = {start: 0}
    tt = {start: t0}
    came = {start: None}
    how = {start: -2}   # -2 the start, -1 a wait, else the move's direction
    heap = [(h(si), 0, start)]
    pop, push = heapq.heappop, heapq.heappush
    n = 0
    found = None
    while heap:
        _f, ngs, key = pop(heap)
        gs = -ngs
        if gs > best[key]:
            continue
        j = key // nb if key >= 0 else -key - 1
        if j == gi:
            found = key
            break
        n += 1
        if n > max_expansions:
            return None
        t, last, inwin = tt[key], how[key], key >= 0
        x, y = j % w, j // w
        for d in range(8):
            dx, dy, step, wd = nbrs[d]
            nx, ny = x + dx, y + dy
            if nx < 0 or ny < 0 or nx >= w or ny >= ht:
                continue
            nj = ny * w + nx
            wj = wd[nj]
            if wj == 0:
                continue
            if step > 1000 and (wint[y * w + nx] == 0 or wint[ny * w + x] == 0):
                continue
            t2 = t + dur[d]
            if last == -1:
                t2 += restart_s
            elif last >= 0:
                t2 += turn[last][d]
            if inwin:
                if res.busy(nj, t, t2) is not None:
                    continue
                nkey = -(nj + 1) if t2 - t0 >= window_s else nj * nb + int((t2 - t0) / wait_s)
            else:
                nkey = -(nj + 1)
            ng = gs + step * wj
            old = best.get(nkey)
            if old is None or ng < old:
                best[nkey], tt[nkey], came[nkey], how[nkey] = ng, t2, key, d
                push(heap, (ng + h(nj), -ng, nkey))
        if inwin:
            t2 = t + wait_s
            if res.busy(j, t, t2) is None:
                nkey = -(j + 1) if t2 - t0 >= window_s else j * nb + int((t2 - t0) / wait_s)
                ng = gs + wait_cost
                old = best.get(nkey)
                if old is None or ng < old:
                    best[nkey], tt[nkey], came[nkey], how[nkey] = ng, t2, key, -1
                    push(heap, (ng + h(j), -ng, nkey))
    if found is None:
        return None
    out = []
    key = found
    while key is not None:
        out.append((key // nb if key >= 0 else -key - 1, tt[key]))
        key = came[key]
    out.reverse()
    return out


def schedule(states: list[tuple[int, float]]) -> tuple[list[int], list[float], dict[int, float]]:
    """(cells, leave, waits): the cells in order, when the plan leaves each,
    and {index in cells: the time to leave it} for each cell it waits at."""
    cells: list[int] = []
    leave: list[float] = []
    waits: dict[int, float] = {}
    for j, t in states:
        if cells and cells[-1] == j:
            waits[len(cells) - 1] = t
            leave[-1] = t
        else:
            cells.append(j)
            leave.append(t)
    return cells, leave, waits
