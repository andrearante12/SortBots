"""How fast to drive the path it already has, given where the movers will be.

The costmap answer to a mover (nodes/obstacle_detector.py's
predicted_obstacles: its footprint swept 1.5 s ahead, marked as obstacles)
has no time in it: the floor a walker will cross in 1.2 s reads the same as
floor that is taken now, so the planner can only swerve or stop for it, and
live it did neither in time (crossing_yield 2026-11-06: tracked 5 s out,
4 contacts; docs/testing.md). The decision that was missing is not WHERE to
drive but WHEN: go first, slow and let it go by, or stop short and wait.
That is a search in two dimensions only, distance along the path against
time, and this module is that search, with no ROS and no grid
(tests/speed_plan_test.py pins it). fleetsim's `nav.local: speed_plan` and
nodes/speed_planner.py both run it.

    plan(path, v0, movers, cfg, prev) -> Plan(v_cap, action, ...)

  * Candidate speed profiles from the speed it has now, under its real
    acceleration and braking: full speed; each of `caps` x full speed; stop
    at a point of the path short of where full speed met a mover (the
    nearest that works, standoff_m back and then every stop_step_m nearer)
    and wait there.
  * A profile puts the robot at a place at a time. A mover prediction
    (nodes/mover_predict.py: modes of timed points with a sigma) puts the
    mover at a place at a time. They CONFLICT if the robot is ever within
        body_r + its radius + margin_m + n_sigma * sigma
    of where the mover is from lead_s later to trail_s earlier. lead_s is
    the gap the robot leaves when it goes FIRST (a robot that clears a
    walker's line 0.1 s ahead of them has not yielded, it has been lucky);
    trail_s the gap when it goes after. The first profile without a
    conflict wins, in that order.
  * Nothing free (a mover first seen when the robot is already on its
    line: the camera's cone is 87 degrees, and a walker comes out from
    behind a rack): of full speed and braking now, whichever keeps the
    larger gap to every prediction (full speed has to win by clear_gap_m:
    head-on the two come out the same, and then it brakes). Stopping where
    it is about to be walked into is not yielding; `clear` drives on out
    of the way.
  * Only the speed for NOW is returned, and the plan is made again on the
    next tick with fresh tracks: a receding horizon, so a wrong prediction
    costs one tick. `prev` is the last action: after a yield, going again
    needs hyst_s more room in time, or a mover whose predicted arrival
    jitters by a tick has the robot lurch forward and stop, forward and
    stop.

Something that STANDS only conflicts where the path takes the robot nearer
to it than it is now (fleetsim's stop_replan has the same rule): what is
beside or behind the robot must not pin it when the path leads away.

What this is not: it never leaves the path. Head-on in an aisle, no speed
is free and none gets clear; the answer is `brake` and whoever called decides what then
(fleetsim: stop_replan's replan-around; live: Nav2's own replanning, and
the collision monitor stays the floor either way).
"""
from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

# Every key is documented in configs/speed_planner.yaml (`plan:`), which may
# override any.
DEFAULTS = {
    "v_max": 0.5,
    "accel": 0.5,
    "decel": 1.0,
    "body_r": 0.3,
    "margin_m": 0.1,
    "n_sigma": 1.0,
    "look_m": 4.0,
    "ds_m": 0.1,
    "dt_s": 0.1,
    "horizon_s": 4.0,
    "lead_s": 0.6,
    "trail_s": 0.2,
    "standoff_m": 0.25,
    "stop_step_m": 0.2,
    "clear_gap_m": 0.05,
    "caps": [0.75, 0.5, 0.25],
    "min_mode_w": 0.05,
    "hyst_s": 0.5,
}

GO, SLOW, YIELD, CLEAR, BRAKE = "go", "slow", "yield", "clear", "brake"


class Plan(NamedTuple):
    v_cap: float                 # drive the path no faster than this, now
    action: str                  # go | slow | yield | clear | brake
    blocker: int | None = None   # index into `movers` of what it is for
    standing: bool = False       # ... and that one is not moving (a wait won't clear it)
    s_stop: float | None = None  # yield: the station it stops at
    t_hit: float | None = None   # when full speed would have met it


def stations(path, look_m: float, ds_m: float) -> tuple[np.ndarray, np.ndarray]:
    """The path from its first point, cut at look_m, as points every ds_m
    and their distance along it."""
    p = np.asarray(path, dtype=float).reshape(-1, 2)
    if len(p) < 2:
        return p[:1], np.zeros(len(p[:1]))
    seg = np.hypot(*np.diff(p, axis=0).T)
    cum = np.r_[0.0, np.cumsum(seg)]
    s = np.arange(0.0, min(float(look_m), cum[-1]) + 1e-9, float(ds_m))
    return np.c_[np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], s


def profile(v0: float, cap: float, s_stop: float | None, c: dict, tg: np.ndarray) -> np.ndarray:
    """Distance along the path at each time of `tg`, from speed v0 toward
    `cap` (and to rest at s_stop when given), at the robot's accel/decel.
    A stop nearer than it can brake to is overshot, as the robot would."""
    acc, dec = float(c["accel"]), float(c["decel"])
    out = np.zeros(len(tg))
    s, v = 0.0, max(0.0, float(v0))
    for i in range(1, len(tg)):
        dt = tg[i] - tg[i - 1]
        lim = cap
        if s_stop is not None:
            # The speed it may still have at the END of this step, and never
            # past the stop: judged at the start of the step, braking began
            # a step late and overshot by 2 cm.
            left = max(0.0, s_stop - s)
            lim = min(lim, math.sqrt(2.0 * dec * max(0.0, left - v * dt)), left / dt)
        v = min(lim, v + acc * dt) if v < lim else max(lim, v - dec * dt)
        s += v * dt
        out[i] = s
    return out


def on_grid(movers: list[dict], c: dict, tg: np.ndarray) -> list[dict]:
    """Each mode above the weight floor on the planner's time grid:
    {"who", "stand", "xy" (T, 2), "R" (T,) the conflict radius, "body"
    the two bodies touching}. Before a mode's first sample and after its
    last it is where that sample put it."""
    out = []
    for i, mv in enumerate(movers):
        for m in mv["modes"]:
            if m["w"] < float(c["min_mode_w"]):
                continue
            t, xy = np.asarray(m["t"], dtype=float), np.asarray(m["xy"], dtype=float)
            body = float(c["body_r"]) + float(mv["r"])
            out.append({"who": i, "stand": m["kind"] == "stand",
                        "xy": np.c_[np.interp(tg, t, xy[:, 0]), np.interp(tg, t, xy[:, 1])],
                        "R": body + float(c["margin_m"]) + float(c["n_sigma"])
                        * np.interp(tg, t, np.asarray(m["sigma"], dtype=float)),
                        "body": body})
    return out


def check(sp: np.ndarray, P: np.ndarray, s: np.ndarray, modes: list[dict], c: dict,
          tg: np.ndarray, pad_s: float = 0.0, lead: bool = True):
    """A profile against every mode: (when, mode index) of its first
    conflict, or (None, None); and the smallest gap between the two bodies
    it ever leaves (same-time positions only), with the mode it is to."""
    rob = np.c_[np.interp(sp, s, P[:, 0]), np.interp(sp, s, P[:, 1])]
    dt_ij = tg[None, :] - tg[:, None]           # mover time - robot time
    lo = -(float(c["trail_s"]) + pad_s) if lead else 0.0
    hi = float(c["lead_s"]) + pad_s if lead else 0.0
    band = (dt_ij >= lo - 1e-9) & (dt_ij <= hi + 1e-9)
    v_end = (sp[-1] - sp[-2]) / (tg[-1] - tg[-2])
    # Where it would come to rest if it braked at the end of the horizon:
    # whatever a mode ends on must be short of that too, or a slow enough
    # speed is "free" of anything, it just hasn't got there yet.
    s_rest = np.linspace(sp[-1], sp[-1] + v_end * v_end / (2.0 * float(c["decel"])), 4)
    rest = np.c_[np.interp(s_rest, s, P[:, 0]), np.interp(s_rest, s, P[:, 1])]
    first, gap = (None, None), (math.inf, None)
    for k, m in enumerate(modes):
        D = np.hypot(rob[:, None, 0] - m["xy"][None, :, 0], rob[:, None, 1] - m["xy"][None, :, 1])
        g = float(np.min(np.diagonal(D)) - m["body"])
        if g < gap[0]:
            gap = (g, k)
        if m["stand"]:
            near = (np.diagonal(D) < m["R"]) & (np.diagonal(D) < D[0, 0] - 0.02)
            hit = np.flatnonzero(near)
        else:
            hit = np.flatnonzero(((D < m["R"][None, :]) & band).any(axis=1))
        when = float(tg[hit[0]]) if len(hit) else None
        if when is None:
            d_end = np.hypot(rest[:, 0] - m["xy"][-1, 0], rest[:, 1] - m["xy"][-1, 1])
            if (d_end < m["R"][-1]).any() and d_end.min() < D[0, -1] - 0.02:
                when = float(tg[-1])
        if when is not None and (first[0] is None or when < first[0]):
            first = (when, k)
    return first, gap


def plan(path, v0: float, movers: list[dict], cfg: dict | None = None,
         prev: str | None = None) -> Plan:
    """The speed cap for now. `movers`: [{"r": radius_m, "modes": [...]}],
    modes as nodes/mover_predict.py makes them, in the path's frame, t=0
    now. `path` starts where the robot is."""
    c = {**DEFAULTS, **(cfg or {})}
    vmax = float(c["v_max"])
    if not movers:
        return Plan(vmax, GO)
    P, s = stations(path, float(c["look_m"]), float(c["ds_m"]))
    if len(P) < 2:
        return Plan(vmax, GO)
    tg = np.arange(0.0, float(c["horizon_s"]) + 1e-9, float(c["dt_s"]))
    modes = on_grid(movers, c, tg)
    if not modes:
        return Plan(vmax, GO)
    pad = float(c["hyst_s"]) if prev in (YIELD, BRAKE) else 0.0

    go = profile(v0, vmax, None, c, tg)
    (t_hit, k), _ = check(go, P, s, modes, c, tg, pad)
    if t_hit is None:
        return Plan(vmax, GO)
    who, stand = modes[k]["who"], modes[k]["stand"]
    # A lower speed lets a mover go by; it does nothing about one that stands.
    for f in ([] if stand else c["caps"]):
        sp = profile(v0, vmax * float(f), None, c, tg)
        if check(sp, P, s, modes, c, tg, pad)[0][0] is None:
            return Plan(vmax * float(f), SLOW, who, stand, None, t_hit)
    # Stop short of where full speed met it and wait: the furthest stop
    # that is free, down to stopping as soon as it can.
    s_try = float(np.interp(t_hit, tg, go)) - float(c["standoff_m"])
    brake = None
    while True:
        s_stop = max(0.0, s_try)
        sp = profile(v0, vmax, s_stop, c, tg)
        if check(sp, P, s, modes, c, tg)[0][0] is None:
            return Plan((sp[1] - sp[0]) / (tg[1] - tg[0]), YIELD, who, stand, s_stop, t_hit)
        if s_stop == 0.0:
            brake = sp
            break
        s_try -= float(c["stop_step_m"])
    # Nothing is free. The gaps the two extremes really leave, margins and
    # lead aside: drive on out of its way if that is the larger.
    (_t, _k), (g_go, _) = check(go, P, s, modes, c, tg, lead=False)
    (_t, _k), (g_brake, _) = check(brake, P, s, modes, c, tg, lead=False)
    if g_go > g_brake + float(c["clear_gap_m"]) and not stand:
        return Plan(vmax, CLEAR, who, stand, None, t_hit)
    return Plan(0.0, BRAKE, who, stand, None, t_hit)
