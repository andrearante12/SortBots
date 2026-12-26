"""Where a tracked mover may go: a few timed hypotheses, not one straight line.

nodes/obstacle_detector.py's Kalman track gives a position, a velocity and a
position covariance. Its own `pred` extrapolates that 0.5-1.5 s at constant
velocity, which is right for a second and wrong after: a walker stops at the
shelf they were walking to, turns into the aisle they were heading for, and
never walks through a rack. This module, with no ROS and no model
(tests/mover_predict_test.py pins it), turns one track state into MODES:

    cv     keeps its velocity; where the map says a wall is, it stops there
           (a prediction that goes through a rack reserves floor the mover
           can't reach and none of the floor it will);
    stop   brakes to rest at stop_decel_mps2: the walk_stop_walk world, a
           picker reaching their shelf, a forklift at a pallet;
    turn   at the first opening on each side (the wall beside it gives way
           for junction_open_m: an aisle mouth, a cross-aisle), or where cv
           met a wall with a side free, it turns 90 degrees and keeps its
           speed.

Each mode is {"kind", "w", "t" (K,), "xy" (K, 2), "sigma" (K,)}: sample
times from 0 to horizon_s, positions in the frame the state came in, and a
1-sigma radius that grows with the look-ahead (the track's own position
sigma, plus vel_sigma_mps of heading/speed error per second), capped at
sigma_max_m so a long horizon doesn't reserve the whole floor.

The weights are PRIORS, set by hand, not learned and not updated from how
the mover has behaved: sim movers follow scripted paths, so anything fitted
to them would learn the script (2026-12-25). simtest's `prediction` metric
(v2: min_ade/min_fde over the modes, miss rate, sigma coverage) is how a
change to them, or a learned replacement, is judged. What plans against the
modes (nodes/speed_plan.py) takes every mode above its own weight floor as
an obstacle, so a wrong weight costs speed, not safety.

`blocked(x, y) -> bool` is the caller's map: fleetsim passes the robot's own
costmap, the live detector the obstacle points of the frame the track came
from, less the movers' own (nodes/obstacle_detector.py static_cells). Without
it there are no walls and no openings: cv and stop only.
"""
from __future__ import annotations

import math

import numpy as np

# Every key is documented in configs/speed_planner.yaml (`predict:`), which may
# override any.
DEFAULTS = {
    "horizon_s": 4.0,
    "step_s": 0.25,
    "min_speed_mps": 0.15,
    "stop_decel_mps2": 1.0,
    "w_cv": 0.6,
    "w_stop": 0.2,
    "w_turn": 0.1,
    "wall_cv_factor": 0.5,
    "pos_sigma_m": 0.1,
    "vel_sigma_mps": 0.15,
    "sigma_max_m": 0.6,
    "junction_open_m": 2.0,
    "junction_probe_m": 0.2,
    "junction_from_m": 0.4,
    "wall_probe_m": 0.1,
}


def load_cfg(section: str, path=None) -> dict:
    """One section (`predict` | `plan` | `node`) of configs/speed_planner.yaml,
    {} if the file or the section isn't there: every reader has defaults."""
    from pathlib import Path

    import yaml
    path = Path(path) if path else Path(__file__).resolve().parent.parent / "configs" / "speed_planner.yaml"
    try:
        with open(path) as f:
            return dict((yaml.safe_load(f) or {}).get(section) or {})
    except OSError:
        return {}


def times(cfg: dict | None = None) -> np.ndarray:
    c = {**DEFAULTS, **(cfg or {})}
    n = max(1, int(round(float(c["horizon_s"]) / float(c["step_s"]))))
    return np.arange(n + 1) * float(c["step_s"])


def sigma_at(t: np.ndarray, cov, cfg: dict | None = None) -> np.ndarray:
    """1-sigma radius at each look-ahead: the track's position sigma (the
    mean of its two variances; cov is [pxx, pxy, pyy] or None) and
    vel_sigma_mps per second, in quadrature, capped."""
    c = {**DEFAULTS, **(cfg or {})}
    sp = float(c["pos_sigma_m"])
    if cov is not None:
        sp = math.sqrt(max(0.0, (float(cov[0]) + float(cov[-1])) / 2.0))
    s = np.sqrt(sp * sp + (float(c["vel_sigma_mps"]) * np.asarray(t, dtype=float)) ** 2)
    return np.minimum(s, float(c["sigma_max_m"]))


def standing(pos, cov=None, cfg: dict | None = None) -> list[dict]:
    """Something that isn't moving: one mode, where it is, for the horizon."""
    t = times(cfg)
    xy = np.repeat(np.array([[float(pos[0]), float(pos[1])]]), len(t), axis=0)
    return [{"kind": "stand", "w": 1.0, "t": t, "xy": xy, "sigma": sigma_at(t * 0.0, cov, cfg)}]


def _walk(p0, heading, speed, t, blocked, start: int = 0, xy: np.ndarray | None = None,
          probe_m: float = 0.1):
    """Positions at `t` driving `heading` at `speed` from p0 at t[start];
    stops for good at the last free sample before a blocked one. Returns
    (xy, index of the first sample it was stopped at, or None)."""
    out = np.zeros((len(t), 2)) if xy is None else xy.copy()
    out[start] = p0
    hx, hy = math.cos(heading), math.sin(heading)
    wall = None
    for k in range(start + 1, len(t)):
        if wall is not None:
            out[k] = out[k - 1]
            continue
        d = speed * (t[k] - t[k - 1])
        nx, ny = out[k - 1, 0] + d * hx, out[k - 1, 1] + d * hy
        # Every probe_m of the step, not its end alone: a forklift covers
        # 0.5 m a step, and a wall seen face-on by the depth camera is one
        # 0.1 m cell thick.
        n = max(1, int(math.ceil(d / probe_m))) if blocked is not None else 0
        if any(blocked(out[k - 1, 0] + d * hx * i / n, out[k - 1, 1] + d * hy * i / n)
               for i in range(1, n + 1)):
            wall = k
            out[k] = out[k - 1]
        else:
            out[k] = (nx, ny)
    return out, wall


def _side_open(p, side_heading, blocked, c) -> bool:
    """Free floor from junction_from_m to junction_open_m to one side."""
    d = float(c["junction_from_m"])
    sx, sy = math.cos(side_heading), math.sin(side_heading)
    while d <= float(c["junction_open_m"]) + 1e-9:
        if blocked(p[0] + d * sx, p[1] + d * sy):
            return False
        d += float(c["junction_probe_m"])
    return True


def predict(pos, vel, *, cov=None, blocked=None, cfg: dict | None = None) -> list[dict]:
    """The modes of a track at `pos` with velocity `vel` (see the module
    docstring). Weights sum to 1; modes come cv first."""
    c = {**DEFAULTS, **(cfg or {})}
    x, y, vx, vy = float(pos[0]), float(pos[1]), float(vel[0]), float(vel[1])
    speed = math.hypot(vx, vy)
    if speed < float(c["min_speed_mps"]):
        return standing(pos, cov, c)
    # A mover standing in a cell the map calls blocked (its own replan-around
    # disc, an inflated wall it walks beside) would be "at a wall" from the
    # first step: the map then says nothing about this mover.
    if blocked is not None and blocked(x, y):
        blocked = None
    t = times(c)
    sig = sigma_at(t, cov, c)
    head = math.atan2(vy, vx)
    probe = float(c["wall_probe_m"])
    cv, wall = _walk((x, y), head, speed, t, blocked, probe_m=probe)
    modes = [{"kind": "cv", "w": float(c["w_cv"]) * (float(c["wall_cv_factor"]) if wall else 1.0),
              "t": t, "xy": cv, "sigma": sig}]

    # stop: v(t) = speed - decel * t until rest; distance along the heading.
    dec = max(1e-6, float(c["stop_decel_mps2"]))
    ts = np.minimum(t, speed / dec)
    dist = speed * ts - 0.5 * dec * ts * ts
    if wall is not None:
        dist = np.minimum(dist, math.hypot(*(cv[wall] - cv[0])))
    stop = np.c_[x + dist * math.cos(head), y + dist * math.sin(head)]
    modes.append({"kind": "stop", "w": float(c["w_stop"]), "t": t, "xy": stop, "sigma": sig})

    if blocked is not None:
        last = len(t) - 1 if wall is None else wall - 1
        for name, side in (("turn_left", head + math.pi / 2), ("turn_right", head - math.pi / 2)):
            # The first sample where this side opens after having been
            # closed (an aisle mouth), or the wall itself if the side is
            # free there. Open floor all along has no junction to turn at.
            was = _side_open(cv[0], side, blocked, c)
            at = None
            for k in range(1, last + 1):
                now_open = _side_open(cv[k], side, blocked, c)
                if now_open and not was:
                    at = k
                    break
                was = now_open
            if at is None and wall is not None and _side_open(cv[last], side, blocked, c):
                at = last
            if at is None or at >= len(t) - 1:
                continue
            xy, _ = _walk(cv[at], side, speed, t, blocked, start=at, xy=cv, probe_m=probe)
            modes.append({"kind": name, "w": float(c["w_turn"]), "t": t, "xy": xy, "sigma": sig})
    total = sum(m["w"] for m in modes)
    for m in modes:
        m["w"] = m["w"] / total
    return modes


def to_json(modes: list[dict], every: int = 2) -> list[dict]:
    """For /<id>/obstacle_tracks: every `every`-th sample after t=0 as
    [t, x, y, sigma], which is what simtest's probe transforms and the
    `prediction` metric scores."""
    out = []
    for m in modes:
        idx = range(every, len(m["t"]), every)
        out.append({"kind": m["kind"], "w": round(float(m["w"]), 3),
                    "pts": [[round(float(m["t"][k]), 2), round(float(m["xy"][k, 0]), 3),
                             round(float(m["xy"][k, 1]), 3), round(float(m["sigma"][k]), 3)]
                            for k in idx]})
    return out


def from_json(modes: list[dict], pos) -> list[dict]:
    """The inverse, for a node that plans against published modes: t=0 at
    `pos` is put back, so interpolation covers the whole horizon."""
    out = []
    for m in modes or []:
        p = np.asarray(m.get("pts") or [], dtype=float).reshape(-1, 4)
        t = np.r_[0.0, p[:, 0]]
        xy = np.r_[[[float(pos[0]), float(pos[1])]], p[:, 1:3]]
        sig = np.r_[p[0, 3] if len(p) else 0.0, p[:, 3]]
        out.append({"kind": m.get("kind", "cv"), "w": float(m.get("w", 1.0)),
                    "t": t, "xy": xy, "sigma": sig})
    return out
