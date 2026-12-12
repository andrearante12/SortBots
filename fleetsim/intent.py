"""Path intents: where each robot will be, and when, so the lower-priority
robot of a future conflict waits somewhere safe instead of meeting it.

Design (2026-11-17; docs/fleetsim.md "Path intents"):

  * A robot with a path announces the next `horizon_s` of it as a few
    timestamped points (`announce`), on every replan and at `hz`, to the
    robots within `radius_m`. Times are offsets from the send, so the
    receiver re-bases them on its own clock: no shared clock is assumed.
  * Every `check_hz` a robot predicts its own path at nominal speed and
    compares it, time step by time step, with each fresher-than-`ttl_s`
    intent of a peer that outranks it (`first_conflict`). Lower `prio`
    wins: (task class, -aging bucket, robot index), so a robot carrying an
    item outranks one fetching, which outranks one going home, and a robot
    that has spent long yielding climbs within its class.
  * On a conflict it looks back along its own prediction for the last point
    that keeps clear of the peer's whole announced path (`safe_hold`), and
    holds there when it gets there. It only yields when the conflict clears
    within `max_wait_s`: two robots CAN pass in a 2.4 m aisle, and waiting at
    the aisle mouth while a peer drives its whole length costs more than the
    local layer's swerve. No safe point, or too long a wait: the local layer
    (stop, replan around) handles it, as before intents.
  * A holding robot announces nothing moving (one point), so nobody yields to
    a robot that is standing still; standing robots are the local layer's job.

The prediction ignores acceleration and turning in place, which is what
`speed_factor` and the separation margin absorb; it is refreshed at `hz`, so
the error stays bounded by about a second of driving.
"""
from __future__ import annotations

import math

import numpy as np


def along(pts: list, v: float, horizon_s: float, ds: float) -> tuple[np.ndarray, np.ndarray]:
    """Positions every ds seconds along a polyline driven at speed v, for
    horizon_s. -> (offsets s, xy (n, 2)). Past the end it stays at the end."""
    n = int(horizon_s / ds) + 1
    taus = np.arange(n) * ds
    p = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(p) < 2 or v <= 0:
        return taus, np.repeat(p[:1], n, axis=0)
    seg = np.hypot(*np.diff(p, axis=0).T)
    cum = np.r_[0.0, np.cumsum(seg)]
    s = np.minimum(taus * v, cum[-1])
    return taus, np.c_[np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])]


def announce(pts: list, v: float, horizon_s: float, max_pts: int = 12,
             max_dev: float | None = None) -> list:
    """The intent's points: [dx..] as [[x, y, dt], ...] at the path's own
    vertices (where it turns), cut at horizon_s, thinned to max_pts: evenly,
    or with max_dev by what dropping a point moves (`thin`)."""
    p = [tuple(map(float, q)) for q in pts]
    if len(p) < 2 or v <= 0:
        return [[round(p[0][0], 2), round(p[0][1], 2), 0.0]] if p else []
    out, t = [[p[0][0], p[0][1], 0.0]], 0.0
    for a, b in zip(p[:-1], p[1:]):
        d = math.dist(a, b)
        if t + d / v >= horizon_s:
            f = (horizon_s - t) * v / max(d, 1e-9)
            out.append([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), horizon_s])
            break
        t += d / v
        out.append([b[0], b[1], t])
    if len(out) > max_pts and max_dev is not None:
        return thin(out, max_pts, max_dev)
    if len(out) > max_pts:  # keep the ends, thin the middle evenly
        keep = np.unique(np.round(np.linspace(0, len(out) - 1, max_pts)).astype(int))
        out = [out[i] for i in keep]
    return [[round(x, 2), round(y, 2), round(dt, 2)] for x, y, dt in out]


def peer_at(pts_abs: np.ndarray, times: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A peer's announced position at absolute times. -> (xy, valid): valid
    only within its announcement (before the first point it was AT the first
    point; after the last one we know nothing)."""
    t = pts_abs[:, 2]
    xy = np.c_[np.interp(times, t, pts_abs[:, 0]), np.interp(times, t, pts_abs[:, 1])]
    return xy, times <= t[-1]


def first_conflict(own_xy: np.ndarray, times: np.ndarray, pts_abs: np.ndarray,
                   sep_m: float) -> int | None:
    """Index of the first time step at which we would be within sep_m of the
    peer, or None."""
    if len(pts_abs) < 2:
        return None  # standing still: the local layer's
    pxy, ok = peer_at(pts_abs, times)
    close = ok & (np.hypot(*(own_xy - pxy).T) < sep_m)
    hit = np.flatnonzero(close)
    return int(hit[0]) if len(hit) else None


def clears_at(own_xy: np.ndarray, times: np.ndarray, pts_abs: np.ndarray, sep_m: float,
              c: int) -> float:
    """When the peer is last within sep_m of the spot we would conflict at,
    as an offset from times[0]. Minus when we reach the hold spot, that is
    the wait a yield costs."""
    spot = own_xy[c]
    dense = np.arange(times[0], pts_abs[-1, 2] + 1e-9, max(times[1] - times[0], 0.05)) \
        if len(times) > 1 else times
    pxy, _ = peer_at(pts_abs, dense)
    near = np.flatnonzero(np.hypot(*(pxy - spot).T) < sep_m)
    return float(dense[near[-1]] - times[0]) if len(near) else 0.0


def safe_hold(own_xy: np.ndarray, c: int, pts_abs: np.ndarray, now: float, clear_m: float,
              ds: float = 0.25) -> int | None:
    """The last index before c whose point keeps clear_m from everywhere the
    peer has announced it will be from now on. None if even where we stand
    is in its way."""
    dense = np.arange(now, pts_abs[-1, 2] + 1e-9, ds)
    if not len(dense):
        return c - 1 if c > 0 else None
    pxy, _ = peer_at(pts_abs, dense)
    for i in range(c - 1, -1, -1):
        if np.min(np.hypot(*(pxy - own_xy[i]).T)) >= clear_m:
            return i
    return None


def outranks(a: tuple, b: tuple) -> bool:
    """Priority keys compare lexicographically; lower is higher priority."""
    return tuple(a) < tuple(b)


# ---- space-time planning (fleetsim/spacetime.py) ------------------------------

def timed(pts: list, v: float, horizon_s: float, waits: dict | None = None, *,
          yaw0: float | None = None, v0: float = 0.0, yaw_rate: float | None = None,
          accel: float | None = None, leaves: list | None = None) -> list:
    """[[x, y, dt], ...] along a polyline driven at v, dt from now, cut at
    horizon_s. `waits` {vertex index: leave no earlier than this dt}: a
    planned wait, two points at the same place. With yaw_rate and accel the
    follower's own stops are in it too: at a vertex it turns more than 30
    degrees at, it stops, turns in place down to 30 degrees, and starts
    again (robot.py `_follow`); it also starts again after a wait, and from
    v0 at the start. A stop of more than a second gets its own pair of
    points, as a wait does; a shorter one only delays the next point.
    `leaves`, if given, gets the dt each vertex is left at, in order, up to
    the one driven out of when the horizon comes."""
    p = [(float(q[0]), float(q[1])) for q in pts]
    if not p:
        return []
    out = [[p[0][0], p[0][1], 0.0]]
    if len(p) < 2 or v <= 0:
        return out
    waits = waits or {}
    lim = math.radians(30.0)
    restart = v / (2.0 * accel) if accel else 0.0
    t, head = 0.0, yaw0

    def stop_at(i: int, until: float) -> float:
        if until - out[-1][2] > 1.0 and out[-1][2] < horizon_s:
            out.append([p[i][0], p[i][1], min(until, horizon_s)])
        return until

    for i in range(len(p) - 1):
        a, b = p[i], p[i + 1]
        stall = 0.0
        if i in waits and waits[i] > t:
            t = stop_at(i, waits[i])
            stall += restart
        d = math.dist(a, b)
        if d < 1e-9:
            if leaves is not None:
                leaves.append(t)
            continue
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        if yaw_rate and head is not None:
            turn = abs((h - head + math.pi) % (2 * math.pi) - math.pi)
            if turn > lim:
                stall += (turn - lim) / yaw_rate + (0.0 if stall else restart)
        if i == 0 and accel and not stall:
            stall += (v - min(v0, v)) ** 2 / (2.0 * accel * v)
        if stall:
            t = stop_at(i, t + stall)
        head = h
        if leaves is not None:
            leaves.append(t)
        if t >= horizon_s:
            break
        if t + d / v >= horizon_s:
            f = (horizon_s - t) * v / d
            out.append([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), horizon_s])
            break
        t += d / v
        out.append([b[0], b[1], t])
    return out


def _sed(a, q, b) -> float:
    """How far q is from where the straight run a -> b puts the robot at
    q's time: the error of dropping q, in space and time at once (the
    synchronized Euclidean distance of trajectory compression)."""
    span = b[2] - a[2]
    f = (q[2] - a[2]) / span if span > 1e-9 else 0.0
    return math.hypot(a[0] + f * (b[0] - a[0]) - q[0], a[1] + f * (b[1] - a[1]) - q[1])


def thin(pts: list, max_pts: int, max_dev: float) -> list:
    """At most max_pts of [[x, y, dt], ...], dropping first the point whose
    loss moves the trajectory least (`_sed`), the ends kept. While no point
    can go without moving it more than max_dev, the far end is cut instead:
    an intent shorter but true, not long and through a rack. Rounded as
    `announce` rounds."""
    out = [list(q) for q in pts]
    while len(out) > max(2, max_pts):
        best, bi = math.inf, None
        for i in range(1, len(out) - 1):
            e = _sed(out[i - 1], out[i], out[i + 1])
            if e < best:
                best, bi = e, i
        if best > max_dev:
            out = out[:max(2, max_pts)]
            break
        del out[bi]
    return [[round(x, 2), round(y, 2), round(dt, 2)] for x, y, dt in out]


def along_timed(pts: list, horizon_s: float, ds: float) -> tuple[np.ndarray, np.ndarray]:
    """`along` for a timed polyline [[x, y, dt], ...]: positions every ds
    seconds for horizon_s. Past its last point it stays there."""
    n = int(horizon_s / ds) + 1
    taus = np.arange(n) * ds
    p = np.asarray(pts, dtype=float).reshape(-1, 3)
    if len(p) < 2:
        return taus, np.repeat(p[:1, :2], n, axis=0)
    return taus, np.c_[np.interp(taus, p[:, 2], p[:, 0]), np.interp(taus, p[:, 2], p[:, 1])]
