"""fleetsim/spacetime.py and the intent helpers it plans with (intent.timed,
thin, along_timed), and the intent map check: offline, no full run."""
from __future__ import annotations

import heapq
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from fleetsim import config, sim  # noqa: E402
from fleetsim import grid as G  # noqa: E402
from fleetsim import intent as I  # noqa: E402
from fleetsim import spacetime as ST  # noqa: E402
from fleetsim.planner import FREE, OCC, Costmap  # noqa: E402
from fleetsim.config import ScenarioError  # noqa: E402

NAV = {"inflation_m": 0.65, "cost_scaling": 2.5, "cost_weight": 3.0, "unknown_cost": 0.0}
V = 0.5


def room(w_m, h_m, cell=0.2):
    g = G.Grid(int(round(w_m / cell)), int(round(h_m / cell)), cell, 0.0, 0.0)
    occ = np.zeros((g.height, g.width), dtype=bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return g, occ


def costmap(g, occ):
    return Costmap(g, np.where(occ, OCC, FREE).astype(np.int8), NAV, 0.25)


def shape(g, **kw):
    a = {"sep_m": 0.9, "pad_s": 0.5, "pad_per_s": 0.0, "stand_s": 5.0, "end_s": 2.0}
    a.update(kw)
    return ST.Shape(g, **a)


def peer(pts):
    return np.array(pts, dtype=float)


def plan(cm, start, goal, res, *, t0=0.0, window_s=30.0, max_expansions=200_000):
    si, gi, prefix = cm.ends(start, goal, 0.5)
    assert not prefix
    h = ST.CostToGo(cm, gi, si, 200_000)
    return ST.search(cm, si, gi, res, h, t0=t0, v=V, window_s=window_s, wait_s=0.5,
                     max_expansions=max_expansions)


def assert_clear(res, states):
    """Every move and wait of a plan keeps off every reservation."""
    for (j0, t0), (j1, t1) in zip(states[:-1], states[1:]):
        assert res.busy(j1, t0, t1) is None, (j1, t0, t1)


# ---- reservations -------------------------------------------------------------

def test_a_crossing_peer_holds_the_cells_near_it_only_while_it_is_near():
    g, _ = room(10, 6)
    # down x = 5 at 0.5 m/s: at (5, 3) at t = 5
    res = ST.Reservations(g, [(7, shape(g).part(peer([[5, 5.5, 0.0], [5, 0.5, 10.0]])), 0.0)])
    c = g.index(5.0, 3.0)
    assert res.busy(c, 4.9, 5.1) == 7
    # The cell's centre (5.1, 3.1) is within 0.9 m of it from t = 3.2 to 6.4
    # (sampled every 0.2 s), padded 0.5 s each side.
    assert res.busy(c, 0.0, 2.6) is None and res.busy(c, 7.0, 9.0) is None
    assert res.busy(c, 2.6, 2.8) == 7 and res.busy(c, 6.7, 6.8) == 7
    assert res.busy(g.index(6.2, 3.0), 4.9, 5.1) is None  # 1.2 m off its line


def test_lead_and_trail_widen_the_interval_for_the_local_layer():
    g, _ = room(10, 6)
    res = ST.Reservations(g, [(7, shape(g, lead_s=1.0, trail_s=2.0).part(
        peer([[5, 5.5, 0.0], [5, 0.5, 10.0]])), 0.0)])
    c = g.index(5.0, 3.0)
    # 3.2 - 0.5 - 1.0 to 6.4 + 0.5 + 2.0
    assert res.busy(c, 1.8, 1.9) == 7 and res.busy(c, 1.5, 1.6) is None
    assert res.busy(c, 8.7, 8.8) == 7 and res.busy(c, 9.0, 9.1) is None


def test_a_standing_peer_holds_its_place_for_stand_s_and_an_ended_path_its_end():
    g, _ = room(10, 6)
    stand = ST.Reservations(g, [(1, shape(g).part(peer([[3, 3, 10.0]])), 0.0)])
    c = g.index(3.0, 3.0)
    assert stand.busy(c, 14.0, 15.0) == 1 and stand.busy(c, 16.0, 17.0) is None
    ended = ST.Reservations(g, [(1, shape(g).part(peer([[1, 3, 0.0], [3, 3, 4.0]]), ended=True), 0.0)])
    assert ended.busy(c, 5.5, 6.0) == 1 and ended.busy(c, 7.0, 7.5) is None


def test_first_busy_finds_the_first_sample_that_meets_one():
    g, _ = room(10, 6)
    # at (5, 3) at t = 8, as we are
    res = ST.Reservations(g, [(7, shape(g).part(peer([[5, 5.5, 3.0], [5, 0.5, 13.0]])), 0.0)])
    taus, xy = I.along([(1, 3), (9, 3)], V, 16.0, 0.25)
    hit = res.first_busy(xy, taus)
    assert hit is not None and hit[1] == 7
    # first within 0.9 m of a peer that is (nearly) there then, 0.5 s padding
    assert 6.0 < taus[hit[0]] < 8.0
    later = res.first_busy(xy, taus + 20.0)  # the same path 20 s later: long gone
    assert later is None


# ---- the heuristic --------------------------------------------------------------

def test_cost_to_go_is_the_static_planners_cost():
    g, occ = room(14, 8)
    occ[: int(5.0 / 0.2), int(7.0 / 0.2)] = True  # a wall with a gap at the top
    cm = costmap(g, occ)
    goal, w = g.index(12.0, 2.0), g.width
    h = ST.CostToGo(cm, goal, g.index(2.0, 2.0), 200_000)
    for start in ((2.0, 2.0), (3.0, 6.5), (11.0, 7.0)):
        path = cm.plan(start, (12.0, 2.0))
        cells = [g.index(*p) for p in path]
        cost = sum((1414 if (a % w != b % w and a // w != b // w) else 1000) * cm.wint[b]
                   for a, b in zip(cells[:-1], cells[1:]))
        assert h(cells[0]) == cost


# ---- the search -----------------------------------------------------------------

def test_no_peer_the_search_is_the_static_path():
    g, occ = room(10, 6)
    cm = costmap(g, occ)
    states = plan(cm, (1.5, 3.0), (8.5, 3.0), ST.Reservations(g, []))
    cells, leave, waits = ST.schedule(states)
    assert not waits
    assert [g.centre_of(c) for c in cells] == cm.plan((1.5, 3.0), (8.5, 3.0))


def test_a_peer_crossing_in_front_is_planned_around():
    g, occ = room(10, 6)
    cm = costmap(g, occ)
    # It crosses x = 5 just when we would: at (5, 3) at t = 7.
    p = peer([[5, 5.5, 2.0], [5, 0.5, 12.0]])
    res = ST.Reservations(g, [(4, shape(g).part(p), 0.0)])
    taus, xy = I.along(cm.plan((1.5, 3.0), (8.5, 3.0)), V, 30.0, 0.25)
    assert res.first_busy(xy, taus) is not None  # the static path meets it
    states = plan(cm, (1.5, 3.0), (8.5, 3.0), res)
    assert states is not None and states[-1][0] == g.index(8.5, 3.0)
    assert_clear(res, states)


def test_head_on_in_a_single_lane_corridor_it_waits_out_of_the_way():
    # Two rooms joined by a 4 m corridor 1.0 m wide: only one robot fits.
    g, occ = room(14, 6)
    x0, x1 = int(5.0 / 0.2), int(9.0 / 0.2)
    occ[: int(2.6 / 0.2), x0:x1] = True
    occ[int(3.6 / 0.2):, x0:x1] = True
    cm = costmap(g, occ)
    a, b = (2.0, 3.1), (12.0, 3.1)
    p = peer([[12.0, 3.1, 0.0], [2.0, 3.1, 20.0]])  # coming the other way, from t = 0
    res = ST.Reservations(g, [(2, shape(g).part(p), 0.0)])
    states = plan(cm, a, b, res, window_s=40.0)
    assert states is not None and states[-1][0] == g.index(*b)
    assert_clear(res, states)
    cells, leave, waits = ST.schedule(states)
    assert waits  # no way round: it waits
    inside = [i for i, c in enumerate(cells) if x0 <= c % g.width < x1]
    # ...and enters the corridor only once the peer is out of it
    assert leave[inside[0] - 1] > 13.0


def test_out_of_budget_the_search_gives_up():
    g, occ = room(14, 6)
    x0, x1 = int(5.0 / 0.2), int(9.0 / 0.2)
    occ[: int(2.6 / 0.2), x0:x1] = True
    occ[int(3.6 / 0.2):, x0:x1] = True
    cm = costmap(g, occ)
    p = peer([[12.0, 3.1, 0.0], [2.0, 3.1, 20.0]])
    res = ST.Reservations(g, [(2, shape(g).part(p), 0.0)])
    assert plan(cm, (2.0, 3.1), (12.0, 3.1), res, window_s=40.0, max_expansions=50) is None


def test_schedule_turns_repeated_cells_into_waits():
    cells, leave, waits = ST.schedule([(1, 0.0), (2, 0.5), (2, 1.0), (2, 1.5), (3, 2.0)])
    assert cells == [1, 2, 3] and leave == [0.0, 1.5, 2.0] and waits == {1: 1.5}


# ---- timed intents ------------------------------------------------------------

def test_timed_puts_a_planned_wait_in_as_two_points():
    pts = I.timed([(0, 0), (4, 0), (4, 4)], V, 30.0, {1: 12.0})
    assert pts == [[0.0, 0.0, 0.0], [4.0, 0.0, 8.0], [4.0, 0.0, 12.0], [4.0, 4.0, 20.0]]


def test_timed_counts_the_followers_stops_at_a_corner():
    v, a, yr = V, 0.5, 1.0
    pts = I.timed([(0, 0), (4, 0), (4, 4)], v, 30.0, None, yaw0=0.0, v0=v, yaw_rate=yr, accel=a)
    stall = (math.pi / 2 - math.radians(30)) / yr + v / (2 * a)  # turn in place, then start
    assert pts[1] == [4.0, 0.0, 8.0]
    assert pts[2][:2] == [4.0, 0.0] and pts[2][2] == pytest.approx(8.0 + stall)
    assert pts[-1][2] == pytest.approx(16.0 + stall)
    # from rest it also starts: v / 2a later everywhere
    rest = I.timed([(0, 0), (4, 0)], v, 30.0, None, yaw0=0.0, v0=0.0, yaw_rate=yr, accel=a)
    assert rest[-1][2] == pytest.approx(8.0 + v / (2 * a))


def test_timed_cuts_at_the_horizon_even_inside_a_wait():
    pts = I.timed([(0, 0), (4, 0), (4, 4)], V, 10.0, {1: 12.0})
    assert pts[-1] == [4.0, 0.0, 10.0]


def test_thin_drops_what_moves_it_least_and_cuts_rather_than_bend_far():
    # Collinear points go first, at no cost.
    line = [[float(i), 0.0, 2.0 * i] for i in range(10)]
    assert I.thin(line, 2, 0.15) == [[0.0, 0.0, 0.0], [9.0, 0.0, 18.0]]
    # A zig-zag can't lose a corner without moving it a metre: cut instead.
    zig = [[float(i), float(i % 2), 2.0 * i] for i in range(10)]
    out = I.thin(zig, 4, 0.15)
    assert out == [[float(i), float(i % 2), 2.0 * i] for i in range(4)]


def test_thinned_shape_stays_within_max_dev_of_the_full_one():
    rng = np.random.default_rng(3)
    pts = [[0.0, 0.0]]
    for _ in range(20):
        pts.append([pts[-1][0] + rng.uniform(0.3, 1.0), pts[-1][1] + rng.uniform(-0.05, 0.05)])
    full = I.timed(pts, V, 60.0)
    thin = I.thin(full, 6, 0.15)
    t_end = thin[-1][2]
    taus, a = I.along_timed(full, t_end, 0.1)
    _, b = I.along_timed(thin, t_end, 0.1)
    assert np.max(np.hypot(*(a - b).T)) < 0.15 + 0.02  # + rounding to the cm


# ---- config -----------------------------------------------------------------------

SMALL = {"width_m": 30.0, "height_m": 22.0, "docks": 4, "cross_every_m": 12.0}


def scenario(**cfg):
    raw = {"name": "t", "seed": 1, "duration_s": 60, "robots": 2,
           "config": sim.deep_merge({"world": {"synthetic": SMALL},
                                     "map_share": {"prior": "truth"},
                                     "network": {"model": "ideal"}}, cfg),
           "tasks": []}
    return config.resolve(raw)


@pytest.mark.parametrize("bad", [{"plan": "reserve"}, {"spacetime": {"window_s": 0}},
                                 {"spacetime": {"lead_s": -1}}, {"map_check": {"enabled": 1}}])
def test_bad_spacetime_config_is_refused(bad):
    with pytest.raises(ScenarioError):
        scenario(intent={"enabled": True, **bad})


# ---- the intent map check ------------------------------------------------------------

def _deliver_fixes(s):
    """Run the mapfix deliveries in flight (nothing else), in time order."""
    while True:
        due = [e for e in s._heap if e[2] == s._deliver_mapfix]
        if not due:
            return
        s._heap = [e for e in s._heap if e[2] != s._deliver_mapfix]
        heapq.heapify(s._heap)
        for et, _seq, fn, a in sorted(due, key=lambda e: (e[0], e[1])):
            s.now = max(s.now, et)
            fn(*a)


def _blob(g, x, y, r=0.5):
    c = g.cell(x, y)
    return np.array([(c[1] + dy) * g.width + c[0] + dx for dx, dy, _ in g.disc_offsets(r)])


def test_a_path_through_what_i_know_is_there_sends_the_peer_my_cells():
    s = sim.Sim(scenario(intent={"enabled": True, "map_check": {"enabled": True}}))
    a, b = s.robots
    g = s.grid
    s.now = 30.0
    x, y = a.x + 3.0, a.y + 1.0
    blob = _blob(g, x, y)
    a.belief.merge(blob, np.full(len(blob), OCC, np.int8), np.full(len(blob), 20.0, np.float32))
    msg = {"k": b.k, "prio": [2, 0, b.k], "pts": [[x - 2, y, 0.0], [x + 2, y, 8.0]], "built": s.now}
    a.on_intent(msg, s.now)
    a.on_intent(msg, s.now + 0.5)  # within backoff_s: no second fix
    assert a.counters["fix_sent"] == 1 and a.counters["fix_cells"] >= len(blob)
    _deliver_fixes(s)
    assert b.counters["fix_changed"] >= len(blob)
    assert (b.belief.s[blob] == OCC).all()
    assert b.counters["fix_replies"] == 0  # it knew nothing newer


def test_the_peer_answers_with_what_it_knows_newer():
    s = sim.Sim(scenario(intent={"enabled": True, "map_check": {"enabled": True}}))
    a, b = s.robots
    g = s.grid
    s.now = 30.0
    x, y = a.x + 3.0, a.y + 1.0
    blob = _blob(g, x, y)
    n = len(blob)
    # a still has the pallet (seen at t = 5); b saw it gone at t = 20
    a.belief.merge(blob, np.full(n, OCC, np.int8), np.full(n, 5.0, np.float32))
    b.belief.merge(blob, np.full(n, FREE, np.int8), np.full(n, 20.0, np.float32))
    a.on_intent({"k": b.k, "prio": [2, 0, b.k], "pts": [[x - 2, y, 0.0], [x + 2, y, 8.0]],
                 "built": s.now}, s.now)
    _deliver_fixes(s)
    assert b.counters["fix_changed"] == 0 and b.counters["fix_replies"] == 1
    assert (a.belief.s[blob] == FREE).all() and a.counters["fix_changed"] >= n


def test_maps_that_agree_send_nothing():
    s = sim.Sim(scenario(intent={"enabled": True, "map_check": {"enabled": True}}))
    a, b = s.robots
    s.now = 30.0
    a.on_intent({"k": b.k, "prio": [2, 0, b.k],
                 "pts": [[a.x + 1, a.y + 1, 0.0], [a.x + 5, a.y + 1, 8.0]], "built": s.now}, s.now)
    assert a.counters["fix_sent"] == 0


# ---- a robot's whole plan -------------------------------------------------------------

def test_a_robots_plan_keeps_off_a_crossing_peer_as_it_will_drive_it():
    """Static path, check, search, time-aware smoothing, check again: the
    path the robot will drive, with its waits, meets no reservation."""
    s = sim.Sim(scenario(intent={"enabled": True, "plan": "spacetime"}))
    r, o = s.robots
    s.now = 10.0
    r.goal, r.purpose = (r.x + 12.0, r.y), "task"
    raw = r.cost.plan((r.x, r.y), r.goal)
    assert raw is not None
    # When would it pass 3.5 m along (inside the checked span), as it drives?
    full = I.timed([(r.x, r.y)] + r._smooth(raw)[1:], r._st_speed(), 60.0)
    taus, xy = I.along_timed(full, 60.0, 0.1)
    k = int(np.argmin(np.abs(xy[:, 0] - (r.x + 3.5))))
    cx, cy, tc = xy[k, 0], xy[k, 1], float(taus[k])
    # A peer that outranks it crosses there then, at its speed.
    vo = r._st_speed()
    pts = [[cx, cy + 4.0, tc - 4.0 / vo], [cx, cy - 4.0, tc + 4.0 / vo]]
    r.on_intent({"k": o.k, "prio": [0, 0, o.k], "pts": pts, "built": s.now}, s.now)
    res, _key = r._reservations(s.now)
    assert r._meets(res, [(r.x, r.y)] + r._smooth(raw)[1:], {}, s.now) is not None
    _raw, path, waits = r._plan_path(s.now)
    assert r.counters["st_plans"] == 1
    assert r._meets(res, path, waits, s.now) is None
    assert path[-1] == pytest.approx(r.cost.plan((r.x, r.y), r.goal)[-1])
