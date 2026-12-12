"""fleetsim/zones.py: idle spots, the zones every robot works out alike,
and the zone rules on the auction's bids. Small floor, no full run."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from fleetsim import config, sim  # noqa: E402
from fleetsim import zones as Z  # noqa: E402
from fleetsim.config import ScenarioError  # noqa: E402
from fleetsim.network import LinkModel  # noqa: E402

SMALL = {"width_m": 30.0, "height_m": 22.0, "docks": 4, "cross_every_m": 12.0}


def scenario(robots=4, **zones):
    raw = {"name": "t", "seed": 1, "duration_s": 60, "robots": robots,
           "config": {"world": {"synthetic": SMALL}, "map_share": {"prior": "truth"},
                      "network": {"model": "ideal"}, "zones": {"mode": "idle", **zones}},
           "task_arrival": {"rate_hz": 0.01, "pickups": "shelf_*", "dropoffs": "dock_*"}}
    return config.resolve(raw)


@pytest.fixture(scope="module")
def s():
    return sim.Sim(scenario())


def test_off_builds_nothing():
    assert sim.Sim(scenario(mode="off")).zones is None


def test_spots_are_apart_free_and_a_radio_chain_to_the_gateway(s):
    z = s.zones
    assert len(z.order) == s.n
    xy = np.array([z.cxy[j] for j in z.order])
    for i in range(len(xy)):
        assert z.drive.free[z.cells[z.order[i]]]
        for j in range(i):
            assert math.dist(xy[i], xy[j]) >= float(z.c["spacing_m"]) - 1e-9
    lm = LinkModel(s.cfg["network"], s.base_static, s.grid)
    gw = np.array(s.gateway_xy)
    for i in range(len(xy)):
        # each spot hears the gateway, or a spot chosen before it
        ok = lm.usable([gw], [xy[i]], True)[0] or any(
            lm.usable([xy[j]], [xy[i]])[0] for j in range(i))
        assert ok, i


def test_more_robots_keep_the_first_spots():
    small = sim.Sim(scenario(robots=2)).zones.order
    big = sim.Sim(scenario(robots=4)).zones.order
    assert big[:2] == small


def test_every_robot_works_out_the_same_zones(s):
    plans = [s.zones.plan(r) for r in s.robots]
    assert all(p.spot == plans[0].spot for p in plans)
    assert sorted(plans[0].spot) == list(range(s.n))
    assert len(set(plans[0].spot.values())) == s.n
    p = plans[0]
    for k, j in p.spot.items():
        assert p.owner(int(s.zones.cells[j])) == k  # a spot is in its own robot's zone


def test_a_robot_that_hears_no_one_takes_the_first_spot():
    s = sim.Sim(scenario())
    r = s.robots[2]
    s.now = 100.0  # past live_ttl_s, and no Status heard
    assert s.zones.live_of(r) == (2,)
    assert s.zones.idle_spot(r) == s.zones.cxy[s.zones.order[0]]


def test_a_silent_peer_drops_out_of_the_live_set():
    s = sim.Sim(scenario())
    r = s.robots[0]
    s.now = 100.0
    s.seen_t[0, :] = 95.0
    s.seen_t[0, 3] = 50.0  # not heard for 50 s
    assert s.zones.live_of(r) == (0, 1, 2)
    assert 3 not in s.zones.plan(r).spot


def _cost_fn(est=(10.0, 5.0, 30.0)):
    return lambda pickup, dropoff=None, start=None: est


def _two_zones(s):
    """(robot, a cell in its own zone, a cell in another robot's zone, that
    robot)."""
    p = s.zones.plan(s.robots[0])
    mine = int(s.zones.cells[p.spot[0]])
    other = next(k for k in p.spot if k != 0)
    theirs = int(s.zones.cells[p.spot[other]])
    return s.robots[0], mine, theirs, other


def test_soft_prices_a_task_outside_the_zone_higher():
    s = sim.Sim(scenario(mode="soft", weight=1.0))
    r, mine, theirs, other = _two_zones(s)
    core = r.core
    cost = s.zones.wrap_cost(r, core, _cost_fn())
    g = s.grid
    assert cost(g.centre_of(mine), None)[0] == 10.0
    p = s.zones.plan(r)
    extra = (p.dist_m(theirs, 0) - p.dist_m(theirs, other)) / s.zones.speed
    assert extra > 0 and cost(g.centre_of(theirs), None)[0] == pytest.approx(10.0 + extra)


def test_hard_bids_only_in_its_zone_but_helps_a_busy_owner_when_idle():
    s = sim.Sim(scenario(mode="hard"))
    r, mine, theirs, other = _two_zones(s)
    cost = s.zones.wrap_cost(r, r.core, _cost_fn())
    g = s.grid
    assert cost(g.centre_of(mine), None) is not None
    assert cost(g.centre_of(theirs), None) is None
    s.seen_mode[0, other] = Z.MODE_TASK  # its owner is busy, and r is idle
    assert cost(g.centre_of(theirs), None) is not None
    r.state = "NAV_TO_PICKUP"  # ...not if r has work of its own
    assert cost(g.centre_of(theirs), None) is None
    off = sim.Sim(scenario(mode="hard", help=False))
    r, _m, theirs, other = _two_zones(off)
    off.seen_mode[0, other] = Z.MODE_TASK
    assert off.zones.wrap_cost(r, r.core, _cost_fn())(g.centre_of(theirs), None) is None


def test_history_makes_where_it_picked_cheaper_and_forgets():
    s = sim.Sim(scenario(mode="soft", affinity="history", history_s=20.0, history_half_s=100.0))
    r = s.robots[0]
    cost = s.zones.wrap_cost(r, r.core, _cost_fn((30.0, 5.0, 30.0)))
    xy = s.waypoint_xy("shelf_1_0")
    assert cost(xy, None)[0] == 30.0
    s.now = 10.0
    s.zones.on_pickup(r, xy)
    assert cost(xy, None)[0] == pytest.approx(30.0 - 20.0 * 0.5)  # f = 1: half of history_s
    s.now = 110.0  # one half-life on: f = 0.5
    assert cost(xy, None)[0] == pytest.approx(30.0 - 20.0 * 0.5 / 1.5)
    far = (xy[0] + 12.0, xy[1])
    assert cost(far, None)[0] == 30.0  # another tile


def test_an_idle_robot_heads_for_its_spot_not_home():
    s = sim.Sim(scenario())
    r = s.robots[0]
    spot = s.zones.idle_spot(r)
    assert spot != r.home
    s.now = r.idle_since + float(r.nav["return_home_s"]) + 1.0
    s.seen_t[:] = s.now  # it hears every peer: the same zones as at the start
    r._fsm(s.now)
    assert r.goal == spot and r.purpose == "home"


@pytest.mark.parametrize("bad", [{"mode": "zoned"}, {"affinity": "past"}, {"coverage": "wifi"},
                                 {"candidate_m": 0}, {"help": 1}])
def test_bad_zones_config_is_refused(bad):
    with pytest.raises(ScenarioError):
        scenario(**bad)


def test_soft_and_hard_need_the_auction():
    with pytest.raises(ScenarioError, match="auction"):
        config.resolve({"name": "t", "config": {"zones": {"mode": "soft"},
                                                "dispatch": {"method": "central_greedy"}}})


def test_pickup_weights_skew_the_arrivals():
    raw = {"name": "t", "seed": 1, "duration_s": 2000, "robots": 2,
           "config": {"world": {"synthetic": SMALL}, "map_share": {"prior": "truth"}},
           "task_arrival": {"rate_hz": 0.5, "pickups": "shelf_*", "dropoffs": "dock_*",
                            "pickup_weights": {"shelf_0_*": 9}}}
    s = sim.Sim(config.resolve(raw))
    picks = [a[0] for _t, _s, fn, a in s._heap if fn == s._announce]
    n0 = sum(p.startswith("shelf_0_") for p in picks)
    shelves = [n for n in s.waypoints if n.startswith("shelf")]
    share = 9 * sum(n.startswith("shelf_0_") for n in shelves)
    share /= share + sum(not n.startswith("shelf_0_") for n in shelves)
    assert abs(n0 / len(picks) - share) < 0.05


def test_reach_books_time_out_of_the_gateways_reach():
    from simtest import metrics as M
    ctx = M.Context(robots=["robot_0", "robot_1"], world={"actors": []}, tasks=[])
    ms = M.MetricSet(M.validate_list([{"metric": "reach"}]), ctx)
    # node 0 the gateway, robot_k node k + 1: robot_1 is cut off until t = 10
    for ev in [{"s": "links", "t": 0.0, "links": [[0, 1, 30]]},
               {"s": "task", "t": 0.0, "rid": "robot_1", "task_id": "x", "state": "NAV_TO_PICKUP"},
               {"s": "links", "t": 10.0, "links": [[0, 1, 30], [1, 2, 30]]},
               {"s": "end", "t": 20.0, "reason": "duration"}]:
        ms.feed(ev)
    v = next(m["values"] for m in ms.score()["metrics"] if m["id"] == "reach")
    assert v["idle_reach_frac"] == 1.0 and v["busy_reach_frac"] == 0.5
    assert v["reach_frac"] == 0.75 and v["idle_s"] == 20.0 and v["cut_idle_s"] == 0.0
