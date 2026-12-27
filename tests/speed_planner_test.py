"""Offline tests for nodes/speed_planner.py's Gate (no ROS): plan + tracks in, a cap out."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import mover_predict as mp  # noqa: E402
import speed_plan as sp  # noqa: E402
import speed_planner as node  # noqa: E402

PATH = [(float(x), 0.0) for x in np.arange(0.0, 8.01, 0.5)]
EYE, ZERO = np.eye(2), np.zeros(2)


def _tracks(pos, vel, tid=7, stamp=10.0, extent=0.5, moving=True):
    st = {"track_id": tid, "pos_w": list(pos), "vel": list(vel), "cov": [0.01, 0.0, 0.01],
          "moving": moving, "hits": 10, "extent_m": extent}
    if moving:
        st["modes"] = mp.to_json(mp.predict(pos, vel, cov=st["cov"]))
    return {"stamp": stamp, "world_frame": "robot_0/odom", "obstacles": [st]}


def _gate(**node_cfg):
    g = node.Gate({"v_max": 0.5}, node_cfg)
    g.set_path(PATH, 10.0)
    return g


def test_it_fails_open_until_it_has_a_pose_a_plan_and_fresh_tracks():
    g = node.Gate()
    assert g.tick(10.0, (0.0, 0.0), 0.5)["action"] == "off" and math.isinf(g.cap)
    g.set_path(PATH, 10.0)
    assert g.tick(10.0, (0.0, 0.0), 0.5)["why"] == "no fresh tracks"
    g.set_tracks(_tracks((1.5, -3.0), (0.0, 1.2)), EYE, ZERO, 10.0)
    assert g.tick(10.0, None, 0.5)["why"] == "no pose"
    assert g.tick(10.1, (0.0, 0.0), 0.5)["action"] in (sp.YIELD, sp.SLOW)
    assert g.tick(11.5, (0.0, 0.0), 0.5)["why"] == "no fresh tracks" and math.isinf(g.cap)
    assert g.scale(0.5, 0.0, 0.2) == (0.5, 0.0, 0.2)


def test_a_cap_scales_the_whole_twist_and_leaves_slower_ones_and_rotations_alone():
    g = _gate()
    g.cap = 0.25
    vx, vy, wz = g.scale(0.5, 0.0, 0.4)
    assert (vx, vy, wz) == pytest.approx((0.25, 0.0, 0.2))   # same curvature, half the speed
    assert g.scale(0.2, 0.0, 0.4) == (0.2, 0.0, 0.4)
    assert g.scale(0.0, 0.0, 0.8) == (0.0, 0.0, 0.8)
    g.cap = 0.0
    assert g.scale(0.5, 0.0, 0.4) == pytest.approx((0.0, 0.0, 0.0))


def test_a_crossing_walker_caps_the_speed_and_its_passing_lifts_the_cap_gradually():
    g = _gate()
    g.set_tracks(_tracks((1.5, -3.0), (0.0, 1.2)), EYE, ZERO, 10.0)
    st = g.tick(10.0, (0.0, 0.0), 0.5)
    assert st["blocker"] == 7 and st["cap"] is not None and st["cap"] < 0.5 and st["movers"] == 1
    # The walker is past the path and walking away: go, but the cap climbs, it doesn't jump.
    g.cap = 0.0
    g.set_tracks(_tracks((1.5, 2.0), (0.0, 1.2), stamp=14.0), EYE, ZERO, 14.0)
    g.set_path(PATH, 14.0)
    st = g.tick(14.0, (0.0, 0.0), 0.0)
    assert st["action"] == sp.GO
    st = g.tick(14.1, (0.0, 0.0), 0.0)
    assert st["cap"] == pytest.approx(0.1, abs=1e-6)          # ramp_mps2 1.0 over 0.1 s
    for i in range(2, 8):
        st = g.tick(14.0 + i / 10, (0.0, 0.0), 0.0)
    assert st["cap"] is None and math.isinf(g.cap)             # at v_max the cap is gone


def test_tracks_arrive_in_odom_and_are_planned_in_the_map():
    # odom is the map turned 90 degrees: a walker at odom (-3, -1.5) heading +x
    # is at map (1.5, -3) heading +y, crossing the path.
    R = np.array([[0.0, -1.0], [1.0, 0.0]])
    g = _gate()
    g.set_tracks(_tracks((-3.0, -1.5), (1.2, 0.0)), R, ZERO, 10.0)
    assert np.allclose(g.movers[0]["modes"][0]["xy"][0], [1.5, -3.0])
    assert g.tick(10.0, (0.0, 0.0), 0.5)["action"] in (sp.YIELD, sp.SLOW)
    # Without the transform the same track is nowhere near the path.
    g2 = _gate()
    g2.set_tracks(_tracks((-3.0, -1.5), (1.2, 0.0)), EYE, ZERO, 10.0)
    assert g2.tick(10.0, (0.0, 0.0), 0.5)["action"] == sp.GO


def test_the_plan_is_cut_from_where_the_robot_is():
    g = _gate()
    ahead = g.ahead((3.1, 0.05))
    assert np.allclose(ahead[0], [3.1, 0.05]) and ahead[1, 0] == 3.5
    assert g.ahead((8.0, 0.0)) is None
    g.set_tracks(_tracks((1.5, -3.0), (0.0, 1.2)), EYE, ZERO, 10.0)
    assert g.tick(10.0, (3.0, 0.0), 0.5)["action"] == sp.GO   # the crossing is behind it now


def test_standing_and_modeless_tracks_are_not_planned_against():
    g = _gate()
    g.set_tracks(_tracks((1.5, 0.0), (0.0, 0.0), moving=False), EYE, ZERO, 10.0)
    assert g.movers == [] and g.tick(10.0, (0.0, 0.0), 0.5)["action"] == sp.GO


def test_a_track_stamp_older_than_now_is_aged_forward():
    # Stamped 0.5 s ago: the walker is 0.6 m nearer its crossing than the message says.
    g = _gate()
    g.set_tracks(_tracks((1.5, -3.0), (0.0, 1.2), stamp=9.5), EYE, ZERO, 9.5)
    g.tick(10.0, (0.0, 0.0), 0.5)
    fresh = _gate()
    fresh.set_tracks(_tracks((1.5, -2.4), (0.0, 1.2), stamp=10.0), EYE, ZERO, 10.0)
    fresh.tick(10.0, (0.0, 0.0), 0.5)
    assert g.status["t_hit"] == pytest.approx(fresh.status["t_hit"], abs=0.11)


def test_a_mover_that_never_passes_is_given_back_to_nav2():
    g = _gate(yield_max_s=2.0, yield_cool_s=3.0)
    t = 10.0
    while t < 13.0:
        # It keeps being about to cross, and never does.
        g.set_tracks(_tracks((1.0, -1.6), (0.0, 1.2), stamp=t), EYE, ZERO, t)
        g.set_path(PATH, t)
        st = g.tick(t, (0.0, 0.0), 0.0)
        if st["movers"] == 0:
            break
        assert g.cap == 0.0
        t = round(t + 0.1, 1)
    assert 12.0 < t < 12.5 and st["action"] == sp.GO
    # ... and yielded to again once the cool-off is over.
    g.set_tracks(_tracks((1.0, -1.6), (0.0, 1.2), stamp=t + 3.2), EYE, ZERO, t + 3.2)
    g.set_path(PATH, t + 3.2)
    assert g.tick(t + 3.2, (0.0, 0.0), 0.0)["movers"] == 1


def test_the_config_file_names_only_keys_the_code_reads():
    cfg = yaml.safe_load((REPO / "configs" / "speed_planner.yaml").read_text())
    assert set(cfg) == {"predict", "plan", "node"}
    assert set(cfg["predict"]) <= set(mp.DEFAULTS)
    assert set(cfg["plan"]) <= set(sp.DEFAULTS)
    assert set(cfg["node"]) <= set(node.NODE_DEFAULTS)
    assert cfg["plan"]["horizon_s"] == cfg["predict"]["horizon_s"]
    assert mp.load_cfg("plan") == cfg["plan"] and mp.load_cfg("nope") == {}
