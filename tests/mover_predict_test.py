"""Offline tests for the mover predictor's modes (no ROS / no model)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import mover_predict as mp  # noqa: E402


def _kinds(modes):
    return [m["kind"] for m in modes]


def test_slow_track_is_one_standing_mode():
    modes = mp.predict((1.0, 2.0), (0.05, 0.0))
    assert _kinds(modes) == ["stand"] and modes[0]["w"] == 1.0
    assert np.allclose(modes[0]["xy"], [1.0, 2.0])


def test_no_map_gives_cv_and_stop_with_weights_summing_to_one():
    modes = mp.predict((0.0, 0.0), (1.2, 0.0))
    assert _kinds(modes) == ["cv", "stop"]
    assert math.isclose(sum(m["w"] for m in modes), 1.0)
    cv, stop = modes
    assert np.allclose(cv["xy"][-1], [1.2 * 4.0, 0.0])
    # 1.2 m/s at 1 m/s^2 comes to rest 0.72 m on, and stays there.
    assert np.allclose(stop["xy"][-1], [0.72, 0.0]) and np.allclose(stop["xy"][-2], stop["xy"][-1])
    assert cv["t"][0] == 0.0 and np.allclose(cv["xy"][0], [0.0, 0.0])


def test_sigma_grows_with_look_ahead_and_is_capped():
    cv = mp.predict((0.0, 0.0), (1.0, 0.0), cov=[0.01, 0.0, 0.01])[0]
    assert math.isclose(cv["sigma"][0], 0.1)
    assert np.all(np.diff(cv["sigma"]) >= 0)
    assert cv["sigma"][-1] <= mp.DEFAULTS["sigma_max_m"] + 1e-9
    assert math.isclose(cv["sigma"][4], math.hypot(0.1, 0.15 * 1.0))  # t = 1 s


def test_cv_stops_at_a_wall_and_loses_weight():
    wall = lambda x, y: x > 2.0  # noqa: E731
    free = mp.predict((0.0, 0.0), (1.0, 0.0))
    modes = mp.predict((0.0, 0.0), (1.0, 0.0), blocked=wall)
    cv = modes[0]
    assert cv["xy"][:, 0].max() <= 2.0 and np.allclose(cv["xy"][-1], cv["xy"][-2])
    assert cv["w"] < free[0]["w"]


def test_wall_ahead_with_both_sides_free_turns_both_ways():
    wall = lambda x, y: x > 2.0  # noqa: E731
    modes = mp.predict((0.0, 0.0), (1.0, 0.0), blocked=wall)
    assert _kinds(modes) == ["cv", "stop", "turn_left", "turn_right"]
    left, right = modes[2], modes[3]
    assert left["xy"][-1, 1] > 1.5 and right["xy"][-1, 1] < -1.5
    assert left["xy"][:, 0].max() <= 2.0


def test_aisle_mouth_is_a_junction_and_open_floor_is_not():
    # An aisle along x, 2.4 m wide, that opens to the left from x = 3 on.
    def aisle(x, y):
        return y < -1.2 or (y > 1.2 and x < 3.0)
    modes = mp.predict((0.0, 0.0), (1.0, 0.0), blocked=aisle)
    assert _kinds(modes) == ["cv", "stop", "turn_left"]
    turn = modes[2]
    k = int(np.argmax(turn["xy"][:, 1] > 1e-6))
    assert turn["xy"][k - 1, 0] >= 3.0 and turn["xy"][-1, 1] > 0.5  # turned at the mouth, not before
    assert _kinds(mp.predict((0.0, 0.0), (1.0, 0.0), blocked=lambda x, y: False)) == ["cv", "stop"]


def test_a_mover_inside_a_blocked_cell_ignores_the_map():
    modes = mp.predict((0.0, 0.0), (1.0, 0.0), blocked=lambda x, y: True)
    assert _kinds(modes) == ["cv", "stop"] and np.allclose(modes[0]["xy"][-1], [4.0, 0.0])


def test_json_round_trip_keeps_the_horizon():
    modes = mp.predict((1.0, 1.0), (0.0, 1.2), cov=[0.02, 0.0, 0.02])
    js = mp.to_json(modes)
    assert js[0]["pts"][0][0] == 0.5 and js[0]["pts"][-1][0] == 4.0 and len(js[0]["pts"][0]) == 4
    back = mp.from_json(js, (1.0, 1.0))
    assert back[0]["t"][0] == 0.0 and np.allclose(back[0]["xy"][0], [1.0, 1.0])
    assert np.allclose(back[0]["xy"][-1], modes[0]["xy"][-1], atol=1e-3)
    assert math.isclose(sum(m["w"] for m in back), 1.0, abs_tol=2e-3)
