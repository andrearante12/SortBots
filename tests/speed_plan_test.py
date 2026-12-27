"""Offline tests for the speed planner: distance along the path against time."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import mover_predict as mp  # noqa: E402
import speed_plan as sp  # noqa: E402

PATH = [(0.0, 0.0), (6.0, 0.0)]          # the robot drives +x from the origin
ONLY_CV = {"w_stop": 0.0, "w_turn": 0.0}  # one hypothesis, so a test is about one thing


def _mover(pos, vel, r=0.25, cfg=ONLY_CV, **kw):
    return {"r": r, "modes": mp.predict(pos, vel, cfg=cfg, **kw)}


def test_nothing_near_the_path_is_go_at_full_speed():
    assert sp.plan(PATH, 0.5, []) == sp.Plan(0.5, sp.GO)
    p = sp.plan(PATH, 0.5, [_mover((2.0, 3.0), (1.2, 0.0))])  # walks parallel, 3 m off
    assert p.action == sp.GO and p.v_cap == 0.5


def test_profile_respects_accel_and_stops_at_the_stop_station():
    c = sp.DEFAULTS
    tg = np.arange(0.0, 4.0 + 1e-9, 0.1)
    s = sp.profile(0.0, 0.5, None, c, tg)
    assert np.isclose(np.diff(s)[0] / 0.1, 0.05) and np.isclose(np.diff(s)[-1] / 0.1, 0.5)
    s = sp.profile(0.5, 0.5, 1.0, c, tg)
    assert s[-1] <= 1.0 + 1e-6 and s[-1] > 0.9 and np.all(np.diff(s) >= 0)


def test_a_walker_arriving_with_the_robot_is_yielded_to_short_of_its_line():
    # Crosses the path at x = 1.5 in 2.5 s; the robot would be there in 3 s.
    p = sp.plan(PATH, 0.5, [_mover((1.5, -3.0), (0.0, 1.2))])
    assert p.action in (sp.YIELD, sp.SLOW) and p.blocker == 0 and not p.standing
    assert p.v_cap < 0.5
    if p.action == sp.YIELD:
        # Short of the walker's line by the two radii, the margin and the standoff.
        assert p.s_stop <= 1.5 - 0.3 - 0.25 - 0.1 - 0.25 + 0.11


def test_a_walker_that_will_be_long_gone_is_not_slowed_for():
    # Crosses 3.5 m ahead in half a second; the robot is 7 s away.
    assert sp.plan(PATH, 0.5, [_mover((3.5, -0.6), (0.0, 1.2))]).action == sp.GO


def test_a_walker_far_from_its_line_lets_the_robot_go_first():
    # 0.6 m from the walker's line (1.2 s away); the walker is 6 s away at 0.5 m/s.
    slow_walker = _mover((0.6, -3.0), (0.0, 0.5))
    assert sp.plan(PATH, 0.5, [slow_walker]).action == sp.GO


def test_lead_time_decides_between_going_first_and_waiting():
    # The robot is clear of the walker's line at 3.3 s and they reach it at
    # ~3.9 s: go with no lead asked for, not with 2 s of it.
    mv = [_mover((1.0, -5.3), (0.0, 1.2))]
    assert sp.plan(PATH, 0.5, mv, {"lead_s": 0.0, "n_sigma": 0.0}).action == sp.GO
    assert sp.plan(PATH, 0.5, mv, {"lead_s": 2.0, "n_sigma": 0.0}).action != sp.GO


def test_following_a_slower_mover_caps_the_speed_instead_of_stopping():
    # A cart pushed down the aisle at 0.3 m/s, 1.2 m ahead.
    p = sp.plan(PATH, 0.5, [_mover((1.2, 0.0), (0.3, 0.0))])
    assert p.action == sp.SLOW and 0.0 < p.v_cap <= 0.3


def test_head_on_has_no_free_speed():
    p = sp.plan(PATH, 0.5, [_mover((2.0, 0.0), (-1.2, 0.0))])
    assert p.action == sp.BRAKE and p.v_cap == 0.0


def test_standing_on_the_path_is_a_yield_flagged_standing():
    p = sp.plan(PATH, 0.5, [{"r": 0.25, "modes": mp.standing((1.5, 0.0))}])
    assert p.action == sp.YIELD and p.standing and p.s_stop < 1.5 - 0.65


def test_beside_or_behind_the_robot_does_not_pin_it():
    beside = {"r": 0.25, "modes": mp.standing((0.0, 0.6))}
    behind = _mover((-0.6, 0.0), (0.3, 0.0))
    assert sp.plan(PATH, 0.0, [beside]).action == sp.GO
    # Something coming up from behind is driven away from, not stopped for.
    p = sp.plan(PATH, 0.0, [behind])
    assert p.action in (sp.GO, sp.CLEAR) and p.v_cap == 0.5


def test_a_wider_prediction_stops_the_robot_further_back():
    mv = [_mover((1.5, -3.0), (0.0, 1.2))]
    narrow = sp.plan(PATH, 0.5, mv, {"n_sigma": 0.0, "caps": []})
    wide = sp.plan(PATH, 0.5, mv, {"n_sigma": 1.0, "caps": []})
    assert narrow.action == wide.action == sp.YIELD and wide.s_stop < narrow.s_stop


def test_first_seen_on_its_line_the_robot_drives_clear_instead_of_stopping_there():
    # The walker will be where the robot stands in 1.5 s. It can't stop
    # short of a line it is on; at full speed it is 0.75 m on by then.
    late = _mover((0.3, -1.8), (0.0, 1.2))
    p = sp.plan(PATH, 0.5, [late])
    assert p.action == sp.CLEAR and p.v_cap == 0.5


def test_low_weight_modes_are_ignored():
    mv = [_mover((1.5, -3.0), (0.0, 1.2))]
    assert sp.plan(PATH, 0.5, mv, {"min_mode_w": 1.1}).action == sp.GO


def test_after_a_yield_going_again_needs_more_room():
    # Free to go by half a second: taken as fresh, refused straight after a yield.
    mv = [_mover((1.0, -5.3), (0.0, 1.2))]
    cfg = {"lead_s": 0.0, "hyst_s": 2.0, "n_sigma": 0.0}
    assert sp.plan(PATH, 0.5, mv, cfg).action == sp.GO
    assert sp.plan(PATH, 0.5, mv, cfg, prev=sp.YIELD).action != sp.GO


def test_too_fast_for_the_standoff_still_yields_if_it_can_stop_short():
    # The taken stretch starts 0.35 m ahead: 0.25 m of standoff leaves 0.1 m,
    # less than the 0.125 m it takes to stop from 0.5 m/s.
    p = sp.plan(PATH, 0.5, [_mover((1.0, -2.0), (0.0, 1.2))], {"n_sigma": 0.0, "caps": []})
    assert p.action == sp.YIELD and p.s_stop < 0.35


def test_the_stop_hypothesis_holds_the_robot_until_the_walker_is_past():
    # With the default modes a walker may stop on the path, so the robot
    # can't plan to slip through just behind where cv says they'll be.
    both = {"r": 0.25, "modes": mp.predict((1.5, -1.0), (0.0, 1.2))}
    assert sp.plan(PATH, 0.5, [both]).action in (sp.YIELD, sp.SLOW)
    past = {"r": 0.25, "modes": mp.predict((1.5, 1.2), (0.0, 1.2))}
    assert sp.plan(PATH, 0.5, [past]).action == sp.GO
