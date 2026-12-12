import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "nodes"))

from loc_status import DRIFT_M, INFO_TTL_S, LocTracker, incremental_from_param  # noqa: E402


def test_a_localize_run_is_red_until_the_first_match_even_standing_still():
    t = LocTracker()
    t.incremental = False
    # Distance_since_last_loc is 0 at the start too, so it alone would read green
    t.on_info(0, 0, {"Loop/Distance_since_last_loc/m": 0.0}, 1.0)
    assert t.status(1.0)["state"] == "not_localized"
    t.on_info(0, 385, {"Loop/Distance_since_last_loc/m": 0.0}, 2.0)
    assert t.status(3.0) == {"state": "localized", "ago_s": 1.0, "since_m": 0.0}


def test_dead_reckoning_past_the_drift_limit_reads_amber():
    t = LocTracker()
    t.incremental = False
    t.on_info(12, 0, {}, 0.0)
    t.on_info(0, 0, {"Loop/Distance_since_last_loc/m": DRIFT_M + 0.1}, 5.0)
    assert t.status(5.0)["state"] == "drifting"


def test_mapping_is_never_not_localized_and_silence_is_no_verdict():
    t = LocTracker()
    assert t.status(0.0) == {"state": "no_slam"}
    t.incremental = True
    t.on_info(0, 0, {}, 1.0)
    assert t.status(1.0) == {"state": "mapping"}
    assert t.status(1.0 + INFO_TTL_S + 1)["state"] == "no_slam"


def test_rtabmap_declares_its_memory_mode_as_a_string():
    assert incremental_from_param("false") is False
    assert incremental_from_param("true") is True
    assert incremental_from_param(True) is True
    assert incremental_from_param("") is None


def test_home_is_wanted_only_before_anything_has_placed_the_robot():
    t = LocTracker()
    assert not t.wants_home()                 # mapping, or not known yet: no Home
    t.saw_localizing = True
    assert t.wants_home()
    t.on_set_pose(1.0)                        # the operator got there first
    assert not t.wants_home()
    t = LocTracker()
    t.saw_localizing = True
    t.on_info(12, 0, {}, 1.0)                 # or a real match did
    assert not t.wants_home()


def test_the_home_waypoint_is_found_by_name_in_any_case():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "nodes"))
    from waypoints import Waypoint, home_of
    pts = {n: Waypoint({"name": n, "x": i, "y": 0, "yaw": 0.5}) for i, n in enumerate(["A", "Home ", "homework"])}
    assert home_of(pts).x == 1.0
    assert home_of({"A": pts["A"], "homework": pts["homework"]}) is None
