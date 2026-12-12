"""Offline tests for nodes/track_share.py and the /fleet/tracks wire helpers
(no ROS): what gets shared, how a received track ages, and that silence is
never read as "clear"."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import fleet_radio as fr  # noqa: E402
import obstacle_detector as od  # noqa: E402
import track_share as ts  # noqa: E402


def _payload(v=1.0, n=12, dt=0.1, extent=0.5):
    """A detector payload with one confirmed walker heading -y in odom."""
    tr = od.Tracker()
    s = None
    for k in range(n):
        s = tr.update([(2.0, 1.0 - v * k * dt)], k * dt)[0]
    s["extent_m"] = extent
    return od.build_payload([s], stamp=(n - 1) * dt, frame="robot_0/base_link", floor_z=0.0,
                            width=848, height=480, world_frame="robot_0/odom"), s


def _wire(tracks, seq=1, rid="robot_0"):
    raw = fr.encode_tracks(rid, seq, tracks, stamp=0.0)
    return fr.parse_tracks(raw), len(raw)


def _track(t=10.0, p=(5.0, 2.0), v=(0.0, -1.0), tid=7, r=0.3, sig=0.05, lag=0.0):
    P = np.diag([sig ** 2, sig ** 2, 0.04, 0.04])
    return {"id": tid, "p": list(p), "v": list(v), "P": od.tri4(P), "r": r, "t": t, "lag": lag}


# -- send side --------------------------------------------------------------------

def test_outgoing_converts_odom_tracks_to_map():
    payload, s = _payload()
    # odom sits at (10, -3) in map, rotated +90 deg
    out = ts.outgoing(payload, (10.0, -3.0, math.pi / 2), [])
    assert len(out) == 1
    tr = out[0]
    assert tr["id"] == s["track_id"] and tr["t"] == payload["stamp"]
    assert tr["p"] == pytest.approx([10.0 - s["pos_w"][1], -3.0 + s["pos_w"][0]], abs=1e-6)
    # heading -y in odom is +x in map
    assert tr["v"][0] == pytest.approx(-s["vel"][1], abs=1e-6)
    assert tr["v"][1] == pytest.approx(s["vel"][0], abs=1e-6)
    # the covariance turns with it: same eigenvalues, still symmetric PD
    P, P0 = od.untri4(tr["P"]), od.untri4(s["cov4"])
    assert np.allclose(np.linalg.eigvalsh(P), np.linalg.eigvalsh(P0), atol=1e-3)
    assert tr["r"] == pytest.approx(0.25)


def test_outgoing_shares_only_confirmed_movers_and_coasted_ones():
    payload, s = _payload()
    still = {**s, "track_id": 2, "moving": False}
    young = {**s, "track_id": 3, "confirmed": False}
    coast = {**s, "track_id": 4, "coasting": True, "extent_m": 2.0}
    payload["obstacles"] += [still, young]
    payload["coasted"] = [coast]
    out = ts.outgoing(payload, (0.0, 0.0, 0.0), [])
    assert sorted(t["id"] for t in out) == [s["track_id"], 4]
    assert next(t for t in out if t["id"] == 4)["r"] == pytest.approx(1.0)


def test_outgoing_does_not_share_a_peer_robot_as_an_obstacle():
    payload, s = _payload()
    near = (s["pos_w"][0] + 0.3, s["pos_w"][1])
    assert ts.outgoing(payload, (0.0, 0.0, 0.0), [near]) == []
    assert len(ts.outgoing(payload, (0.0, 0.0, 0.0), [(near[0] + 3.0, near[1])])) == 1


def test_outgoing_needs_a_world_frame_and_caps_the_count():
    payload, s = _payload()
    assert ts.outgoing({**payload, "world_frame": None}, (0.0, 0.0, 0.0), []) == []
    payload["obstacles"] = [{**s, "track_id": i, "pos_w": [float(i), 0.0]} for i in range(20)]
    assert len(ts.outgoing(payload, (0.0, 0.0, 0.0), [], {"max_tracks": 8})) == 8


# -- wire -------------------------------------------------------------------------

def test_tracks_roundtrip_and_bytes_per_track():
    payload, _ = _payload()
    out = ts.outgoing(payload, (10.0, -3.0, 0.4), [])
    out[0]["lag"] = 0.12
    msg, n1 = _wire(out)
    assert msg["robot_id"] == "robot_0" and msg["seq"] == 1
    assert msg["tracks"][0]["p"] == pytest.approx(out[0]["p"], abs=0.006)
    assert msg["tracks"][0]["lag"] == pytest.approx(0.12)
    assert len(msg["tracks"][0]["P"]) == 10
    # the budget in commsim/configs/base.yaml (fleet_tracks) is built on these
    _, n3 = _wire(out * 3)
    per_track = (n3 - n1) / 2
    assert per_track < 150, per_track
    assert n1 - per_track < 80


def test_parse_tracks_rejects_malformed_input():
    good = json.loads(fr.encode_tracks("robot_0", 1, [_track()], stamp=0.0))
    assert fr.parse_tracks(json.dumps(good)) is not None
    assert fr.parse_tracks("not json") is None
    assert fr.parse_tracks(json.dumps({"robot_id": "robot_0"})) is None
    short = json.loads(json.dumps(good))
    short["tracks"][0]["P"] = [1.0, 2.0]
    assert fr.parse_tracks(json.dumps(short)) is None
    bad = json.dumps(good).replace('"r": 0.3', '"r": NaN')
    assert "NaN" in bad
    assert fr.parse_tracks(bad) is None


# -- receive side -----------------------------------------------------------------

def _rx(**cfg):
    return ts.Receiver("robot_1", cfg)


def test_received_track_is_predicted_forward_with_growing_sigma():
    rx = _rx()
    assert rx.on_message(_wire([_track(t=10.0)])[0], 10.0)
    a = rx.live(10.0)[0]
    b = rx.live(10.5)[0]
    assert a["p"] == pytest.approx([5.0, 2.0], abs=0.01)
    assert b["p"] == pytest.approx([5.0, 1.5], abs=0.01)     # 1 m/s for 0.5 s
    assert b["sigma"] > a["sigma"] and b["age"] == pytest.approx(0.5)
    assert b["from"] == "robot_0" and b["id"] == 7


def test_track_expires_by_sigma_before_ttl_and_by_ttl_when_sigma_is_allowed():
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)])[0], 10.0)
    assert rx.live(11.0)                       # sigma ~0.55 m
    assert rx.live(11.6) == []                 # sigma > 1 m: nobody knows where it is
    assert rx.tracks == {}
    rx = _rx(max_sigma_m=100.0, ttl_s=2.0)
    rx.on_message(_wire([_track(t=10.0)])[0], 10.0)
    assert rx.live(11.9) and rx.live(12.1) == []


def test_silence_and_empty_messages_never_clear_a_track():
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)], seq=1)[0], 10.0)
    # an empty snapshot from the same sender, then nothing at all
    assert rx.on_message(_wire([], seq=2)[0], 10.2)
    assert len(rx.live(10.2)) == 1
    assert len(rx.live(10.9)) == 1             # still there until it expires on its own
    assert rx.live(13.0) == []


def test_lost_messages_are_counted_and_the_next_one_still_lands():
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)], seq=1)[0], 10.0)
    # seq 2 and 3 never arrive
    assert rx.on_message(_wire([_track(t=11.5, p=(5.0, 0.5))], seq=4)[0], 11.5)
    assert rx.lost == 2
    assert rx.live(11.5)[0]["p"] == pytest.approx([5.0, 0.5], abs=0.01)


def test_late_and_duplicate_messages_do_not_replace_newer_state():
    rx = _rx()
    rx.on_message(_wire([_track(t=10.5, p=(5.0, 1.5))], seq=5)[0], 10.5)
    assert not rx.on_message(_wire([_track(t=10.0, p=(5.0, 2.0))], seq=4)[0], 10.6)
    assert not rx.on_message(_wire([_track(t=10.5, p=(9.0, 9.0))], seq=5)[0], 10.6)
    assert rx.stale == 2
    assert rx.live(10.5)[0]["p"] == pytest.approx([5.0, 1.5], abs=0.01)
    # a sender that restarted counts from 1 again: accepted, not "late"
    rx2 = _rx()
    rx2.on_message(_wire([_track(t=10.0)], seq=400)[0], 10.0)
    assert rx2.on_message(_wire([_track(t=11.0)], seq=1)[0], 11.0)


def test_delayed_message_is_aged_from_the_estimate_not_from_arrival():
    # arrives 0.8 s after the estimate was made
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)])[0], 10.8)
    tr = rx.live(10.8)[0]
    assert tr["age"] == pytest.approx(0.8) and tr["p"][1] == pytest.approx(1.2, abs=0.01)
    assert rx.rx["robot_0"]["age_s"] == pytest.approx(0.8)
    # without a shared clock only the sender's reported lag is known
    rx = _rx(trust_sender_clock=False)
    rx.on_message(_wire([_track(t=999.0, lag=0.3)])[0], 10.8)
    assert rx.live(10.8)[0]["age"] == pytest.approx(0.3)
    # a message so late its track is already past max_sigma_m is never live
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)])[0], 12.5)
    assert rx.live(12.5) == []


def test_own_messages_and_tracks_on_top_of_us_are_ignored():
    rx = _rx()
    assert not rx.on_message(_wire([_track()], rid="robot_1")[0], 10.0)
    assert not rx.on_message(None, 10.0)
    rx.on_message(_wire([_track(t=10.0, p=(5.0, 2.0), v=(0.0, 0.0))])[0], 10.0)
    assert rx.live(10.0, self_xy=(5.2, 2.1)) == []       # that "mover" is me
    assert len(rx.live(10.0, self_xy=(9.0, 2.0))) == 1   # and is kept for when I'm not there


def test_clock_going_backwards_forgets_everything():
    rx = _rx()
    rx.on_message(_wire([_track(t=100.0)])[0], 100.0)
    assert rx.live(5.0) == [] and rx.tracks == {}


def test_cloud_marks_where_the_mover_is_and_is_going_wider_when_less_certain():
    rx = _rx()
    rx.on_message(_wire([_track(t=10.0)])[0], 10.0)
    live = rx.live(10.0)
    pts = rx.cloud_points(live)
    # from the track's position (s = 0 included) to cloud_horizon_s down -y at 1 m/s
    assert pts[:, 1].max() >= 2.0 + 0.2
    assert pts[:, 1].min() == pytest.approx(2.0 - rx.cfg["cloud_horizon_s"] - 0.35, abs=0.15)
    later = rx.cloud_points(rx.live(10.8))
    assert np.ptp(later[:, 0]) > np.ptp(pts[:, 0]) + 0.3
    assert np.ptp(later[:, 0]) <= 2.0 + 0.2              # capped at max_radius_m
    assert rx.cloud_points([]).shape == (0, 2)


def test_report_lists_live_tracks_and_link_state():
    rx = _rx()
    msg, n = _wire([_track(t=10.0)])
    rx.on_message(msg, 10.1, n)
    rep = rx.report(rx.live(10.1), 10.1)
    assert rep["frame"] == "map" and rep["tracks"][0]["from"] == "robot_0"
    assert rep["rx"]["robot_0"] == {"seq": 1, "bytes": n, "n": 1, "age_s": 0.1}
    json.dumps(rep)
