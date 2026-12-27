"""Offline tests for nodes/obstacle_detector.py (no ROS / no GPU).

Scenes are rendered as synthetic depth images through a pinhole camera, so
the tests exercise the same back-projection -> TF -> floor -> cluster path
the node runs on camera/depth.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))

import obstacle_detector as od  # noqa: E402

W, H = 320, 240
FX = FY = 200.0
CX, CY = W / 2, H / 2
K = [FX, 0, CX, 0, FY, CY, 0, 0, 1]
CAM_Z = 1.0  # camera height above the floor, base_link origin on the floor
# Optical (x right, y down, z fwd) -> base_link (x fwd, y left, z up).
R_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float32)


def _tilt(deg: float) -> np.ndarray:
    """Camera pitched DOWN by `deg` (rotation about base_link y)."""
    a = np.radians(deg)
    ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0],
                   [-np.sin(a), 0, np.cos(a)]], dtype=np.float32)
    return ry @ R_OPT


def render(boxes=(), *, tilt_deg=30.0, floor_z=0.0, cam_z=CAM_Z):
    """Ray-cast a depth image of a floor plane plus axis-aligned boxes.

    boxes: ((xmin, ymin, zmin), (xmax, ymax, zmax)) in base_link.
    Returns (depth HxW float32, R_base_cam, t_base_cam).
    """
    R = _tilt(tilt_deg)
    t = np.array([0, 0, cam_z], dtype=np.float32)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays_c = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones_like(u, float)], -1)
    rays = rays_c @ R.T  # base_link direction per pixel, for unit optical z
    depth = np.full((H, W), np.inf, dtype=np.float32)
    # Floor: t.z + s * ray.z = floor_z
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (floor_z - t[2]) / rays[..., 2]
    depth = np.where((s > 0) & np.isfinite(s), s, depth).astype(np.float32)
    for lo, hi in boxes:
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - t) / rays
            t2 = (hi - t) / rays
        tn = np.nanmax(np.minimum(t1, t2), axis=-1)
        tf = np.nanmin(np.maximum(t1, t2), axis=-1)
        hit = (tn <= tf) & (tn > 0)
        depth = np.where(hit & (tn < depth), tn, depth).astype(np.float32)
    return depth, R, t


PERSON = ((2.0, -0.2, 0.0), (2.3, 0.2, 1.7))
CFG = {"stride": 2, "min_range_m": 0.2, "max_range_m": 6.0}


def test_empty_floor_has_no_obstacles():
    depth, R, t = render()
    obs, pts, floor = od.detect(depth, K, R, t, CFG)
    assert obs == []
    assert pts.shape == (0, 3)
    assert floor == pytest.approx(0.0, abs=0.03)


def test_person_sized_box_detected_with_geometry():
    depth, R, t = render([PERSON])
    obs, pts, _ = od.detect(depth, K, R, t, CFG)
    assert len(obs) == 1
    o = obs[0]
    # Only the near face is visible, so x is the face at 2.0 m.
    assert o["range_m"] == pytest.approx(2.0, abs=0.1)
    assert o["centroid"][1] == pytest.approx(0.0, abs=0.1)
    assert o["bearing_deg"] == pytest.approx(0.0, abs=5)
    assert o["min"][1] == pytest.approx(-0.2, abs=0.05)
    assert o["max"][1] == pytest.approx(0.2, abs=0.05)
    assert o["height_m"] > 0.5
    assert len(pts) == o["n"]
    u0, v0, u1, v1 = o["uv"]
    assert u0 < CX < u1 and 0 <= v0 < v1 < H


def test_floor_offset_is_estimated():
    # base_link origin 0.4 m above the floor (a model whose base_link sits at
    # the axle): with floor_z_m left at 0 the auto estimate still finds it.
    depth, R, t = render([((2.0, -0.2, -0.4), (2.3, 0.2, 1.3))],
                         floor_z=-0.4, cam_z=0.6)
    obs, _, floor = od.detect(depth, K, R, t, CFG)
    assert floor == pytest.approx(-0.4, abs=0.03)
    assert len(obs) == 1


def test_floor_auto_off_uses_configured_height():
    depth, R, t = render(floor_z=-0.4, cam_z=0.6)
    _, _, floor = od.detect(depth, K, R, t, {**CFG, "floor_auto": False,
                                             "floor_z_m": -0.4})
    assert floor == pytest.approx(-0.4)


def test_low_debris_below_height_band_ignored():
    depth, R, t = render([((1.5, -0.2, 0.0), (1.7, 0.2, 0.05))])
    obs, _, _ = od.detect(depth, K, R, t, CFG)
    assert obs == []


def test_two_separated_objects_are_two_clusters_nearest_first():
    a = ((1.5, 0.4, 0.0), (1.7, 0.7, 1.0))
    b = ((2.5, -0.9, 0.0), (2.7, -0.6, 1.0))
    depth, R, t = render([a, b])
    obs, _, _ = od.detect(depth, K, R, t, CFG)
    assert len(obs) == 2
    assert obs[0]["range_m"] < obs[1]["range_m"]
    assert obs[0]["centroid"][1] > 0 > obs[1]["centroid"][1]


def test_out_of_range_object_cropped():
    depth, R, t = render([((5.0, -0.2, 0.0), (5.3, 0.2, 1.7))], tilt_deg=0)
    obs, _, _ = od.detect(depth, K, R, t, {**CFG, "max_range_m": 4.0})
    assert obs == []


def test_16uc1_millimetres_decode():
    raw = np.array([[1000, 0], [2500, 65535]], dtype=np.uint16)
    d = od.depth_to_metres(raw.tobytes(), "16UC1", 2, 2)
    assert d[0, 0] == pytest.approx(1.0)
    assert d[1, 0] == pytest.approx(2.5)
    assert od.depth_to_metres(b"", "rgb8", 0, 0) is None


def test_cluster_cells_connectivity_and_speckle():
    xy = np.array([[0.05, 0.05]] * 5 + [[0.15, 0.15]] * 5   # diagonal: joins
                  + [[1.05, 1.05]] * 5                       # separate
                  + [[3.05, 3.05]], dtype=np.float32)        # lone speckle
    lab = od.cluster_cells(xy, cell_m=0.1, min_cell_points=3)
    assert lab[0] == lab[5] != lab[10]
    assert lab[15] == -1


def test_quat_identity_and_yaw():
    assert np.allclose(od.quat_to_matrix(0, 0, 0, 1), np.eye(3))
    r = od.quat_to_matrix(0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4))
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0], atol=1e-6)


def test_tracker_flags_crossing_person_as_moving():
    """A person crossing the field of view left to right at 1 m/s."""
    tr = od.Tracker()
    states = []
    for k in range(10):
        t = k * 0.1
        states.append(tr.update([(2.0, 1.0 - 1.0 * t)], t)[0])
    assert len({s["track_id"] for s in states}) == 1
    assert not states[0]["moving"]
    assert states[-1]["moving"]
    assert states[-1]["vel"][1] == pytest.approx(-1.0, abs=0.2)


def test_tracker_static_and_long_structures_never_move():
    tr = od.Tracker()
    for k in range(10):
        t = k * 0.1
        # Small static box with 1 cm jitter, and a shelf whose centroid
        # slides along it at 1 m/s as more of it comes into view (can_move
        # is False for it, see test_can_move_rules).
        s = tr.update([(1.5, 0.01 * (-1) ** k), (3.0 + t, 2.0)], t, [True, False])
    assert not s[0]["moving"]
    assert not s[1]["moving"]


def test_tracker_drops_stale_tracks_and_gates_jumps():
    tr = od.Tracker()
    a = tr.update([(1.0, 0.0)], 0.0)[0]["track_id"]
    # A detection 2 m away is a new object, not a 20 m/s jump.
    b = tr.update([(3.0, 0.0)], 0.1)[0]["track_id"]
    assert a != b
    tr.update([], 5.0)
    assert tr.tracks == {}


def test_end_to_end_person_crossing_rendered_frames():
    """Rendered frames of a person walking across: detected and moving."""
    tr = od.Tracker()
    last = None
    for k in range(8):
        t = k * 0.1
        y = 0.8 - 1.0 * t
        depth, R, tt = render([((2.0, y - 0.2, 0.0), (2.3, y + 0.2, 1.7))])
        obs, _, _ = od.detect(depth, K, R, tt, CFG)
        assert len(obs) == 1
        last = tr.update([tuple(obs[0]["centroid"][:2])], t,
                         [od.can_move(obs[0])])[0]
    assert last["moving"]


def test_payload_shape():
    p = od.build_payload([{"moving": True}, {"moving": False}], stamp=1.23456,
                         frame="robot_0/base_link", floor_z=0.01, width=848,
                         height=480, world_frame="robot_0/odom")
    assert p["count"] == 2 and p["moving"] == 1
    assert p["w"] == 848 and p["stamp"] == 1.235


def test_clipped_object_is_flagged_and_never_moving():
    """The live turning false positive: a static object sliding into view at
    the image edge drags its centroid sideways at ~1 m/s."""
    depth, R, t = render([((1.5, 0.55, 0.0), (1.8, 1.4, 1.0))])
    obs, _, _ = od.detect(depth, K, R, t, CFG)
    assert len(obs) == 1 and obs[0]["clipped"]
    depth, R, t = render([PERSON])
    obs, _, _ = od.detect(depth, K, R, t, CFG)
    assert not obs[0]["clipped"]
    assert od.can_move(obs[0])

    tr = od.Tracker()
    for k in range(10):
        s = tr.update([(1.8, 0.9 - 0.1 * k)], k * 0.1, [False])[0]
    assert not s["moving"] and s["speed_mps"] == 0.0
    # Once fully in view it is free to be called moving again.
    for k in range(10, 14):
        s = tr.update([(1.8, 0.9 - 0.1 * k)], k * 0.1, [True])[0]
    assert s["moving"]


def test_can_move_rules():
    body = {"clipped": False, "extent_m": 0.4, "min": [2, 0, 0.0], "max": [2.3, 0.4, 1.7]}
    assert od.can_move(body)
    assert not od.can_move({**body, "clipped": True})
    assert not od.can_move({**body, "extent_m": 4.2})            # shelving: longer than any vehicle
    # 3 m long AND 1.7 m tall is a forklift-sized mover (large-mover rule,
    # test_large_mover_rule_admits_tall_long_clusters_only); flat and long is not.
    assert od.can_move({**body, "extent_m": 3.0})
    assert not od.can_move({**body, "extent_m": 3.0, "max": [2.3, 0.4, 0.9]})
    # Shelf deck at camera height, edge-on: 1 m up but 7 cm top to bottom.
    assert not od.can_move({**body, "min": [2, 0, 0.97], "max": [2.8, 0.4, 1.04]})


def test_flat_deck_at_camera_height_cannot_move():
    deck = ((1.6, -0.4, 0.95), (2.4, 0.4, 1.02))
    depth, R, t = render([deck], tilt_deg=0)
    obs, _, _ = od.detect(depth, K, R, t, {**CFG, "min_cluster_height_m": 0.1})
    assert obs and not any(od.can_move(o) for o in obs)


def test_object_at_far_range_limit_is_clipped():
    """Live false positive: an upright straddling max_range_m, revealed bit by
    bit as the robot drives toward it."""
    # Side face of a rack running away from the robot, from 3.6 m to past the
    # 4.5 m crop: only its near part is inside the window.
    far = ((3.6, 0.6, 0.0), (5.5, 0.75, 1.8))
    depth, R, t = render([far], tilt_deg=0, cam_z=1.0)
    obs, _, _ = od.detect(depth, K, R, t, {**CFG, "max_range_m": 4.5})
    # The grazing face is sparse, so it may come out as several clusters; the
    # ones reaching the crop are the ones that slide.
    at_limit = [o for o in obs if o["max"][0] >= 4.2]
    assert at_limit and all(o["clipped"] and not od.can_move(o) for o in at_limit)
    near = ((2.0, 0.6, 0.0), (2.8, 0.75, 1.8))
    depth, R, t = render([near], tilt_deg=0, cam_z=1.0)
    obs, _, _ = od.detect(depth, K, R, t, {**CFG, "max_range_m": 4.5})
    assert obs and not any(o["clipped"] for o in obs)


def test_centroid_jump_restarts_track_instead_of_moving():
    tr = od.Tracker()
    for k in range(20):
        s = tr.update([(2.0, 0.0)], k * 0.03)[0]
    assert s["hits"] == 20 and not s["moving"]
    # Cluster merges with a neighbour: centroid jumps 0.3 m in one 0.03 s frame.
    s = tr.update([(2.0, 0.3)], 20 * 0.03)[0]
    assert not s["moving"] and s["speed_mps"] == 0.0 and s["hits"] == 1
    # A real walker at 1.2 m/s on the same 0.03 s cadence still gets through.
    tr = od.Tracker()
    for k in range(12):
        s = tr.update([(2.0, 1.0 - 1.2 * k * 0.03)], k * 0.03)[0]
    assert s["moving"]


# -- Kalman tracker, prediction, predicted cloud (v2, 2026-11-04) -------------------

def test_kf_velocity_converges_and_predicts_ahead():
    tr = od.Tracker()
    s = None
    for k in range(10):
        s = tr.update([(2.0, 1.0 - 1.0 * k * 0.1)], k * 0.1)[0]
    assert s["vel"][1] == pytest.approx(-1.0, abs=0.1) and abs(s["vel"][0]) < 0.1
    # pred = pos + v * h, at the configured horizons
    assert [h for h, _, _ in s["pred"]] == od.DEFAULTS["pred_horizons_s"]
    for h, x, y in s["pred"]:
        assert x == pytest.approx(s["pos_w"][0] + s["vel"][0] * h, abs=4e-3)  # 3-dp rounding
        assert y == pytest.approx(s["pos_w"][1] + s["vel"][1] * h, abs=4e-3)
    # the filter's position uncertainty is small and well formed
    sxx, sxy, syy = s["cov"]
    assert 0 < sxx < 0.01 and 0 < syy < 0.01 and sxy * sxy <= sxx * syy + 1e-9


def test_kf_averages_centroid_jitter_instead_of_trusting_one_frame():
    """1 cm jitter at 10 Hz is 0.1 m/s frame to frame; the filter must not."""
    rng = np.random.default_rng(1)
    tr = od.Tracker()
    speeds = []
    for k in range(40):
        x, y = 2.0 + rng.normal(0, 0.01), 0.5 + rng.normal(0, 0.01)
        speeds.append(tr.update([(x, y)], k * 0.1)[0]["speed_mps"])
    assert max(speeds[10:]) < od.DEFAULTS["moving_speed_mps"]


def test_kf_mahalanobis_gate_rejects_an_outlier_near_a_confident_track():
    tr = od.Tracker()
    for k in range(20):
        tid = tr.update([(2.0, 0.0)], k * 0.1)[0]["track_id"]
    # 0.5 m away is inside track_gate_m but many sigma for a settled track:
    # a new object, not this one moving
    other = tr.update([(2.0, 0.5)], 2.0)[0]["track_id"]
    assert other != tid


def test_kf_non_movable_observation_zeroes_velocity_then_recovers():
    tr = od.Tracker()
    s = None
    for k in range(8):
        s = tr.update([(2.0, 1.0 - k * 0.1)], k * 0.1, [True])[0]
    assert s["speed_mps"] > 0.5
    s = tr.update([(2.0, 0.2)], 0.8, [False])[0]
    assert s["speed_mps"] == 0.0 and not s["moving"]
    for k in range(9, 16):
        s = tr.update([(2.0, 1.0 - k * 0.1)], k * 0.1, [True])[0]
    assert s["moving"] and s["vel"][1] == pytest.approx(-1.0, abs=0.15)


def test_large_mover_rule_admits_tall_long_clusters_only():
    forklift = {"clipped": False, "extent_m": 2.6, "min": [2, -0.6, 0.0], "max": [4.6, 0.6, 2.1]}
    deck = {"clipped": False, "extent_m": 2.6, "min": [2, -0.6, 0.9], "max": [4.6, 0.6, 1.3]}
    rack = {"clipped": False, "extent_m": 4.2, "min": [2, -0.6, 0.0], "max": [6.2, 0.6, 2.4]}
    assert od.can_move(forklift)
    assert not od.can_move(deck)           # long and flat: a shelf deck
    assert not od.can_move(rack)           # longer than any vehicle
    assert not od.can_move({**forklift, "clipped": True})
    assert not od.can_move(forklift, {"large_mover_min_z_m": 2.5})


def test_predicted_cloud_sweeps_moving_tracks_and_is_empty_otherwise():
    tr = od.Tracker()
    s = None
    for k in range(10):
        s = tr.update([(2.0, 1.0 - 1.0 * k * 0.1)], k * 0.1)[0]
    assert s["moving"]
    obs = [{"extent_m": 0.4}]
    pts = od.predicted_cloud_points([s], obs)
    assert len(pts) > 20
    # the ribbon runs from the track toward where it is going (-y), 1.5 s ahead
    assert pts[:, 1].min() == pytest.approx(s["pos_w"][1] - 1.5 - 0.25, abs=0.15)
    assert pts[:, 1].max() <= s["pos_w"][1] + 0.3
    assert abs(pts[:, 0] - 2.0).max() <= 0.3
    # grid points, deduplicated
    assert len({(round(float(x), 3), round(float(y), 3)) for x, y in pts}) == len(pts)
    # a static track contributes nothing
    still = {**s, "moving": False}
    assert len(od.predicted_cloud_points([still], obs)) == 0
    assert od.predicted_cloud_points([], []).shape == (0, 2)
    # a forklift's half extent widens the ribbon
    wide = od.predicted_cloud_points([s], [{"extent_m": 2.6}])
    assert np.ptp(wide[:, 0]) > np.ptp(pts[:, 0]) + 1.0


def test_payload_carries_prediction_fields():
    tr = od.Tracker()
    s = tr.update([(1.0, 0.0)], 0.0)[0]
    assert set(s) >= {"track_id", "pos_w", "vel", "speed_mps", "cov", "pred", "moving", "hits",
                      "pred_cov", "cov4", "confirmed"}
    p = od.build_payload([s], stamp=1.0, frame="robot_0/base_link", floor_z=0.0,
                         width=848, height=480, world_frame="robot_0/odom")
    assert p["obstacles"][0]["pred"][0][0] == 0.5
    assert p["coasted"] == []


# -- what sharing needs: prediction covariance, coasting (2026-12-06) ---------------

def _walker(tr, n=12, dt=0.1, v=1.0):
    s = None
    for k in range(n):
        s = tr.update([(2.0, 1.0 - v * k * dt)], k * dt)[0]
    return s, (n - 1) * dt


def test_pred_cov_is_the_filter_propagation_and_grows_with_horizon():
    tr = od.Tracker()
    s, _ = _walker(tr)
    assert s["confirmed"] and len(s["cov4"]) == 10
    P = od.untri4(s["cov4"])
    assert np.allclose(P, P.T) and np.all(np.linalg.eigvalsh(P) > 0)
    assert s["cov4"][0] == s["cov"][0] and s["cov4"][4] == s["cov"][2]
    x = np.array(s["pos_w"] + s["vel"])
    last = s["cov"][0]
    for h, (pxx, pxy, pyy) in zip(od.DEFAULTS["pred_horizons_s"], s["pred_cov"]):
        _, Ph = od.cv_predict(x, P, h, od.DEFAULTS["kf_accel_sigma"])
        assert pxx == pytest.approx(Ph[0, 0], abs=2e-3)
        assert pyy == pytest.approx(Ph[1, 1], abs=2e-3)
        assert pxx > last
        last = pxx
    # 1 m/s^2 of unknown acceleration over 1.5 s is over a metre of sigma
    assert math.sqrt(s["pred_cov"][-1][0]) > 1.0


def test_new_track_is_not_confirmed():
    tr = od.Tracker()
    assert not tr.update([(1.0, 0.0)], 0.0)[0]["confirmed"]


def test_unseen_mover_coasts_with_growing_covariance_then_expires():
    tr = od.Tracker()
    s, t = _walker(tr)
    assert tr.coasted(t) == []                      # seen this frame
    # the walker steps out of view: frames with no detection at all
    assert tr.update([], t + 0.1) == []
    c1 = tr.coasted(t + 0.1)
    assert len(c1) == 1 and c1[0]["track_id"] == s["track_id"] and c1[0]["coasting"]
    assert c1[0]["pos_w"][1] == pytest.approx(s["pos_w"][1] - 0.1, abs=0.03)
    assert c1[0]["age_s"] == pytest.approx(0.1)
    tr.update([], t + 0.6)
    c2 = tr.coasted(t + 0.6)
    assert c2[0]["pos_w"][1] == pytest.approx(s["pos_w"][1] - 0.6, abs=0.1)
    assert c2[0]["cov"][0] > c1[0]["cov"][0] > s["cov"][0]
    # past track_max_age_s the track is gone, and so is the coast
    tr.update([], t + 1.2)
    assert tr.coasted(t + 1.2) == []


def test_static_and_unconfirmed_tracks_do_not_coast():
    tr = od.Tracker()
    for k in range(8):
        tr.update([(2.0, 1.0)], k * 0.1)            # a shelf: confirmed, not moving
    tr.update([], 0.8)
    assert tr.coasted(0.8) == []
    tr = od.Tracker()
    for k in range(3):
        tr.update([(2.0, 1.0 - k * 0.1)], k * 0.1)  # moving, but only 3 hits
    tr.update([], 0.3)
    assert tr.coasted(0.3) == []


def test_coast_s_shortens_the_coast():
    tr = od.Tracker({"coast_s": 0.3})
    _, t = _walker(tr)
    tr.update([], t + 0.2)
    assert len(tr.coasted(t + 0.2)) == 1
    tr.update([], t + 0.5)
    assert tr.coasted(t + 0.5) == []


# --- yield_speed: stop short of a crossing mover's lane ---------------------

def test_yield_caps_speed_for_a_mover_about_to_cross_ahead():
    # A walker 1.5 m ahead and 2.5 m to the right, heading left across the path.
    cap = od.yield_speed([(1.5, -2.5, 0.0, 1.1, 0.25)])
    assert cap is not None and cap < 0.5
    # The lane's near edge is at x = 1.5 - (0.25 + 0.32 + 0.25); the cap is the
    # speed the robot can stop from before the standoff.
    room = 1.5 - 0.82 - 0.15
    assert cap == pytest.approx(math.sqrt(2 * 0.2 * room), abs=1e-6)
    # Farther back there is room to stop from cruise: no cap yet.
    assert od.yield_speed([(2.5, -2.5, 0.0, 1.1, 0.25)]) is None


def test_yield_cap_tightens_to_a_creep_at_the_lane_edge():
    far = od.yield_speed([(1.5, -2.0, 0.0, 1.1, 0.25)])
    near = od.yield_speed([(1.2, -2.0, 0.0, 1.1, 0.25)])
    at_edge = od.yield_speed([(0.9, -2.0, 0.0, 1.1, 0.25)])
    assert far > near > at_edge
    assert at_edge == pytest.approx(od.DEFAULTS["yield_creep_mps"])


def test_yield_ignores_movers_that_are_no_crossing_threat():
    assert od.yield_speed([]) is None
    # Walking away: already past the robot's path.
    assert od.yield_speed([(2.0, 1.5, 0.0, 1.1, 0.25)]) is None
    # Too far along its line to be here inside the horizon.
    assert od.yield_speed([(2.0, -8.0, 0.0, 1.1, 0.25)]) is None
    # A lane beyond the lookahead.
    assert od.yield_speed([(6.0, -2.0, 0.0, 1.1, 0.25)]) is None
    # Head-on and being followed: not a crossing.
    assert od.yield_speed([(3.0, 0.1, -1.1, 0.0, 0.25)]) is None
    assert od.yield_speed([(3.0, 0.1, 1.1, 0.2, 0.25)]) is None
    # Not moving.
    assert od.yield_speed([(2.0, -2.5, 0.0, 0.1, 0.25)]) is None


def test_yield_does_not_stop_a_robot_that_is_already_in_the_lane():
    # The lane spans x in (-0.32, 1.32): stopping now would park on the line.
    assert od.yield_speed([(0.5, -2.0, 0.0, 1.1, 0.25)]) is None


def test_yield_lets_the_robot_through_when_it_clears_well_before_the_mover():
    # Slow mover a long way down its line: the robot is out the far side first.
    assert od.yield_speed([(0.9, -3.4, 0.0, 0.3, 0.25)], {"yield_horizon_s": 12.0}) is None
    # The same mover close by is a threat.
    assert od.yield_speed([(0.9, -1.5, 0.0, 0.3, 0.25)], {"yield_horizon_s": 12.0}) is not None


def test_yield_lane_width_is_capped_for_a_long_vehicle():
    # A forklift cluster 3 m long: the lane uses yield_max_radius_m, not 1.5 m.
    cap = od.yield_speed([(2.0, -3.0, 0.0, 2.0, 1.5)])
    room = 2.0 - (0.9 + 0.32 + 0.25) - 0.15
    assert cap == pytest.approx(math.sqrt(2 * 0.2 * room), abs=1e-6)

# -- multi-mode look-ahead (mover_predict) ------------------------------------------


def _walker_state(pos=(0.0, 0.0), vel=(1.0, 0.0), moving=True, hits=10):
    return {"track_id": 1, "pos_w": list(pos), "vel": list(vel), "cov": [0.01, 0.0, 0.01],
            "moving": moving, "hits": hits}


def test_static_cells_drops_the_movers_own_points_and_grows_the_rest():
    wall = np.array([[2.0, y] for y in np.arange(-1.0, 1.0, 0.1)])
    body = np.array([[0.05, 0.0], [-0.1, 0.1], [0.3, -0.2]])
    cells = od.static_cells(np.vstack([wall, body]), [_walker_state()], [{"extent_m": 0.5}])
    assert (20, 0) in cells and (19, 0) in cells and (21, 0) in cells   # the wall, grown a cell
    assert (0, 0) not in cells and (3, -2) not in cells                 # the walker itself
    assert od.static_cells(body, [_walker_state()], [{"extent_m": 0.5}]) == set()


def test_moving_tracks_get_modes_that_stop_at_the_wall_they_can_see():
    wall = np.array([[2.0, y] for y in np.arange(-3.0, 3.0, 0.1)])
    walker, shelf = _walker_state(), _walker_state(pos=(2.0, 0.0), vel=(0.0, 0.0), moving=False)
    states = [walker, shelf]
    od.mode_predictions(states, [{"extent_m": 0.5}, {"extent_m": 6.0}], wall)
    assert "modes" not in shelf
    kinds = [m["kind"] for m in walker["modes"]]
    assert kinds[:2] == ["cv", "stop"] and "turn_left" in kinds and "turn_right" in kinds
    cv = walker["modes"][0]
    assert cv["pts"][-1][0] == 4.0 and len(cv["pts"][0]) == 4
    assert max(p[1] for p in cv["pts"]) < 2.0          # not through the wall
    assert abs(sum(m["w"] for m in walker["modes"]) - 1.0) < 0.01


def test_modes_can_be_switched_off_and_wait_for_enough_hits():
    st = _walker_state()
    od.mode_predictions([st], [{"extent_m": 0.5}], np.zeros((0, 2)), {"pred_modes": False})
    assert "modes" not in st
    new = _walker_state(hits=2)
    od.mode_predictions([new], [{"extent_m": 0.5}], np.zeros((0, 2)))
    assert "modes" not in new
    od.mode_predictions([st], [{"extent_m": 0.5}], np.zeros((0, 2)))
    assert [m["kind"] for m in st["modes"]] == ["cv", "stop"]   # no points: no walls, no openings
