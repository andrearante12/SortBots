"""nodes/zone_grid.py and zone_survey.py's pure parts (Sequencer, Survey), on synthetic depth.

The camera is where the real one is (1.23 m up, 9.6 cm behind base_link's origin) and tilted
the way the survey tilts it; tests/_raycast.py renders floor and boxes. No ROS.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "nodes"))
sys.path.insert(0, str(REPO / "tests"))

import zone_grid as zg  # noqa: E402
import zone_survey as zs  # noqa: E402
from _raycast import R_MAP_OPT, _render, _yaw  # noqa: E402

W, H = 212, 120
# ~69 x 42 deg, the D435's colour view that depth is aligned to
K = (W / 2 / math.tan(math.radians(34.5)), H / 2 / math.tan(math.radians(21.0)), W / 2, H / 2)
FLOOR = ((-6.0, 6.0), (-6.0, 6.0), (-1.0, 0.0))
CAM = np.array([-0.096, 0.0, 1.232])


def cam_pose(pitch_deg, pan_deg=0.0):
    """base_link <- optical: panned about z, then pitched down."""
    p = math.radians(pitch_deg)
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    R = _yaw(math.radians(pan_deg)) @ Ry @ R_MAP_OPT.astype(np.float64)
    return R, CAM


def T_of(R, c):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, c
    return T


def frame(boxes, pitch_deg=50.0, pan_deg=0.0, noise=0.0, seed=0):
    R, c = cam_pose(pitch_deg, pan_deg)
    d = _render(R, c, [FLOOR, *boxes], K=K, h=H, w=W)
    if noise:
        d = d + np.random.default_rng(seed).normal(0, noise, d.shape).astype(np.float32) * d
    return d, T_of(R, c)


def survey_pts(depth, T, cfg):
    pts, rng = zg.deproject(depth, K, 1, cfg["min_range_m"], cfg["max_range_m"])
    return zg.transform(pts, T), rng


CFG = zg.merged({"stride": 1})


def run_survey(boxes, poses, robot=(0.0, 0.0, 0.0), cfg=CFG, mis_pitch=0.0):
    """A whole survey; mis_pitch is a head-model error: rendered at the true pitch, deprojected
    with the believed one."""
    T_mb = zg.pose_matrix(*robot)
    s = zs.Survey(robot, T_mb, cfg, zs.SURVEY_DEFAULTS)
    for k, (pitch, pan) in enumerate(poses):
        d, _ = frame(boxes, pitch + mis_pitch, pan)
        _, T_believed = frame([], pitch, pan)
        pts, rng = survey_pts(d, T_believed, cfg)
        s.add_frame(pts, rng, robot)
        s.close_pose(k)
    return s


ALL_ROUND = [(50.0, 0.0), (50.0, -45.0), (50.0, -90.0), (50.0, 45.0), (50.0, 90.0)]


def test_bare_floor_is_free_and_fits_flat():
    d, T = frame([])
    pts, rng = survey_pts(d, T, CFG)
    plane = zg.fit_floor(pts, rng, CFG)
    assert plane is not None and abs(plane[2]) < 0.005 and zg.plane_tilt_deg(plane) < 0.3
    floor, obst, cliff = zg.classify(zg.heights(pts, plane), rng, CFG)
    assert obst.sum() == 0 and cliff.sum() == 0 and floor.mean() > 0.95


def test_the_nav_tilt_sees_no_floor_near_the_robot():
    """Why the survey exists: at the nav pitch the nearest floor point is metres out."""
    d, T = frame([], pitch_deg=15.0)
    pts, _ = survey_pts(d, T, zg.merged({"stride": 1, "max_range_m": 10.0}))
    floor = pts[np.abs(pts[:, 2]) < 0.01]
    assert np.hypot(floor[:, 0], floor[:, 1]).min() > 1.5
    d, T = frame([], pitch_deg=50.0)
    pts, _ = survey_pts(d, T, CFG)
    floor = pts[np.abs(pts[:, 2]) < 0.01]
    assert np.hypot(floor[:, 0], floor[:, 1]).min() < 0.45


def test_a_low_box_is_occupied_where_it_is():
    box = ((0.70, 0.80), (-0.10, 0.10), (0.0, 0.05))        # 5 cm tall, 70 cm ahead
    s = run_survey([box], [(50.0, 0.0)])
    st = s.grid.states()
    X, Y = s.grid.centres()
    occ = st == zg.OCCUPIED
    assert occ.any()
    assert X[occ].min() >= 0.65 and X[occ].max() <= 0.85 and np.abs(Y[occ]).max() <= 0.15
    # the nav band's 12 cm floor would miss it entirely
    assert s.fits[0]["obstacle_pts"] > 0


def test_head_model_error_is_taken_out_by_the_floor_fit():
    """2 deg of pitch error tilts the believed floor by 2 deg: ~3.5 cm a metre out, more than
    the near threshold. The fitted floor absorbs it, so the bare floor stays free."""
    s = run_survey([], [(50.0, 0.0)], mis_pitch=2.0)
    assert s.fits[0]["floor_tilt_deg"] == pytest.approx(2.0, abs=0.3)
    assert s.fits[0]["obstacle_pts"] == 0
    d, _ = frame([], 52.0)
    _, T_b = frame([], 50.0)
    pts, rng = survey_pts(d, T_b, CFG)
    _, obst, _ = zg.classify(zg.heights(pts, None), rng, CFG)
    assert obst.sum() > 0      # without the fit, floor reads as obstacle


def test_a_step_down_is_a_cliff():
    floor = ((-6.0, 0.9), (-6.0, 6.0), (-1.0, 0.0))
    pit = ((0.9, 6.0), (-6.0, 6.0), (-1.0, -0.15))         # 15 cm down from 0.9 m on
    T_mb = zg.pose_matrix(0, 0, 0)
    s = zs.Survey((0, 0, 0), T_mb, CFG, zs.SURVEY_DEFAULTS)
    R, c = cam_pose(50.0)
    d = _render(R, c, [floor, pit], K=K, h=H, w=W)
    pts, rng = survey_pts(d, T_of(R, c), CFG)
    s.add_frame(pts, rng, (0, 0, 0))
    s.close_pose(0)
    st = s.grid.states()
    X, _ = s.grid.centres()
    assert (st == zg.CLIFF).any() and X[st == zg.CLIFF].min() >= 0.85


def test_self_box_drops_the_robot_itself():
    body = ((-0.2, 0.2), (-0.38, -0.25), (0.6, 0.9))      # the arm's side of the body, in view
    d, T = frame([body], 60.0, -60.0)
    pts, rng = survey_pts(d, T, CFG)
    keep = zg.outside_box(pts, CFG["self_box"])
    h = zg.heights(pts[keep], None)
    _, obst, _ = zg.classify(h, rng[keep], CFG)
    assert obst.sum() == 0


def test_verdict_all_round_is_ok_and_a_front_only_look_is_not():
    s = run_survey([], ALL_ROUND)
    v = s.result()
    assert v["ok"], v
    assert all(v["sectors"][k]["seen"] >= 0.85 for k in ("front", "left", "right"))
    assert v["sectors"]["rear"]["seen"] < 0.85          # reported, not gated
    v1 = run_survey([], [(50.0, 0.0)]).result()
    assert not v1["ok"] and "not enough seen" in v1["note"]


def test_verdict_contact_fails():
    against = ((0.28, 0.33), (-0.1, 0.1), (0.0, 0.2))     # 5.5 cm off the front bumper
    v = run_survey([against], ALL_ROUND).result()
    assert v["contact"] > 0 and not v["ok"] and "within 10 cm" in v["note"]


def test_verdict_follows_the_robot_pose_in_the_map():
    yaw = math.radians(90)
    box = ((0.70, 0.80), (-0.10, 0.10), (0.0, 0.05))
    T_mb = zg.pose_matrix(2.0, 1.0, yaw)
    s = zs.Survey((2.0, 1.0, yaw), T_mb, CFG, zs.SURVEY_DEFAULTS)
    d, T = frame([box], 50.0)
    pts, rng = survey_pts(d, T, CFG)
    s.add_frame(pts, rng, (2.0, 1.0, yaw))
    s.close_pose(0)
    X, Y = s.grid.centres()
    occ = s.grid.states() == zg.OCCUPIED
    # 70 cm ahead of a robot facing +y is +y in the map
    assert np.abs(X[occ] - 2.0).max() <= 0.15 and (Y[occ] - 1.0).min() >= 0.65
    assert s.result()["sectors"]["front"]["occupied"] > 0


def test_base_moving_fails_the_survey():
    s = zs.Survey((0, 0, 0), zg.pose_matrix(0, 0, 0), CFG, zs.SURVEY_DEFAULTS)
    d, T = frame([])
    pts, rng = survey_pts(d, T, CFG)
    s.add_frame(pts, rng, (0.2, 0.0, 0.0))
    s.close_pose(0)
    v = s.result()
    assert not v["ok"] and "moved" in v["note"]


def test_sequencer_waits_for_the_head_then_takes_frames():
    cfg = dict(zs.SURVEY_DEFAULTS, frames=3, settle_s=0.5)
    seq = zs.Sequencer([{"pan_deg": 0, "tilt_deg": 67}, {"pan_deg": -45, "tilt_deg": 67}], cfg, 0.0)
    d = seq.tick(0.1, (0.0, math.radians(32)))
    assert d["head_cmd"] == pytest.approx((0.0, math.radians(67))) and seq.phase == "move"
    seq.tick(0.5, (0.0, math.radians(66)))
    assert seq.phase == "settle"
    seq.frame()                                 # a frame during the settle doesn't count
    assert not seq.tick(0.8, None)["capture"]
    assert seq.tick(1.1, None)["capture"]
    for _ in range(3):
        seq.frame()
    d = seq.tick(1.2, None)
    assert d["pose_done"] and seq.k == 1 and seq.phase == "move"


def test_sequencer_skips_a_pose_the_head_cant_reach_and_runs_blind_in_the_sim():
    cfg = dict(zs.SURVEY_DEFAULTS, head_timeout_s=2.0, no_head_state_wait_s=1.0)
    seq = zs.Sequencer([{"pan_deg": 0, "tilt_deg": 89}], cfg, 0.0)
    seq.tick(0.1, (0.0, math.radians(80)))
    seq.tick(2.5, (0.0, math.radians(80)))
    assert seq.done and "not there" in seq.notes[0]
    blind = zs.Sequencer([{"pan_deg": 0, "tilt_deg": 67}], cfg, 0.0)
    blind.tick(0.5, None)
    assert blind.phase == "move"
    blind.tick(1.2, None)
    assert blind.phase == "settle"


def test_parse_cmd():
    assert zs.parse_cmd('{"cmd": "survey", "kind": "pick", "zone": "A"}')["zone"] == "A"
    assert zs.parse_cmd('{"cmd": "survey", "kind": "shelf"}') is None
    assert zs.parse_cmd('{"cmd": "cancel"}') == {"cmd": "cancel"}
    assert zs.parse_cmd("nope") is None


def test_config_file_loads_over_the_defaults():
    cfg, gcfg = zs.load_config(REPO / "configs" / "zone_survey.yaml")
    assert len(cfg["poses"]["pick"]) >= 3 and len(cfg["poses"]["drop"]) >= 3
    assert gcfg["verdict"]["gate_sectors"] == ["front", "left", "right"]
    assert gcfg["height"]["far_m"] == 0.12     # the nav band (configs/nav2_real.yaml)


@pytest.mark.parametrize("kind", ["pick", "drop"])
def test_the_configured_head_poses_see_every_gated_sector(kind):
    """The shipped poses pass the gate on bare floor (a drop list that looked left once only saw
    67% of the left sector, found on the Jetson 2026-11-29)."""
    cfg, gcfg = zs.load_config(REPO / "configs" / "zone_survey.yaml")
    gcfg = zg.merged({**gcfg, "stride": 2})
    poses = [(p["tilt_deg"] - 17.0, p["pan_deg"]) for p in cfg["poses"][kind]]   # camera = head tilt - 17
    v = run_survey([], poses, cfg=gcfg).result()
    assert v["ok"], v["note"]


def test_with_wheel_state_odometry_drift_is_reported_not_taken_for_motion():
    """On the robot a turning head moved the VO pose 4 cm / 4 deg with the wheels still."""
    s = zs.Survey((0, 0, 0), zg.pose_matrix(0, 0, 0), CFG, zs.SURVEY_DEFAULTS)
    d, T = frame([])
    pts, rng = survey_pts(d, T, CFG)
    s.add_frame(pts, rng, (0.04, 0.0, math.radians(4)), wheels="idle")
    s.close_pose(0)
    v = s.result()
    assert "moved" not in v["note"] and v["odom_drift"] == {"m": 0.04, "deg": 4.0}
    s2 = zs.Survey((0, 0, 0), zg.pose_matrix(0, 0, 0), CFG, zs.SURVEY_DEFAULTS)
    s2.add_frame(pts, rng, (0.0, 0.0, 0.0), wheels="driving")
    s2.close_pose(0)
    v2 = s2.result()
    assert not v2["ok"] and "wheels drove" in v2["note"]
