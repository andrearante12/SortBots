"""splat/realign.py: loop closures RTAB-Map missed, recovered from the DB's features.

A synthetic map with what a real one has: a room of landmarks, each with a 32-byte
descriptor; a robot that drives a square twice with yaw drift in its odometry; per
keyframe a Feature row for every landmark in view (its position in base_link, its
descriptor with a few bits flipped). No closure links at all, as on seh6040_4, where
RTAB-Map's vocabulary never matched the second pass to the first. numpy + sqlite3.
"""
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("PIL")
pytest.importorskip("scipy")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
sys.path.insert(0, str(REPO / "tests"))

import realign as A  # noqa: E402
import rtabmap_db as R  # noqa: E402
from splat_rtabmap_db_test import make_db, pose  # noqa: E402

RNG = np.random.default_rng(7)
# Landmarks on the walls of a 12 x 12 m room around the 4 m square the robot drives.
N_LM = 1500
_side = RNG.integers(0, 4, N_LM)
_u, _z = RNG.uniform(-4, 8, N_LM), RNG.uniform(0.1, 2.2, N_LM)
LM = np.stack([np.where(_side == 0, -4.0, np.where(_side == 1, 8.0, _u)),
               np.where(_side == 2, -4.0, np.where(_side == 3, 8.0, _u)), _z], axis=1)
LM_DESC = RNG.integers(0, 256, (N_LM, 32), dtype=np.uint8)


def square(laps=2, drift_deg=1.5):
    """(ground truth, drifting odometry): a node every 0.5 m round a 4 m square."""
    gt, nid = {}, 1
    for _ in range(laps):
        for side in range(4):
            for k in range(8):
                yaw = side * math.pi / 2
                x0, y0 = [(0, 0), (4, 0), (4, 4), (0, 4)][side]
                gt[nid] = pose(x0 + 0.5 * k * math.cos(yaw), y0 + 0.5 * k * math.sin(yaw), yaw)
                nid += 1
    ids = sorted(gt)
    odom = {ids[0]: gt[ids[0]]}
    for a, b in zip(ids, ids[1:]):
        odom[b] = odom[a] @ (np.linalg.inv(gt[a]) @ gt[b]) @ pose(0, 0, math.radians(drift_deg))
    return gt, odom


def add_features(db, gt, *, desc=LM_DESC, noise=0.005, flips=6, seed=1):
    """A Feature row per landmark in front of the robot (within 8 m, +-45 deg)."""
    rng = np.random.default_rng(seed)
    con = sqlite3.connect(db)
    con.execute("""CREATE TABLE Feature (node_id INTEGER, word_id INTEGER, pos_x FLOAT, pos_y FLOAT,
                   size INTEGER, dir FLOAT, response FLOAT, octave INTEGER, depth_x FLOAT,
                   depth_y FLOAT, depth_z FLOAT, descriptor_size INTEGER, descriptor BLOB)""")
    for nid, T in gt.items():
        p = (LM - T[:3, 3]) @ T[:3, :3]                         # landmarks in base_link
        seen = np.nonzero((p[:, 0] > 0.3) & (np.linalg.norm(p, axis=1) < 8)
                          & (np.abs(np.arctan2(p[:, 1], p[:, 0])) < math.radians(45)))[0]
        for k in seen:
            d = np.unpackbits(desc[k])
            d[rng.integers(0, 256, flips)] ^= 1                 # the same corner never describes twice alike
            x, y, z = p[k] + rng.normal(0, noise, 3)
            # word ids never repeat between keyframes: the vocabulary is what missed the revisit
            con.execute("INSERT INTO Feature VALUES (?,?,0,0,3,-1,0,0,?,?,?,32,?)",
                        (nid, nid * 10000 + int(k), x, y, z, np.packbits(d).tobytes()))
    con.commit()
    con.close()


def odom_links(odom):
    ids = sorted(odom)
    return [(b, a, R.NEIGHBOR, np.linalg.inv(odom[b]) @ odom[a]) for a, b in zip(ids, ids[1:])]


def build(tmp_path, gt, odom, **kw):
    db = tmp_path / "m.db"
    make_db(db, odom, odom_links(odom))
    add_features(db, gt, **kw)
    return db


def ate(P, gt):
    return max(np.linalg.norm(P[i][:3, 3] - gt[i][:3, 3]) for i in gt)


# Keyframes here are stamped one second apart (make_db), 32 to a lap.
CFG = {"min_gap_s": 20, "radius_m": 6.0}


def test_registration_recovers_the_transform_between_two_views(tmp_path):
    gt, odom = square()
    con = R.connect(build(tmp_path, gt, odom))
    feats = A.load_features(con, gt)
    con.close()
    assert len(feats) == len(gt) and all(f[1].shape[1] == 256 for f in feats.values())
    a, b = 3, 35                                               # the same spot, a lap apart
    T, inliers, matches = A.register(feats[a], feats[b], np.random.default_rng(0), A.DEFAULTS)
    np.testing.assert_allclose(T, np.linalg.inv(gt[a]) @ gt[b], atol=0.02)
    assert inliers >= 30 and matches >= inliers
    # different places, facing different walls: nothing to agree on
    assert A.register(feats[3], feats[12], np.random.default_rng(0), A.DEFAULTS) is None


def test_second_lap_is_pulled_onto_the_first(tmp_path):
    gt, odom = square()
    con = R.connect(build(tmp_path, gt, odom))
    lines = []
    poses, nodes, s = R.graph_poses(con, log=lines.append, source="optimized", realign=CFG)
    con.close()
    assert ate(odom, gt) > 1.0                                 # the setup really drifts
    assert ate(poses, gt) < 0.15, ate(poses, gt)
    r = s["realign"]
    assert r["closures"] >= 10 and r["was_off_m"] > 0.3 and r["residual_m"] < 0.03
    assert s["loop_closures"] == r["closures"] and s["links"] == len(gt) - 1 + r["closures"]
    assert any("realign:" in ln and "closures between keyframes" in ln for ln in lines)
    np.testing.assert_allclose(poses[1], odom[1], atol=1e-9)   # the root stays put


def test_off_by_default_and_ignored_by_odometry(tmp_path):
    gt, odom = square()
    con = R.connect(build(tmp_path, gt, odom))
    for kw in ({}, {"realign": None}, {"realign": {**CFG, "enabled": False}},
               {"source": "odometry", "realign": CFG}):
        poses, _, s = R.graph_poses(con, **{"source": "optimized", **kw})
        assert "realign" not in s, kw
        assert ate(poses, gt) > 1.0, kw
    con.close()


def test_auto_takes_the_realigned_graph(tmp_path):
    # No closure in the DB at all: `auto` used to return the odometry chain untouched.
    gt, odom = square()
    con = R.connect(build(tmp_path, gt, odom))
    poses, _, s = R.graph_poses(con, source="auto", realign=CFG)
    con.close()
    assert s["poses"] == "optimized" and s["realign"]["closures"] >= 10
    assert ate(poses, gt) < 0.15


def test_one_pass_is_left_alone(tmp_path):
    # Half a lap: no keyframe is min_gap_s after another, so there is nothing to try.
    # (A whole lap is NOT this case: it ends where it began, and that loop gets closed.)
    gt, odom = square(laps=1)
    gt = {i: gt[i] for i in range(1, 17)}
    odom = {i: odom[i] for i in gt}
    con = R.connect(build(tmp_path, gt, odom))
    poses, _, s = R.graph_poses(con, source="optimized", realign=CFG)
    con.close()
    assert s["realign"] == {"registered": 0, "closures": 0}
    for i in gt:
        np.testing.assert_allclose(poses[i], odom[i], atol=1e-9)


def test_one_lap_that_ends_at_its_start_is_closed(tmp_path):
    gt, odom = square(laps=1)
    con = R.connect(build(tmp_path, gt, odom))
    poses, _, s = R.graph_poses(con, source="optimized", realign=CFG)
    con.close()
    assert s["realign"]["closures"] >= 3
    assert ate(poses, gt) < 0.5 * ate(odom, gt)


def test_a_db_without_features_is_left_alone(tmp_path):
    gt, odom = square()
    make_db(tmp_path / "m.db", odom, odom_links(odom))
    con = R.connect(tmp_path / "m.db")
    poses, _, s = R.graph_poses(con, source="optimized", realign=True)
    con.close()
    assert s["realign"] == {"registered": 0, "closures": 0}
    np.testing.assert_allclose(poses[40], odom[40], atol=1e-9)


def test_lookalike_descriptors_in_other_places_make_no_closure(tmp_path):
    # Every landmark shares one descriptor (a tiled floor, a wall of identical boxes):
    # the ratio test has nothing to choose between, so nothing may be registered.
    gt, odom = square()
    same = np.repeat(LM_DESC[:1], N_LM, axis=0)
    con = R.connect(build(tmp_path, gt, odom, desc=same))
    poses, _, s = R.graph_poses(con, source="optimized", realign=CFG)
    con.close()
    assert s["realign"]["closures"] == 0
    np.testing.assert_allclose(poses[40], odom[40], atol=1e-9)


def test_registrations_that_disagree_are_dropped(tmp_path):
    gt, odom = square()
    con = R.connect(build(tmp_path, gt, odom))
    P, nodes, _ = R.graph_poses(con, source="optimized")
    links = [l for l in R.read_links(con)]
    found = A.find_closures(con, P, nodes, links, CFG)
    con.close()
    assert len(found) >= 10
    # one false match: right features, wrong place by a metre
    bad = dict(found[0])
    bad["T"] = found[0]["T"] @ pose(1.0, 0.5, 0.3)
    solved = R.optimize_graph(P, links + found[1:] + [bad], 1, iters=60)
    err = A._link_error(solved, bad)
    assert err[0] > A.DEFAULTS["max_residual_m"]              # the others outvote it
    assert all(A._link_error(solved, l)[0] < A.DEFAULTS["max_residual_m"] for l in found[1:])


# -- planar: the robot drives on a floor ---------------------------------------------------

def test_planar_holds_the_height_between_closures(tmp_path):
    # Odometry that also sinks and pitches, as visual odometry did on seh6040_4 (1.09 m
    # under its start by the end). The closures fix where the laps meet; planar fixes
    # the height everywhere else.
    gt, _ = square()
    ids = sorted(gt)
    sink = np.eye(4)
    sink[2, 3] = -0.02
    c, s_ = math.cos(math.radians(0.4)), math.sin(math.radians(0.4))
    sink[:3, :3] = [[c, 0, s_], [0, 1, 0], [-s_, 0, c]]           # a little pitch every step
    odom = {ids[0]: gt[ids[0]]}
    for a, b in zip(ids, ids[1:]):
        odom[b] = odom[a] @ (np.linalg.inv(gt[a]) @ gt[b]) @ pose(0, 0, math.radians(1.0)) @ sink
    assert min(T[2, 3] for T in odom.values()) < -0.5             # the setup really sinks
    con = R.connect(build(tmp_path, gt, odom))
    flat, _, s = R.graph_poses(con, source="optimized", realign={**CFG, "dense": False})
    loose, _, _ = R.graph_poses(con, source="optimized",
                                realign={**CFG, "dense": False, "planar": False})
    con.close()
    zf = [abs(T[2, 3]) for T in flat.values()]
    zl = [abs(T[2, 3]) for T in loose.values()]
    assert max(zf) < 0.05 and max(zf) < 0.5 * max(zl), (max(zf), max(zl))
    assert s["realign"]["height_m"][0] > -0.05 and s["realign"]["height_m"][1] < 0.05
    assert ate(flat, gt) < 0.2


def test_planar_links_weigh_height_and_tilt_only():
    P = {1: pose(0, 0, 0), 2: pose(2, 1, 0.7)}
    P[2][2, 3] = 0.4                                              # 40 cm up
    (l,) = A.planar_links(P, 1, A.DEFAULTS)
    assert (l["from"], l["to"]) == (1, 2)
    np.testing.assert_allclose(l["T"], pose(2, 1, 0.7), atol=1e-12)    # x, y, yaw as they are
    d = np.diag(l["info"])
    assert d[0] == d[1] == d[5] == 0 and d[2] > 0 and d[3] > 0 and d[4] > 0
    solved = R.optimize_graph(P, [l], 1)
    assert abs(solved[2][2, 3]) < 1e-6                            # brought down to the floor
    np.testing.assert_allclose(solved[2][:2, 3], (2, 1), atol=1e-6)    # and not moved across it


# -- dense: depth against depth ------------------------------------------------------------

def _corner(n=4000, seed=3):
    """Points and normals on a floor and two walls meeting at a corner."""
    rng = np.random.default_rng(seed)
    a, b = rng.uniform(0.2, 3, n), rng.uniform(0.2, 3, n)
    k = rng.integers(0, 3, n)
    P = np.where(k[:, None] == 0, np.stack([a, b, 0 * a], 1),
                 np.where(k[:, None] == 1, np.stack([a, 0 * a, b], 1), np.stack([0 * a, a, b], 1)))
    N = np.eye(3)[[2, 1, 0]][k]
    return P, N


def _tree(P):
    from scipy.spatial import cKDTree
    return cKDTree(P)


def test_icp_recovers_a_small_misalignment_on_a_corner():
    dst, n = _corner()
    true = pose(0.06, -0.04, math.radians(3))
    true[2, 3] = 0.05
    src = (dst[::3] - true[:3, 3]) @ true[:3, :3]                 # the same surfaces, seen from b
    T, overlap, rms, H = A.icp(dst, n, _tree(dst), src, np.eye(4), A.DEFAULTS)
    np.testing.assert_allclose(T, true, atol=0.005)
    assert overlap > 0.9 and rms < 0.003
    assert np.linalg.eigvalsh(H).min() > 1e-3                     # three planes pin all six


def test_icp_on_a_floor_alone_does_not_invent_a_slide():
    rng = np.random.default_rng(5)
    dst = np.stack([rng.uniform(0, 3, 3000), rng.uniform(0, 3, 3000), np.zeros(3000)], 1)
    n = np.tile([0.0, 0.0, 1.0], (3000, 1))
    start = pose(0.1, 0.1, 0.0)                                   # 10 cm along the floor
    start[2, 3] = 0.04                                            # and 4 cm off it
    src = dst[::3] + [0.5, 0.5, 0.0]
    src = src[(src[:, 0] < 2.7) & (src[:, 1] < 2.7)]
    T, _, rms, H = A.icp(dst, n, _tree(dst), src, start, A.DEFAULTS)
    assert abs(T[2, 3]) < 0.002                                   # the height is measured...
    np.testing.assert_allclose(T[:2, 3], (0.1, 0.1), atol=0.005)  # ...the slide is left where it was
    w = np.linalg.eigvalsh(H)
    assert w[2] < 1e-6 * w[-1]                                    # and three directions carry no weight


def test_cloud_normals_face_the_camera_and_skip_depth_edges():
    depth = np.full((48, 64), 2.0, np.float32)
    depth[:, 40:] = 3.0                                           # a step: a box in front of a wall
    cal = {"fx": 50.0, "fy": 50.0, "cx": 32.0, "cy": 24.0,
           "local": np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 1.19], [0, 0, 0, 1]], float)}
    P, n = A.cloud(depth, cal, 2, 4.0, True)
    assert len(P) > 300
    np.testing.assert_allclose(np.abs(n @ [1.0, 0, 0]), 1.0, atol=1e-6)   # walls square to the robot's +x
    assert set(np.round(P[:, 0], 3)) == {2.0, 3.0}                # both surfaces are there...
    full, _ = A.cloud(depth, cal, 2, 4.0, False)
    assert len(P) < len(full)                                     # ...minus the points beside the step


# -- RTAB-Map's own closures: a false one is voted out ---------------------------------------

def _lap_closures(gt, laps_apart=32, every=4):
    """True closures from the second lap to the first, as RTAB-Map stores them (new -> old)."""
    return [(b, b - laps_apart, R.GLOBAL_CLOSURE, np.linalg.inv(gt[b]) @ gt[b - laps_apart])
            for b in range(laps_apart + 1, 2 * laps_apart + 1, every)]


# one false match: lap 2's corner tied to the wrong side of the square
def _false_closure(gt):
    return (40, 20, R.GLOBAL_CLOSURE, np.linalg.inv(gt[40]) @ gt[20] @ pose(1.0, 0.0, 0.4))


def _solved(tmp_path, name, odom, links, **kw):
    db = tmp_path / name
    make_db(db, odom, odom_links(odom) + links)
    con = R.connect(db)
    lines = []
    P, _, s = R.graph_poses(con, log=lines.append, source="optimized", **kw)
    con.close()
    return P, s, lines


def _max_apart(P, Q):
    return max(np.linalg.norm(P[i][:3, 3] - Q[i][:3, 3]) for i in P)


def test_a_false_rtabmap_closure_is_dropped_and_the_rest_kept(tmp_path):
    gt, odom = square()
    good = _lap_closures(gt)
    ref, _, _ = _solved(tmp_path, "ref.db", odom, good)                     # the true closures only
    raw, _, _ = _solved(tmp_path, "raw.db", odom, good + [_false_closure(gt)])  # realign off: all kept
    P, s, lines = _solved(tmp_path, "m.db", odom, good + [_false_closure(gt)], realign=CFG)
    assert s["rtabmap_closures_dropped"] == 1 and s["loop_closures"] == len(good)
    assert any("prune: 1 of RTAB-Map's" in ln for ln in lines)
    assert _max_apart(P, ref) < 1e-3 and _max_apart(raw, ref) > 0.1


def test_rtabmap_closures_that_agree_are_all_kept(tmp_path):
    gt, odom = square()
    ref, _, _ = _solved(tmp_path, "ref.db", odom, _lap_closures(gt))
    P, s, _ = _solved(tmp_path, "m.db", odom, _lap_closures(gt), realign=CFG)
    assert "rtabmap_closures_dropped" not in s and _max_apart(P, ref) < 1e-6


def test_pruning_can_be_turned_off(tmp_path):
    gt, odom = square()
    _, s, _ = _solved(tmp_path, "m.db", odom, _lap_closures(gt) + [_false_closure(gt)],
                      realign={**CFG, "prune_rtabmap": False})
    assert "rtabmap_closures_dropped" not in s


def test_more_disagreeing_than_prune_max_frac_drops_none():
    gt, odom = square()
    info = np.diag([1000.0] * 3 + [100.0] * 3)
    links = [{"from": f, "to": t, "type": typ, "T": T, "info": info}
             for f, t, typ, T in odom_links(odom) + _lap_closures(gt) + [_false_closure(gt)]]
    P = R.optimize_graph(odom, links, 1)
    P2, kept, dropped = A.prune_rtabmap_closures(P, links, 1, {"prune_max_frac": 0.0})
    assert dropped == [] and kept is links and P2 is P
    _, kept, dropped = A.prune_rtabmap_closures(P, links, 1)
    assert len(dropped) == 1 and len(kept) == len(links) - 1
