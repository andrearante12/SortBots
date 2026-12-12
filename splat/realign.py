"""Loop closures RTAB-Map missed, recovered from the map's own features. numpy + sqlite3.

A map driven past the same place twice is only one map if something ties the second
pass to the first. RTAB-Map's loop detector works on its visual vocabulary, and on the
real robot it can come up empty: seh6040_4 (2026-12-04, 419 keyframes, 304 s) has 44
closures and every one links keyframes under 20 s apart. Nothing joins the way out to
the way back, so the way back rides on visual odometry alone, and by the time the robot
is home the map has it 1.9 m and 15 degrees off (and 1.09 m under the floor). A splat
trained on that holds the room twice, one copy over the other; no filter on the
gaussians can tell which copy is the ghost, because the depth vouches for both.

What the vocabulary missed is still in the database. Every keyframe keeps ~850 ORB
features with their 3D position in base_link (Feature.depth_x/y/z) and their 32-byte
descriptor. The two passes share almost no vocabulary WORDS (2 keyframe pairs over
30 s apart shared 20 or more), but matching the descriptors themselves finds the same
corners. So, for keyframes far apart in time that the current poses put near each other:

  match     mutual nearest descriptors (Hamming), ratio test;
  register  3-point RANSAC on the matched 3D points, refit on the inliers: the rigid
            transform between the two base_links. Re-deriving the DB's own neighbour
            links this way lands 1.5 cm / 0.2 deg from the stored ones;
  solve     the registrations go into the pose graph as closures and it is solved again;
  prune     a closure the solved graph still disagrees with is a false match: dropped,
            and the graph solved without it.

The features close the loop in two places only on seh6040_4 (where both passes happened
to look the same way: ORB here has no rotation or scale invariance, so a place seen from
the other side gives nothing), and between them the drift is spread along the chain,
not measured. Two more things tighten it:

  planar    the robot drives on a floor: every solve holds each keyframe near the first
            one's height, roll and pitch (planar_links);
  dense     with the passes now within reach, the two DEPTH images of keyframes that
            overlap are registered directly (point-to-plane ICP, dense_closures), each
            closure weighted by what its surfaces actually pin down.

Measured on seh6040_4 (2026-12-06), on 23 pairs of keyframes that see the same place
over 30 s apart and were never used as a closure: median depth disagreement and the
share of points within 5 cm; then the robot's height over the run and its worst tilt.

  nothing                    97.4 cm    3%   -1.09 .. +0.03 m   16.4 deg
  features                   16.4 cm   19%   -0.31 .. +0.05 m    7.2 deg
  features + planar           9.2 cm   27%   -0.02 .. +0.02 m    2.0 deg
  features + dense            6.7 cm   39%   -0.27 .. +0.21 m    8.8 deg
  all three (the default)     7.5 cm   33%   -0.02 .. +0.05 m    1.8 deg

39 feature closures and 107 depth closures, 83 s. Neighbours agree to 3 cm and 65%
throughout, which is the floor for this camera: 7.5 cm is not that, so expect soft
edges where the passes overlap, not two rooms. Dense without planar scores a little
better on depth and is wrong: a robot on a floor does not climb 21 cm.

Used by rtabmap_db.graph_poses(realign=...), i.e. the python extract backend
(configs/splat.yaml dataset.realign). A DB with no Feature table (or with features
dropped by Mem/RawDescriptorsKept false) is left as it was.
"""
from __future__ import annotations

import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

DEFAULTS = {
    "enabled": True,
    "min_gap_s": 30.0,        # closer in time than this is RTAB-Map's own business (it found those)
    # Where to look, under the poses as they are. Wide on purpose: the drift is what is
    # being repaired, so a revisit can sit metres from where the map says it is.
    "radius_m": 3.0,
    "max_angle_deg": 60.0,    # between the two headings: ORB matches the same view, not the reverse one
    "max_pairs": 6000,        # candidate budget (~35 ms each); a bigger map is searched every Nth pair
    # Closures come in runs: when keyframe a matches b, a's neighbours match b's. So only
    # every Nth candidate is tried first, then every candidate within `near` keyframes
    # (in the sorted id list) of a hit. seh6040_4 (2026-12-06): 4,967 candidates, 1,602
    # tried, 41 closures in 49 s. Trying them all took 2 min 52 s for 44, of which the
    # prune kept 41.
    "coarse": 4,
    "near": 6,
    "min_features": 30,
    "hamming_max": 64,        # of 256 bits
    "ratio": 0.85,            # best / second-best descriptor distance
    "ransac_iters": 400,
    "min_inliers": 15,
    # Inlier distance = tol_m + tol_per_m * range: D435 depth noise grows with range.
    "tol_m": 0.03,
    "tol_per_m": 0.02,
    # Fewer than this many closures is not a revisit, it is a coincidence.
    "min_closures": 3,
    # A closure the solved graph still misses by more than this is a false match.
    "max_residual_m": 0.15,
    "max_residual_deg": 5.0,
    "seed": 0,
    # The robot drives on a floor. Visual odometry doesn't know that: on seh6040_4 it had
    # the robot 1.09 m under its own start and tilted 16 deg by the end, and closures alone
    # left 0.3 m and 7 deg of it between the places they tie down. With closures in hand
    # every solve therefore also holds each keyframe near the first one's height, roll and
    # pitch (sigma 5 cm, 2.9 deg; x, y and yaw stay free). Turn off for a map with a ramp.
    "planar": True,
    "planar_info_z": 400.0,
    "planar_info_tilt": 400.0,
    # Second stage, once the features have the passes within reach of each other: dense
    # registration of the two DEPTH images (point-to-plane ICP) for keyframes that now
    # overlap. Features close a loop only where both passes saw the same corners the same
    # way; depth closes it wherever they saw the same surfaces. See dense_closures().
    "dense": True,
    "dense_radius_m": 1.5,
    "dense_angle_deg": 40.0,
    "dense_max_pairs": 400,   # ~0.2 s each
    "dense_rounds": 2,        # the second round starts from the first one's poses
    "dense_depth_max": 4.0,   # m: past this D435 depth is too noisy to register on
    "dense_reach_m": 0.30,    # how far apart a point and its match may start out
    "dense_min_overlap": 0.35,  # of the source points that found a surface
    "dense_max_rms_m": 0.03,    # point-to-plane, over the matched points
    "dense_max_shift_m": 0.6,   # ICP may not walk further than this from where it began
    "dense_max_shift_deg": 12.0,
    # rtabmap_db.pair_consistency under the result: the share of a's depth within 5 cm of
    # b's. Two views of one place from different spots never score like neighbours do
    # (66% on seh6040_4); the feature closures themselves score ~45%. And it must be a
    # gain over where ICP started, or ICP only shuffled the error about.
    "dense_min_inliers": 0.3,
    "dense_min_gain": 0.05,
    # RTAB-Map's own closures get the same vote as the ones found here (max_residual_m /
    # _deg), before anything is added: solved with all of them, a closure the rest still
    # disagrees with is a false match, and the graph is solved again without it. Until
    # 2026-12-07 every one of RTAB-Map's went in at full weight, and one wrong closure bent
    # the whole map (Isaac's sat ~10 cm off, docs/real-robot.md). Worst first, a round at a
    # time: a false closure drags its neighbours' residuals up with it, and they come back
    # under the line once it is gone. More than prune_max_frac of them disagreeing is not a
    # few false matches but a graph that doesn't fit at all: then none is dropped.
    "prune_rtabmap": True,
    "prune_rounds": 10,
    "prune_max_frac": 0.5,
}
# What RTAB-Map gives its own visual closures in a real DB (median, seh6040_4): sigma
# 5.4 cm and 5.7 deg. Its neighbour links carry 1000 / 100, so one closure bends the
# chain a little and thirty agreeing ones a lot.
INFO = np.diag([340.0] * 3 + [102.0] * 3)
USER_CLOSURE = 4              # rtabmap_db.USER_CLOSURE, repeated to keep this import-free
# rtabmap_db's GLOBAL_CLOSURE, LOCAL_SPACE, LOCAL_TIME, USER_CLOSURE: the links RTAB-Map
# registered between two keyframes, as opposed to the odometry chain (NEIGHBOR*) it measured.
RTABMAP_CLOSURES = {1, 2, 3, 4}


def load_features(con, ids, min_features: int = 30) -> dict:
    """{node: (xyz in base_link Nx3, descriptor bits Nx256 float32)} for nodes with enough
    features that have a depth. {} when the DB keeps no features."""
    keep = set(ids)
    xyz, desc = {}, {}
    try:
        rows = con.execute("SELECT node_id, depth_x, depth_y, depth_z, descriptor FROM Feature")
        for nid, x, y, z, d in rows:
            if nid not in keep or d is None or len(d) != 32 or x is None:
                continue
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)) or not (x or y or z):
                continue                    # no depth under the keypoint
            xyz.setdefault(nid, []).append((x, y, z))
            desc.setdefault(nid, []).append(d)
    except sqlite3.OperationalError:
        return {}
    out = {}
    for nid, pts in xyz.items():
        if len(pts) >= min_features:
            bits = np.unpackbits(np.frombuffer(b"".join(desc[nid]), np.uint8).reshape(-1, 32), axis=1)
            out[nid] = (np.asarray(pts, np.float64), bits.astype(np.float32))
    return out


def match(bits_a: np.ndarray, bits_b: np.ndarray, c: dict):
    """Indices (into a, into b) of mutual-nearest descriptor pairs that pass the ratio test."""
    # Hamming distance of 0/1 vectors as one matrix product: |a| + |b| - 2 a.b
    D = bits_a.sum(1)[:, None] + bits_b.sum(1)[None, :] - 2.0 * (bits_a @ bits_b.T)
    ia, ib = D.argmin(1), D.argmin(0)
    k = np.nonzero(ib[ia] == np.arange(len(bits_a)))[0]
    if not len(k) or D.shape[1] < 2:
        return k[:0], k[:0]
    d1 = D[k, ia[k]]
    D2 = D[k]
    D2[np.arange(len(k)), ia[k]] = np.inf
    ok = (d1 < c["hamming_max"]) & (d1 < c["ratio"] * D2.min(1))
    return k[ok], ia[k][ok]


def _kabsch(A: np.ndarray, B: np.ndarray):
    """Batched: R (…,3,3), t (…,3) with A ~ R B + t, for A, B of shape (…, n, 3)."""
    ca, cb = A.mean(-2, keepdims=True), B.mean(-2, keepdims=True)
    H = np.swapaxes(B - cb, -1, -2) @ (A - ca)
    U, _, Vt = np.linalg.svd(H)
    V, Ut = np.swapaxes(Vt, -1, -2), np.swapaxes(U, -1, -2)
    d = np.sign(np.linalg.det(V @ Ut))
    S = np.zeros(H.shape)
    S[..., 0, 0] = S[..., 1, 1] = 1.0
    S[..., 2, 2] = d                      # a reflection is not a rotation
    Rm = V @ S @ Ut
    return Rm, ca[..., 0, :] - np.einsum("...ij,...j->...i", Rm, cb[..., 0, :])


def register(fa, fb, rng, c: dict):
    """(T, inliers, matches) with points_a = T points_b: the link a -> b in RTAB-Map's
    convention (pose_b = pose_a @ T). None without a consensus of min_inliers."""
    ka, kb = match(fa[1], fb[1], c)
    need = int(c["min_inliers"])
    if len(ka) < need:
        return None
    A, B = fa[0][ka], fb[0][kb]
    tol = c["tol_m"] + c["tol_per_m"] * np.minimum(np.linalg.norm(A, axis=1), np.linalg.norm(B, axis=1))
    k = rng.integers(0, len(A), (int(c["ransac_iters"]), 3))
    A3, B3 = A[k], B[k]
    # three points on a line (or the same point twice) fix no rotation
    area = np.linalg.norm(np.cross(A3[:, 1] - A3[:, 0], A3[:, 2] - A3[:, 0]), axis=1)
    A3, B3 = A3[area > 0.02], B3[area > 0.02]
    if not len(A3):
        return None
    Rm, tv = _kabsch(A3, B3)
    r = np.linalg.norm(A[None] - (np.einsum("kij,nj->kni", Rm, B) + tv[:, None]), axis=2)
    inl = (r < tol[None]).sum(1)
    best = int(inl.argmax())
    if inl[best] < need:
        return None
    sel = r[best] < tol
    for _ in range(3):                    # refit on the consensus, let it grow or shrink
        R1, t1 = _kabsch(A[sel], B[sel])
        sel = np.linalg.norm(A - (B @ R1.T + t1), axis=1) < tol
        if sel.sum() < need:
            return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R1, t1
    return T, int(sel.sum()), len(A)


def candidates(poses: dict, stamps: dict, have, linked: set, c: dict) -> list:
    """Keyframe pairs worth a registration: far apart in time, near each other and facing
    alike under `poses`, not already linked. Evenly thinned to the max_pairs budget."""
    ids = [n for n in sorted(poses) if n in have]
    if len(ids) < 2:
        return []
    pos = np.array([poses[n][:3, 3] for n in ids])
    fwd = np.array([poses[n][:3, 0] for n in ids])            # base_link +x in the map
    t = np.array([stamps[n] for n in ids])
    cos = math.cos(math.radians(c["max_angle_deg"]))
    out = []
    for i, a in enumerate(ids):
        m = ((t - t[i] > c["min_gap_s"]) & (np.linalg.norm(pos - pos[i], axis=1) < c["radius_m"])
             & (fwd @ fwd[i] > cos))
        out += [(a, ids[j]) for j in np.nonzero(m)[0] if (a, ids[j]) not in linked]
    cap = int(c["max_pairs"])
    if len(out) > cap:
        out = out[::math.ceil(len(out) / cap)]
    return out


def _link_error(P: dict, l: dict):
    """How far solved poses are from satisfying a link: (m, deg)."""
    D = np.linalg.inv(l["T"]) @ np.linalg.inv(P[l["from"]]) @ P[l["to"]]
    cosang = max(-1.0, min(1.0, (np.trace(D[:3, :3]) - 1.0) / 2.0))
    return float(np.linalg.norm(D[:3, 3])), math.degrees(math.acos(cosang))


def prune_rtabmap_closures(poses: dict, links: list, root: int, cfg: dict | None = None,
                           log=None) -> tuple[dict, list, list]:
    """RTAB-Map's closures that the graph solved with them still misses by more than
    max_residual_m / _deg, dropped and the graph solved again (see DEFAULTS, prune_rtabmap).
    `poses` are the graph solved with every link. -> (poses, links kept, links dropped)."""
    import rtabmap_db

    c = {**DEFAULTS, **(cfg or {})}
    log = log or (lambda m: None)
    closures = [l for l in links if l["type"] in RTABMAP_CLOSURES]
    if not closures:
        return poses, links, []
    P, kept, dropped = poses, list(links), []
    for _ in range(int(c["prune_rounds"])):
        cl = [l for l in kept if l["type"] in RTABMAP_CLOSURES]
        if not cl:
            break
        err = np.array([_link_error(P, l) for l in cl])
        score = np.maximum(err[:, 0] / c["max_residual_m"], err[:, 1] / c["max_residual_deg"])
        worst = float(score.max())
        if worst <= 1.0:
            break
        # the worst, and any as bad as half of it: one round per false match is slow on a big map
        out = {id(l) for l, s in zip(cl, score) if s > max(1.0, worst / 2)}
        dropped += [l for l in cl if id(l) in out]
        kept = [l for l in kept if id(l) not in out]
        P = rtabmap_db.optimize_graph(P, kept, root)
    if len(dropped) > c["prune_max_frac"] * len(closures):
        log(f"  prune: {len(dropped)} of RTAB-Map's {len(closures)} closures disagree with the rest: "
            "too many to be false matches, all kept")
        return poses, links, []
    if dropped:
        e = [_link_error(poses, l) for l in dropped]
        log(f"  prune: {len(dropped)} of RTAB-Map's {len(closures)} closures dropped, the solved graph "
            f"missed them by {min(x[0] for x in e) * 100:.0f} to {max(x[0] for x in e) * 100:.0f} cm")
    return P, kept, dropped


def find_closures(con, poses: dict, nodes: dict, links: list, cfg: dict | None = None,
                  log=None) -> list[dict]:
    """Registrations between keyframes of different passes, as closure links."""
    c = {**DEFAULTS, **(cfg or {})}
    feats = load_features(con, poses, int(c["min_features"]))
    if not feats:
        return []
    stamps = {n: nodes[n]["stamp"] for n in poses}
    linked = {(min(l["from"], l["to"]), max(l["from"], l["to"])) for l in links}
    pairs = candidates(poses, stamps, feats, linked, c)
    rng = np.random.default_rng(int(c["seed"]))
    rank = {n: k for k, n in enumerate(sorted(feats))}
    out, tried = [], set()

    def attempt(batch):
        hits = []
        for a, b in batch:
            tried.add((a, b))
            r = register(feats[a], feats[b], rng, c)
            if r:
                hits.append((a, b))
                out.append({"from": a, "to": b, "type": USER_CLOSURE, "T": r[0], "info": INFO,
                            "inliers": r[1], "matches": r[2]})
        return hits

    hits = attempt(pairs[::max(1, int(c["coarse"]))])
    near = int(c["near"])
    while hits:                              # grow each run of closures to its ends
        spots = np.array([(rank[a], rank[b]) for a, b in hits])
        todo = [p for p in pairs if p not in tried
                and (np.abs(spots - (rank[p[0]], rank[p[1]])).max(axis=1) <= near).any()]
        hits = attempt(todo)
    out.sort(key=lambda l: (l["from"], l["to"]))
    if log:
        log(f"  realign: {len(pairs)} keyframe pairs over {c['min_gap_s']:.0f} s apart are "
            f"candidates, {len(tried)} tried, {len(out)} registered")
    return out


# --------------------------------------------------------------------------
# Dense stage: depth against depth
# --------------------------------------------------------------------------

def _so3_exp(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / th ** 2 * (K @ K)


def cloud(depth: np.ndarray, cal: dict, step: int, depth_max: float, normals: bool):
    """A keyframe's depth as points in base_link (and unit normals, from the image grid).
    Points beside a depth edge are left out: their normal is the edge, not a surface."""
    v, u = np.mgrid[0:depth.shape[0]:step, 0:depth.shape[1]:step]
    z = depth[v, u].astype(np.float64)
    ok = (z > 0.3) & (z < depth_max)
    pc = np.stack([(u - cal["cx"]) / cal["fx"] * z, (v - cal["cy"]) / cal["fy"] * z, z], axis=-1)
    L = np.asarray(cal["local"], np.float64)
    P = pc @ L[:3, :3].T + L[:3, 3]
    if not normals:
        return P[ok], None
    dx, dy = np.zeros_like(P), np.zeros_like(P)
    dx[:, 1:-1] = P[:, 2:] - P[:, :-2]
    dy[1:-1, :] = P[2:, :] - P[:-2, :]
    n = np.cross(dx, dy)
    ln = np.linalg.norm(n, axis=-1)
    good = ok.copy()
    good[:, 1:-1] &= ok[:, 2:] & ok[:, :-2]
    good[1:-1, :] &= ok[2:, :] & ok[:-2, :]
    good[[0, -1], :] = False
    good[:, [0, -1]] = False
    # a step over 8% of the range between grid neighbours is an edge, not a slope
    good &= (np.linalg.norm(dx, axis=-1) < 0.16 * z * step / 4 + 0.05) & \
            (np.linalg.norm(dy, axis=-1) < 0.16 * z * step / 4 + 0.05) & (ln > 1e-9)
    n = n[good] / ln[good][:, None]
    return P[good], n


def icp(dst, dst_n, tree, src, T0: np.ndarray, c: dict, iters: int = 25):
    """Point-to-plane ICP of `src` (points in b's base_link) onto `dst` (in a's), from T0.
    -> (T, overlap, rms, H) or None. T follows the link convention (points_a = T points_b);
    H is the 6x6 normal matrix per matched point in the solver's own residual coordinates
    (translation then rotation, perturbing T on the right), i.e. what the surfaces seen
    actually pin down: a floor alone fixes height, roll and pitch and nothing else."""
    T = T0.copy()
    reach = float(c["dense_reach_m"])
    need = max(200, int(c["dense_min_overlap"] * len(src)))
    for it in range(iters):
        q = src @ T[:3, :3].T + T[:3, 3]
        d, k = tree.query(q, k=1, distance_upper_bound=reach)
        m = np.isfinite(d)
        if m.sum() < need:
            return None
        n = dst_n[k[m]]
        r = np.einsum("ij,ij->i", n, q[m] - dst[k[m]])
        keep = np.abs(r) < max(0.05, 3 * float(np.sqrt((r ** 2).mean())))
        nb = n[keep] @ T[:3, :3]                    # normals seen from b
        J = np.concatenate([nb, np.cross(src[m][keep], nb)], axis=1)
        H = J.T @ J
        g = J.T @ r[keep]
        # Damped: a direction the surfaces don't constrain stays where it started.
        dx = -np.linalg.solve(H + 1e-3 * np.trace(H) / 6 * np.eye(6), g)
        T[:3, 3] = T[:3, 3] + T[:3, :3] @ dx[:3]
        T[:3, :3] = T[:3, :3] @ _so3_exp(dx[3:])
        reach = max(0.08, reach * 0.8)              # trust the matches more as they settle
        if np.abs(dx).max() < 1e-5:
            break
    rms = float(np.sqrt((r[keep] ** 2).mean()))
    return T, float(keep.sum()) / len(src), rms, H / max(1, int(keep.sum()))


def dense_closures(con, poses: dict, nodes: dict, links: list, cfg: dict | None = None,
                   log=None) -> list[dict]:
    """Depth-to-depth registrations between keyframes of different passes that overlap
    under `poses`. Each closure's information matrix is ICP's own normal matrix, so it
    binds the graph only in the directions the shared surfaces measured."""
    import rtabmap_db
    from scipy.spatial import cKDTree

    c = {**DEFAULTS, **(cfg or {})}
    stamps = {n: nodes[n]["stamp"] for n in poses}
    linked = {(min(l["from"], l["to"]), max(l["from"], l["to"])) for l in links}
    cc = {**c, "radius_m": c["dense_radius_m"], "max_angle_deg": c["dense_angle_deg"],
          "max_pairs": c["dense_max_pairs"]}
    pairs = candidates(poses, stamps, set(poses), linked, cc)
    cache = rtabmap_db._DepthCache(con, size=64)
    dst_cache: dict = {}
    out = []
    for a, b in pairs:
        fa, fb = cache.get(a), cache.get(b)
        if fa is None or fb is None:
            continue
        if a not in dst_cache:
            P, n = cloud(fa[0], fa[1], 4, c["dense_depth_max"], True)
            dst_cache[a] = (P, n, cKDTree(P)) if len(P) >= 500 else None
            while len(dst_cache) > 48:
                dst_cache.pop(next(iter(dst_cache)))
        if dst_cache[a] is None:
            continue
        src, _ = cloud(fb[0], fb[1], 8, c["dense_depth_max"], False)
        if len(src) < 500:
            continue
        T0 = np.linalg.inv(poses[a]) @ poses[b]
        r = icp(*dst_cache[a], src, T0, c)
        if r is None:
            continue
        T, overlap, rms, H = r
        D = np.linalg.inv(T0) @ T
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(D[:3, :3]) - 1) / 2))))
        if (overlap < c["dense_min_overlap"] or rms > c["dense_max_rms_m"]
                or np.linalg.norm(D[:3, 3]) > c["dense_max_shift_m"] or ang > c["dense_max_shift_deg"]):
            continue
        chk = rtabmap_db.pair_consistency(cache, {a: np.eye(4), b: T}, a, b)
        was = rtabmap_db.pair_consistency(cache, {a: np.eye(4), b: T0}, a, b)
        if (not chk or chk[1] < c["dense_min_inliers"]
                or chk[1] < (was[1] if was else 0.0) + c["dense_min_gain"]):
            continue
        # Per-point normal matrix scaled so a direction every point constrains (H ~ 1/3
        # for evenly spread normals) weighs about what a neighbour link does (1000).
        out.append({"from": a, "to": b, "type": USER_CLOSURE, "T": T, "info": 3000.0 * H,
                    "overlap": overlap, "rms": rms})
    if log:
        log(f"  realign (dense): {len(pairs)} overlapping keyframe pairs tried, {len(out)} registered")
    return out


VIRTUAL = 5                   # rtabmap_db.VIRTUAL


def planar_links(poses: dict, root: int, c: dict) -> list[dict]:
    """One link root -> every keyframe that weighs only height, roll and pitch: the
    keyframe's pose relative to the root, flattened (its x, y, yaw kept, the rest zero),
    with no information on x, y, yaw. Linearized about `poses`, so re-make them as the
    solve moves a keyframe's heading."""
    info = np.diag([0.0, 0.0, c["planar_info_z"], c["planar_info_tilt"], c["planar_info_tilt"], 0.0])
    inv0 = np.linalg.inv(poses[root])
    out = []
    for n, T in poses.items():
        if n == root:
            continue
        rel = inv0 @ T
        yaw = math.atan2(rel[1, 0], rel[0, 0])
        Z = np.eye(4)
        Z[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        Z[:2, 3] = rel[:2, 3]
        out.append({"from": root, "to": n, "type": VIRTUAL, "T": Z, "info": info})
    return out


def realign(con, poses: dict, nodes: dict, links: list, root: int, cfg: dict | None = None,
            log=None):
    """-> (poses, the closures added, summary). `poses` come back untouched when the map
    has no revisit to close."""
    import rtabmap_db

    c = {**DEFAULTS, **(cfg or {})}
    log = log or (lambda m: None)

    def solve(start, closures):
        if not c["planar"]:
            return rtabmap_db.optimize_graph(start, links + closures, root, iters=60)
        P = start
        for _ in range(3):              # the flattened targets follow the headings as they settle
            P = rtabmap_db.optimize_graph(P, links + closures + planar_links(P, root, c), root, iters=40)
        return P

    found = find_closures(con, poses, nodes, links, c, log)
    summary = {"registered": len(found), "closures": 0}
    if len(found) < int(c["min_closures"]):
        if found:
            log(f"  realign: {len(found)} is under min_closures ({c['min_closures']}); poses left as they were")
        return poses, [], summary
    before = np.array([_link_error(poses, l) for l in found])
    solved = solve(poses, found)
    err = np.array([_link_error(solved, l) for l in found])
    ok = (err[:, 0] < c["max_residual_m"]) & (err[:, 1] < c["max_residual_deg"])
    kept = [l for l, k in zip(found, ok) if k]
    if len(kept) < int(c["min_closures"]):
        log(f"  realign: the {len(found)} registrations do not agree with each other "
            f"({len(kept)} fit a common solution); poses left as they were")
        return poses, [], summary
    if len(kept) < len(found):
        solved = solve(poses, kept)
        err = np.array([_link_error(solved, l) for l in kept])
    off = before[ok]
    moved = max(float(np.linalg.norm(solved[n][:3, 3] - poses[n][:3, 3])) for n in poses)
    gaps = [abs(nodes[l["from"]]["stamp"] - nodes[l["to"]]["stamp"]) for l in kept]
    summary = {"registered": len(found), "closures": len(kept),
               "was_off_m": round(float(np.median(off[:, 0])), 3),
               "was_off_deg": round(float(np.median(off[:, 1])), 2),
               "residual_m": round(float(np.median(err[:, 0])), 3),
               "moved_m": round(moved, 3),
               "gap_s": [round(min(gaps), 1), round(max(gaps), 1)]}
    log(f"  realign: {len(kept)} closures between keyframes {min(gaps):.0f} to {max(gaps):.0f} s apart"
        + (f" ({len(found) - len(kept)} more rejected)" if len(kept) < len(found) else "")
        + f": the map had them {summary['was_off_m'] * 100:.0f} cm and {summary['was_off_deg']:.1f} deg"
        f" apart, now {summary['residual_m'] * 100:.1f} cm; keyframes moved up to {moved:.2f} m")
    if c["dense"]:
        dense: list = []
        for _ in range(int(c["dense_rounds"])):
            more = dense_closures(con, solved, nodes, links + kept + dense, c, log)
            if not more:
                break
            trial = solve(solved, kept + dense + more)
            e = np.array([_link_error(trial, l) for l in more])
            # the same vote as above; a slide along a wall is not an error in the directions
            # the closure weighs, but one this large means it matched the wrong surface
            more = [l for l, x in zip(more, e) if x[0] < 2 * c["max_residual_m"] and x[1] < c["max_residual_deg"]]
            if not more:
                break
            dense += more
            solved = solve(solved, kept + dense)
        if dense:
            moved2 = max(float(np.linalg.norm(solved[n][:3, 3] - poses[n][:3, 3])) for n in poses)
            summary.update({"dense_closures": len(dense), "moved_m": round(moved2, 3)})
            log(f"  realign (dense): {len(dense)} depth closures added; keyframes moved up to {moved2:.2f} m in all")
            kept = kept + dense
    z = [solved[n][2, 3] - solved[root][2, 3] for n in solved]
    summary["height_m"] = [round(float(min(z)), 3), round(float(max(z)), 3)]
    return solved, kept, summary
