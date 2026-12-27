#!/usr/bin/env python3
"""Geometric obstacle detector: head depth -> clustered obstacles in base_link.

Where `dynamic_obstacle_filter.py` answers "which pixels CHANGED since the last
frame" (to keep movers out of SLAM), this node answers "what is physically in
front of the robot right now, and is it moving". Frame differencing alone can't:
a person who stops walking vanishes from it, and the robot turning makes every
pixel change at once. Here every frame stands on its own geometry, and motion
comes from tracking cluster centroids in the odom frame, where the robot's own
motion has been taken out.

Pipeline (docs/architecture.md has the rationale and the tuning notes):

    camera/depth --back-project (strided)--> camera-frame points
      --TF--> base_link --range crop--> floor estimate --height band-->
      2-D cell grid --8-connected components--> clusters
      --> per-cluster stats (centroid, bbox, image box)
      --TF odom--> constant-velocity Kalman tracks --> velocity, `moving`,
      where each mover will be 0.5-1.5 s from now

Outputs, all stamped with the source depth image's time:

    /<id>/obstacle_tracks       std_msgs/String JSON  (dashboard overlay, tests; a moving
                                track also carries `modes`, nodes/mover_predict.py's
                                4 s hypotheses, which nodes/speed_planner.py plans
                                the robot's speed against)
    /<id>/obstacle_points       sensor_msgs/PointCloud2 in <id>/base_link (Nav2-ready)
    /<id>/predicted_obstacles   PointCloud2 in <id>/base_link: the swept footprints of
                                moving tracks over the next pred_cloud_horizon_s, a
                                local-costmap source (configs/nav2_params.yaml) — so
                                Nav2 plans behind a walker, not through where they are
                                about to be. Prediction biases the plan; current
                                occupancy and the collision monitor stay the safety floor.
    /<id>/obstacles_viz         visualization_msgs/MarkerArray (RViz)

No class labels on purpose: Nav2 needs to know where something is and whether
it moves, not what it is, and geometry can't miss a class it wasn't trained on.

    python3 nodes/obstacle_detector.py --robot-id robot_0
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

import mover_predict as MP

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = REPO_ROOT / "configs" / "obstacle_detector.yaml"

# Every key here is documented in configs/obstacle_detector.yaml, which may
# override any of them.
DEFAULTS = {
    "rate_hz": 10.0,
    "stride": 4,
    "min_range_m": 0.3,
    "max_range_m": 4.5,
    "floor_z_m": 0.0,
    "floor_auto": True,
    "floor_search_m": 0.5,
    "floor_bin_m": 0.02,
    "floor_min_points": 200,
    "floor_smoothing": 0.2,
    "min_height_m": 0.08,
    "max_height_m": 2.0,
    "cell_m": 0.10,
    "min_cell_points": 3,
    "min_cluster_points": 30,
    "min_cluster_height_m": 0.10,
    "track_gate_m": 0.6,
    "track_max_age_s": 1.0,
    "track_min_hits": 5,
    "moving_speed_mps": 0.25,
    "max_moving_extent_m": 1.5,
    "edge_margin_px": 8,
    "min_moving_z_extent_m": 0.3,
    "range_margin_m": 0.3,
    "max_obstacle_speed_mps": 3.0,
    # Large movers (forklifts, pallet jacks): longer than max_moving_extent_m
    # but tall, so not a shelf deck or a wall seen edge-on.
    "max_large_mover_extent_m": 3.8,
    "large_mover_min_z_m": 1.2,
    # Kalman tracker (constant velocity) and its predictions.
    "kf_accel_sigma": 1.0,
    "kf_meas_sigma_m": 0.1,
    "kf_init_vel_sigma": 1.5,
    "kf_gate_chi2": 9.21,
    # How long a moving track that has dropped out of view is still reported
    # (under `coasted`), predict-only. None = track_max_age_s.
    "coast_s": None,
    "pred_horizons_s": [0.5, 1.0, 1.5],
    "predict_cloud": True,
    "pred_cloud_horizon_s": 1.5,
    "pred_cloud_step_s": 0.1,
    "pred_cloud_cell_m": 0.1,
    "pred_cloud_z_m": 0.5,
    "pred_cloud_min_radius_m": 0.25,
    # yield_speed(): stop short of a crossing mover's lane.
    "yield_enabled": True,
    "yield_horizon_s": 4.0,
    "yield_lookahead_m": 3.5,
    "yield_min_cross_deg": 35.0,
    "yield_robot_radius_m": 0.32,
    "yield_max_radius_m": 0.9,
    "yield_margin_m": 0.25,
    "yield_standoff_m": 0.15,
    "yield_gap_s": 1.0,
    "yield_accel_s": 0.5,
    "yield_cruise_mps": 0.5,
    "yield_decel_mps2": 0.2,
    "yield_creep_mps": 0.02,
    "yield_hold_s": 1.0,
    # Multi-mode look-ahead (nodes/mover_predict.py), what nodes/speed_planner.py
    # plans against.
    "pred_modes": True,
    "pred_modes_cell_m": 0.1,
    "pred_modes_clear_m": 0.3,
}


def load_config(path: Path | None) -> dict:
    cfg = dict(DEFAULTS)
    if path and path.exists():
        with open(path) as f:
            raw = yaml.safe_load(f) or {}
        cfg.update(raw)
    return cfg


def depth_to_metres(data, encoding: str, h: int, w: int):
    """Raw Image payload -> float32 metres, or None for an unsupported encoding.

    Sim publishes 32FC1 metres, the real D435 16UC1 millimetres with 0 = no
    return (which the range crop then drops).
    """
    if encoding == "32FC1":
        return np.frombuffer(data, dtype=np.float32).reshape(h, w)
    if encoding in ("16UC1", "mono16"):
        raw = np.frombuffer(data, dtype=np.uint16).reshape(h, w)
        return raw.astype(np.float32) * 0.001
    return None


def backproject(depth: np.ndarray, fx: float, fy: float, cx: float, cy: float,
                *, stride: int = 4, min_range_m: float = 0.3,
                max_range_m: float = 4.5):
    """Strided pinhole back-projection.

    Returns (Nx3 float32 points in the image's optical frame — x right, y
    down, z forward — and Nx2 int32 (u, v) pixel coordinates in the FULL image,
    so image boxes stay valid whatever the stride).
    """
    d = depth[::stride, ::stride] if stride > 1 else depth
    vs, us = np.nonzero(np.isfinite(d) & (d >= min_range_m) & (d <= max_range_m))
    z = d[vs, us].astype(np.float32)
    u = (us * stride).astype(np.int32)
    v = (vs * stride).astype(np.int32)
    x = (u.astype(np.float32) - cx) * z / fx
    y = (v.astype(np.float32) - cy) * z / fy
    return np.stack([x, y, z], axis=1), np.stack([u, v], axis=1)


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)


def estimate_floor_z(z: np.ndarray, *, prior: float, search_m: float,
                     bin_m: float, min_points: int) -> float | None:
    """Height of the floor plane in base_link, or None if too little floor is seen.

    The floor is the one dense horizontal surface near the expected height, so
    a z-histogram of the points within ±search_m of `prior` peaks there. A
    person's legs or a box side spread over many bins and never out-vote it.
    Needed because base_link's origin isn't on the floor in every model (the
    sim's height comes from the USD and the real mount is still unmeasured).
    """
    near = z[np.abs(z - prior) <= search_m]
    if near.size < min_points:
        return None
    bins = max(1, int(math.ceil(2 * search_m / bin_m)))
    counts, edges = np.histogram(near, bins=bins,
                                 range=(prior - search_m, prior + search_m))
    k = int(np.argmax(counts))
    if counts[k] < min_points:
        return None
    in_bin = near[(near >= edges[k]) & (near <= edges[k + 1])]
    return float(np.median(in_bin))


def cluster_cells(xy: np.ndarray, *, cell_m: float, min_cell_points: int):
    """8-connected components over a 2-D occupancy grid of the points' x, y.

    Returns an int32 label per point, -1 for points in cells with fewer than
    `min_cell_points` (isolated depth speckle). Two points join a cluster when
    their cells touch, so the link distance is between cell_m and ~2.8·cell_m.
    numpy-only, a grid stand-in for DBSCAN: scipy and sklearn aren't repo
    dependencies, and on the Orin Nano a few hundred occupied cells is far
    cheaper to union than tens of thousands of points.
    """
    n = xy.shape[0]
    labels = np.full(n, -1, dtype=np.int32)
    if n == 0:
        return labels
    ij = np.floor(xy / cell_m).astype(np.int64)
    cells, inverse, counts = np.unique(ij, axis=0, return_inverse=True,
                                       return_counts=True)
    inverse = inverse.reshape(-1)
    keep = counts >= min_cell_points
    index = {(int(a), int(b)): k for k, (a, b) in enumerate(cells) if keep[k]}

    parent = list(range(len(cells)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    # Half the 8-neighbourhood is enough: each pair gets visited from one side.
    for (a, b), k in index.items():
        for da, db in ((1, -1), (1, 0), (1, 1), (0, 1)):
            j = index.get((a + da, b + db))
            if j is not None:
                ra, rb = find(k), find(j)
                if ra != rb:
                    parent[max(ra, rb)] = min(ra, rb)

    cell_label = np.full(len(cells), -1, dtype=np.int32)
    remap: dict[int, int] = {}
    for k in index.values():
        root = find(k)
        cell_label[k] = remap.setdefault(root, len(remap))
    labels[:] = cell_label[inverse]
    return labels


def summarize_clusters(pts: np.ndarray, uv: np.ndarray, labels: np.ndarray,
                       *, floor_z: float, min_points: int,
                       min_height_m: float, width: int | None = None,
                       edge_margin_px: int = 8, depth: np.ndarray | None = None,
                       far_limit_m: float | None = None) -> list[dict]:
    """Per-cluster stats in base_link, nearest first.

    `height_m` is the top of the cluster above the floor, and `uv` the
    [u0, v0, u1, v1] box in image pixels that the dashboard draws. `clipped`
    means only part of the object is in view, so its centroid isn't where the
    object is: the box touches the image's left or right edge, or (given each
    point's camera `depth`) the cluster reaches `far_limit_m`, where the range
    crop cuts it.
    """
    out = []
    if labels.size == 0 or labels.max() < 0:
        return out
    for lab in range(int(labels.max()) + 1):
        m = labels == lab
        if int(m.sum()) < min_points:
            continue
        p = pts[m]
        lo, hi = p.min(axis=0), p.max(axis=0)
        height = float(hi[2] - floor_z)
        if height < min_height_m:
            continue
        c = p.mean(axis=0)
        # Range to the NEAREST point, not the centroid: that's the distance
        # that matters for stopping, and a long shelf's centroid can sit metres
        # past the end that's actually closest.
        rng = float(np.min(np.hypot(p[:, 0], p[:, 1])))
        q = uv[m]
        u0, u1 = int(q[:, 0].min()), int(q[:, 0].max())
        clipped = width is not None and (
            u0 <= edge_margin_px or u1 >= width - 1 - edge_margin_px)
        if depth is not None and far_limit_m is not None:
            clipped = clipped or float(depth[m].max()) >= far_limit_m
        out.append({
            "centroid": [round(float(v), 3) for v in c],
            "min": [round(float(v), 3) for v in lo],
            "max": [round(float(v), 3) for v in hi],
            "extent_m": round(float(max(hi[0] - lo[0], hi[1] - lo[1])), 3),
            "height_m": round(height, 3),
            "range_m": round(rng, 3),
            "bearing_deg": round(math.degrees(math.atan2(c[1], c[0])), 1),
            "n": int(m.sum()),
            "uv": [u0, int(q[:, 1].min()), u1, int(q[:, 1].max())],
            "clipped": bool(clipped),
            "label": lab,
        })
    out.sort(key=lambda o: o["range_m"])
    return out


def detect(depth: np.ndarray, K, R_base_cam: np.ndarray, t_base_cam: np.ndarray,
           cfg: dict, floor_prior: float | None = None):
    """One depth frame -> (obstacles, obstacle points Nx3 in base_link, floor_z).

    Pure: no ROS, no state. `K` is the 3x3 row-major intrinsics (CameraInfo.k).
    `floor_prior` is the last frame's floor estimate; on frames with too little
    floor in view it is reused, falling back to cfg["floor_z_m"].
    """
    c = {**DEFAULTS, **cfg}
    fx, fy, cx, cy = float(K[0]), float(K[4]), float(K[2]), float(K[5])
    cam, uv = backproject(depth, fx, fy, cx, cy, stride=int(c["stride"]),
                          min_range_m=c["min_range_m"],
                          max_range_m=c["max_range_m"])
    pts = cam @ R_base_cam.T + t_base_cam

    prior = c["floor_z_m"] if floor_prior is None else floor_prior
    floor_z = prior
    if c["floor_auto"]:
        est = estimate_floor_z(pts[:, 2], prior=c["floor_z_m"],
                               search_m=c["floor_search_m"],
                               bin_m=c["floor_bin_m"],
                               min_points=int(c["floor_min_points"]))
        if est is not None:
            floor_z = est

    band = ((pts[:, 2] >= floor_z + c["min_height_m"])
            & (pts[:, 2] <= floor_z + c["max_height_m"]))
    pts, uv, cam_z = pts[band], uv[band], cam[band, 2]
    labels = cluster_cells(pts[:, :2], cell_m=c["cell_m"],
                           min_cell_points=int(c["min_cell_points"]))
    obstacles = summarize_clusters(pts, uv, labels, floor_z=floor_z,
                                   min_points=int(c["min_cluster_points"]),
                                   min_height_m=c["min_cluster_height_m"],
                                   width=depth.shape[1],
                                   edge_margin_px=int(c["edge_margin_px"]),
                                   depth=cam_z,
                                   far_limit_m=c["max_range_m"] - c["range_margin_m"])
    kept = {o["label"] for o in obstacles}
    in_obstacle = np.isin(labels, list(kept)) if kept else np.zeros(len(labels), bool)
    for o in obstacles:
        del o["label"]
    return obstacles, pts[in_obstacle], floor_z


def can_move(o: dict, cfg: dict | None = None) -> bool:
    """Whether an obstacle's centroid motion can be trusted as real motion.

    Each rule removes a way a STATIC object's centroid slides while the robot
    turns, measured live in sim on 2026-10-22 (turning in place at 0.5 rad/s):

    - clipped: cut off at the image edge, more of it slides into view each
      frame. 41 of 170 frames had a false "moving" before this rule. Also cut
      off at the far end of the range crop: driving toward a thin upright at
      ~4.3 m pulled more of it inside max_range_m each frame (42 -> 134 points)
      and read as 0.3-0.7 m/s in 20 of 331 frames (2-robot run, 2026-10-22).
    - long (extent_m): shelving and walls do the same along their length.
    - flat (z extent): a shelf deck near camera height is seen edge-on as a
      ~16 px line whose visible stretch shifts with the view angle. That was
      the remaining 11 of 171. A body is tall top to bottom; a deck isn't.
    """
    c = {**DEFAULTS, **(cfg or {})}
    z_extent = o["max"][2] - o["min"][2]
    # Large-mover rule (2026-11-04): a forklift is ~2.5 m long, past the
    # extent limit that keeps shelving static, but it is also TALL. A shelf
    # deck or a wall seen edge-on is long and flat; racking long enough to
    # exceed this extent is longer still, or clipped. So a long cluster may
    # move only when it is at least large_mover_min_z_m top to bottom.
    long_ok = (o["extent_m"] <= c["max_moving_extent_m"]
               or (o["extent_m"] <= c["max_large_mover_extent_m"]
                   and z_extent >= c["large_mover_min_z_m"]))
    return (not o.get("clipped", False)
            and long_ok
            and z_extent >= c["min_moving_z_extent_m"])


def cv_predict(x: np.ndarray, P: np.ndarray, dt: float, accel_sigma: float
               ) -> tuple[np.ndarray, np.ndarray]:
    """(x, P) of a constant-velocity state [x, y, vx, vy] propagated dt ahead
    with white acceleration noise of accel_sigma. Shared with
    nodes/track_share.py, which ages a peer's track with the same model the
    peer's own filter used."""
    F = np.eye(4)
    F[0, 2] = F[1, 3] = dt
    q = float(accel_sigma) ** 2
    d4, d3, d2 = dt ** 4 / 4.0, dt ** 3 / 2.0, dt ** 2
    Q = q * np.array([[d4, 0, d3, 0], [0, d4, 0, d3], [d3, 0, d2, 0], [0, d3, 0, d2]])
    return F @ x, F @ P @ F.T + Q


def tri4(P: np.ndarray) -> list[float]:
    """Upper triangle of a 4x4 covariance, row-major (10 numbers)."""
    return [round(float(P[i, j]), 4) for i in range(4) for j in range(i, 4)]


def untri4(v) -> np.ndarray:
    P = np.zeros((4, 4))
    k = 0
    for i in range(4):
        for j in range(i, 4):
            P[i, j] = P[j, i] = float(v[k])
            k += 1
    return P


class Tracker:
    """Constant-velocity Kalman tracks on obstacle centroids in a world-fixed frame.

    One filter per track, state [x, y, vx, vy] in `world_frame` (odom):
    positions MUST be in a frame that doesn't move with the robot, or turning
    in place would make every shelf "move". Times are message stamps, so sim
    time works.

    v1 was nearest-neighbour association with an EMA velocity. The filter
    replaces both: association gates on the Mahalanobis distance of the
    innovation (kf_gate_chi2, 99% for 2 dof) AND on track_gate_m, so a track
    that has only just started (huge velocity uncertainty) can't claim a
    detection a metre away; velocity comes from the state, which converges to
    the least-squares line through noiseless samples within a few frames and
    averages real centroid jitter instead of trusting one frame.

    The rules from v1 that the live false-positive table was built on stay:
    an observation that isn't `movable` (see can_move) updates the position
    and zeroes the velocity (with its uncertainty reset, so the next movable
    frames can rebuild it), a centroid jump faster than max_obstacle_speed_mps
    restarts the track, and `moving` needs track_min_hits frames at
    moving_speed_mps or more.

    `pred` extrapolates the state pred_horizons_s ahead: where the mover will
    be if it keeps its velocity. That is a 1-2 s claim, not a route: people
    stop and turn, so nothing downstream treats it as more than a bias
    (nodes/obstacle_detector.py --help, docs/architecture.md).
    """

    def __init__(self, cfg: dict | None = None):
        self.cfg = {**DEFAULTS, **(cfg or {})}
        self.tracks: dict[int, dict] = {}
        self._next_id = 1
        c = self.cfg
        self._R = np.eye(2) * float(c["kf_meas_sigma_m"]) ** 2
        self._H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=float)

    def _init_P(self) -> np.ndarray:
        c = self.cfg
        return np.diag([c["kf_meas_sigma_m"] ** 2, c["kf_meas_sigma_m"] ** 2,
                        c["kf_init_vel_sigma"] ** 2, c["kf_init_vel_sigma"] ** 2]).astype(float)

    def _new(self, x: float, y: float, t: float) -> dict:
        return {"x": np.array([x, y, 0.0, 0.0]), "P": self._init_P(), "t": t,
                "hits": 1, "last": (x, y)}

    def _predict(self, tr: dict, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """(x, P) propagated dt ahead under constant velocity with white
        acceleration noise of kf_accel_sigma."""
        return cv_predict(tr["x"], tr["P"], dt, self.cfg["kf_accel_sigma"])

    def _state(self, tid: int, tr: dict, movable: bool) -> dict:
        c = self.cfg
        x = tr["x"]
        speed = float(math.hypot(x[2], x[3]))
        moving = (movable and tr["hits"] >= c["track_min_hits"]
                  and speed >= c["moving_speed_mps"])
        P = tr["P"]
        # The uncertainty of each look-ahead point: the same propagation the
        # filter runs between frames, so it grows with the horizon. Peers
        # that receive this track (nodes/track_share.py) size their costmap
        # marks from it.
        pred_cov = []
        for h in c["pred_horizons_s"]:
            _, Ph = cv_predict(x, P, float(h), c["kf_accel_sigma"])
            pred_cov.append([round(float(Ph[0, 0]), 4), round(float(Ph[0, 1]), 4),
                             round(float(Ph[1, 1]), 4)])
        return {"track_id": tid,
                "pos_w": [round(float(x[0]), 3), round(float(x[1]), 3)],
                "vel": [round(float(x[2]), 3), round(float(x[3]), 3)],
                "speed_mps": round(speed, 3),
                "cov": [round(float(P[0, 0]), 4), round(float(P[0, 1]), 4),
                        round(float(P[1, 1]), 4)],
                "pred": [[h, round(float(x[0] + x[2] * h), 3), round(float(x[1] + x[3] * h), 3)]
                         for h in c["pred_horizons_s"]],
                "pred_cov": pred_cov,
                "cov4": tri4(P),
                "moving": bool(moving),
                "confirmed": bool(tr["hits"] >= c["track_min_hits"]),
                "hits": tr["hits"]}

    def coasted(self, t: float) -> list[dict]:
        """Moving tracks that got no detection in the frame at `t`, predicted
        to `t`. Call after update(t).

        A walker who steps behind a rack end keeps walking: for coast_s the
        track is still the best guess of where they are, with a covariance
        that says how much that guess is worth. update() never returns these
        (it answers one state per detection), and they stay out of the local
        predicted cloud: this robot's own depth is looking at that spot and
        sees nothing, which is better evidence than the filter. They exist
        for peers that can't see the spot at all.
        """
        c = self.cfg
        limit = c["track_max_age_s"] if c.get("coast_s") is None else c["coast_s"]
        out = []
        for tid, tr in self.tracks.items():
            age = t - tr["t"]
            if age <= 1e-6 or age > limit:
                continue
            xp, Pp = self._predict(tr, age)
            st = self._state(tid, {"x": xp, "P": Pp, "hits": tr["hits"]}, True)
            if not st["moving"]:
                continue
            st["coasting"] = True
            st["age_s"] = round(float(age), 3)
            out.append(st)
        return out

    def update(self, positions: list[tuple[float, float]], t: float,
               movable: list[bool] | None = None) -> list[dict]:
        """Associate this frame's centroids; returns one track state per input."""
        movable = movable if movable is not None else [True] * len(positions)
        c = self.cfg
        for tid in [k for k, tr in self.tracks.items()
                    if t - tr["t"] > c["track_max_age_s"]]:
            del self.tracks[tid]

        # Predict every track to this stamp once, then pair greedily by
        # Mahalanobis distance within both gates.
        pred = {}
        for tid, tr in self.tracks.items():
            dt = max(t - tr["t"], 0.0)
            xp, Pp = self._predict(tr, dt)
            S = self._H @ Pp @ self._H.T + self._R
            pred[tid] = (xp, Pp, np.linalg.inv(S))
        pairs = []
        for tid, (xp, _Pp, Si) in pred.items():
            for i, (x, y) in enumerate(positions):
                dz = np.array([x - xp[0], y - xp[1]])
                if math.hypot(*dz) > c["track_gate_m"]:
                    continue
                d2 = float(dz @ Si @ dz)
                if d2 <= c["kf_gate_chi2"]:
                    pairs.append((d2, tid, i))
        pairs.sort()
        taken_t, assigned = set(), {}
        for _, tid, i in pairs:
            if tid in taken_t or i in assigned:
                continue
            taken_t.add(tid)
            assigned[i] = tid

        out = []
        for i, (x, y) in enumerate(positions):
            tid = assigned.get(i)
            if tid is None:
                tid = self._next_id
                self._next_id += 1
                self.tracks[tid] = self._new(x, y, t)
                out.append(self._state(tid, self.tracks[tid], movable[i]))
                continue
            tr = self.tracks[tid]
            dt = t - tr["t"]
            raw = math.hypot(x - tr["last"][0], y - tr["last"][1]) / dt if dt > 1e-3 else 0.0
            if raw > c["max_obstacle_speed_mps"]:
                # Faster than anything on a warehouse floor: the cluster split
                # or merged and its centroid jumped (live, 2026-10-22: a shelf
                # track 24 frames old read 1.2 m/s for a frame while turning).
                # Start the track over under the same id: it has to earn
                # track_min_hits again before it can move.
                self.tracks[tid] = {**self._new(x, y, t), "hits": 1}
                out.append(self._state(tid, self.tracks[tid], movable[i]))
                continue
            xp, Pp, _ = pred[tid]
            z = np.array([x, y])
            S = self._H @ Pp @ self._H.T + self._R
            K = Pp @ self._H.T @ np.linalg.inv(S)
            xn = xp + K @ (z - self._H @ xp)
            # Joseph form: stays symmetric and positive definite under
            # rounding, which matters now that the full matrix is shipped to
            # peers and propagated again there.
            A = np.eye(4) - K @ self._H
            Pn = A @ Pp @ A.T + K @ self._R @ K.T
            if not movable[i]:
                # A centroid that may be sliding (clipped, long, flat): keep
                # the position, don't believe the motion, and forget what the
                # filter thought it knew about the velocity.
                xn[2:] = 0.0
                Pn[2:, :] = 0.0
                Pn[:, 2:] = 0.0
                Pn[2, 2] = Pn[3, 3] = c["kf_init_vel_sigma"] ** 2
            tr["x"], tr["P"], tr["t"], tr["last"] = xn, Pn, t, (x, y)
            tr["hits"] += 1
            out.append(self._state(tid, tr, movable[i]))
        return out


def predicted_cloud_points(states: list[dict], obstacles: list[dict], cfg: dict | None = None,
                           *, include_now: bool = False) -> np.ndarray:
    """Where the moving tracks will be over the next pred_cloud_horizon_s, as
    an (N, 2) array of world-frame points on a pred_cloud_cell_m grid.

    For each moving track with enough hits, a disc of the cluster's half
    extent (at least pred_cloud_min_radius_m) is swept along pos + v * s for
    s in (0, horizon] — the ribbon Nav2's local costmap marks ahead of the
    mover so the planner routes behind it rather than through where it is
    about to be. Empty when nothing is moving: the costmap source keeps only
    the latest cloud (observation_persistence 0), so an empty one is what
    clears the previous ribbon.

    include_now also marks the disc at s = 0. The detector leaves it out
    (its own depth cloud already marks where the mover is); a peer's shared
    track has nothing else marking it (nodes/track_share.py).
    """
    c = {**DEFAULTS, **(cfg or {})}
    cell = float(c["pred_cloud_cell_m"])
    cells: set[tuple[int, int]] = set()
    n_steps = max(1, int(round(c["pred_cloud_horizon_s"] / c["pred_cloud_step_s"])))
    for st, o in zip(states, obstacles):
        if not st.get("moving") or st["hits"] < c["track_min_hits"]:
            continue
        r = max(float(o.get("extent_m", 0.0)) / 2.0, float(c["pred_cloud_min_radius_m"]))
        px, py = st["pos_w"]
        vx, vy = st["vel"]
        k = int(math.ceil(r / cell))
        offs = [(i, j) for i in range(-k, k + 1) for j in range(-k, k + 1)
                if (i * cell) ** 2 + (j * cell) ** 2 <= r * r]
        for n in range(0 if include_now else 1, n_steps + 1):
            s_ = n * c["pred_cloud_step_s"]
            ci, cj = int(math.floor((px + vx * s_) / cell)), int(math.floor((py + vy * s_) / cell))
            for i, j in offs:
                cells.add((ci + i, cj + j))
    if not cells:
        return np.zeros((0, 2), dtype=np.float32)
    return np.array([[(i + 0.5) * cell, (j + 0.5) * cell] for i, j in sorted(cells)],
                    dtype=np.float32)


def yield_speed(movers: list[tuple], cfg: dict | None = None) -> float | None:
    """The speed cap (m/s) that stops the robot short of a crossing mover's
    lane, or None when nothing calls for one.

    `movers` are (px, py, vx, vy, radius) in base_link: the robot at the
    origin, driving along +x. Each mover's lane is its line of travel over the
    next yield_horizon_s, as wide as the mover plus the robot plus
    yield_margin_m. If the robot's straight path enters a lane the mover has
    not left yet, and the robot could not be out the far side yield_gap_s
    before the mover gets there, the cap is the speed it can still stop from
    before the lane's near edge.

    Why this and not only the costmap ribbon: the ribbon bends the plan, but
    MPPI brakes late and the robot came to rest ON the mover's line, where a
    walker that does not yield then meets it (mixed_route, 2026-12-12: 1.26 m
    of braking onto the line on 2026-11-06). Stopping short leaves the lane
    free and the robot somewhere to be.

    A robot already inside a lane is not capped: stopping there is the
    failure above, so it is left to drive out. A mover travelling along the
    robot's own heading (head-on, or being followed) is not a crossing and is
    left to the costmap and the collision monitor.
    """
    c = {**DEFAULTS, **(cfg or {})}
    v_max, look = float(c["yield_cruise_mps"]), float(c["yield_lookahead_m"])
    best = None
    for px, py, vx, vy, radius in movers:
        sp = math.hypot(vx, vy)
        if sp < c["moving_speed_mps"]:
            continue
        ux, uy = vx / sp, vy / sp
        if abs(ux) > math.cos(math.radians(c["yield_min_cross_deg"])):
            continue
        # A long vehicle's cluster radius is its half LENGTH; its lane is not
        # that wide.
        w = min(radius, c["yield_max_radius_m"]) + c["yield_robot_radius_m"] + c["yield_margin_m"]
        # Signed lateral offset of a point (x, 0) from the mover's line is
        # k - uy * x; the robot's path is inside the lane where |.| < w.
        k = uy * px - ux * py
        x_in, x_out = sorted(((k - w) / uy, (k + w) / uy))
        if x_out <= 0.0 or x_in > look:
            continue
        if x_in <= 0.0:
            continue        # already in the lane: drive out, don't stop in it
        # Where the mover is along its own line, relative to the crossing.
        s_c = ((x_in + x_out) / 2.0 - px) * ux + (0.0 - py) * uy
        if s_c < -w or s_c > sp * c["yield_horizon_s"] + w:
            continue        # it has passed, or won't be here inside the horizon
        t_arrive = max(0.0, (s_c - w) / sp)
        t_clear = x_out / v_max + c["yield_accel_s"]
        if t_clear + c["yield_gap_s"] < t_arrive:
            continue        # the robot is through well before the mover arrives
        room = max(0.0, x_in - c["yield_standoff_m"])
        cap = max(float(c["yield_creep_mps"]), math.sqrt(2.0 * c["yield_decel_mps2"] * room))
        if cap < v_max and (best is None or cap < best):
            best = cap
    return best

def static_cells(pts_xy: np.ndarray, states: list[dict], obstacles: list[dict],
                 cfg: dict | None = None) -> set[tuple[int, int]]:
    """This frame's obstacle points (world frame, (N, 2)) that are NOT a
    mover, as occupied cells grown by one cell: the map mover_predict clips
    a prediction at. The detector has no map of its own, and the frame the
    track came from is the only one guaranteed to agree with it about where
    the mover is. Points within a moving track's half extent +
    pred_modes_clear_m of it are that mover (or its cart), not a wall. One
    cell of growth closes the gaps the depth stride leaves in a wall."""
    c = {**DEFAULTS, **(cfg or {})}
    pts = np.asarray(pts_xy, dtype=float).reshape(-1, 2)
    keep = np.ones(len(pts), dtype=bool)
    for st, o in zip(states, obstacles):
        if st.get("moving"):
            r = float(o.get("extent_m", 0.0)) / 2.0 + float(c["pred_modes_clear_m"])
            keep &= np.hypot(pts[:, 0] - st["pos_w"][0], pts[:, 1] - st["pos_w"][1]) > r
    if not keep.any():
        return set()
    ij = np.unique(np.floor(pts[keep] / float(c["pred_modes_cell_m"])).astype(np.int64), axis=0)
    grown = (ij[:, None, :] + np.array([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)])[None]
             ).reshape(-1, 2)
    return set(map(tuple, np.unique(grown, axis=0).tolist()))


def mode_predictions(states: list[dict], obstacles: list[dict], pts_xy: np.ndarray,
                     cfg: dict | None = None, predict_cfg: dict | None = None) -> None:
    """Add `modes` to every moving track's state, in place: mover_predict's
    hypotheses (cv to a wall, stop, turn at an opening) as
    [{"kind", "w", "pts": [[t, x, y, sigma], ...]}] in the world frame."""
    c = {**DEFAULTS, **(cfg or {})}
    if not c["pred_modes"] or not any(st.get("moving") for st in states):
        return
    cells = static_cells(pts_xy, states, obstacles, c)
    cell = float(c["pred_modes_cell_m"])

    def blocked(x: float, y: float) -> bool:
        return (math.floor(x / cell), math.floor(y / cell)) in cells
    for st in states:
        if st.get("moving") and st["hits"] >= c["track_min_hits"]:
            st["modes"] = MP.to_json(MP.predict(st["pos_w"], st["vel"], cov=st.get("cov"),
                                                blocked=blocked if cells else None,
                                                cfg=predict_cfg))


def build_payload(obstacles: list[dict], *, stamp: float, frame: str,
                  floor_z: float, width: int, height: int,
                  world_frame: str | None, coasted: list[dict] | None = None) -> dict:
    return {
        "stamp": round(float(stamp), 3),
        "frame": frame,
        "world_frame": world_frame,
        "floor_z": round(float(floor_z), 3),
        "w": int(width),
        "h": int(height),
        "count": len(obstacles),
        "moving": sum(1 for o in obstacles if o.get("moving")),
        "obstacles": obstacles,
        # Moving tracks with no detection this frame (Tracker.coasted), in
        # world_frame. Separate from `obstacles` on purpose: everything that
        # reads that list expects a cluster behind each entry.
        "coasted": coasted or [],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", default="robot_0")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--overlay", type=Path, default=None,
                        help="YAML whose keys override --config's (configs/obstacle_detector_real.yaml)")
    parser.add_argument("--rate-hz", type=float, default=None,
                        help="override rate_hz (the bringup's, when only the page reads the tracks)")
    args, ros_args = parser.parse_known_args(argv)
    cfg = load_config(args.config)
    if args.overlay and args.overlay.exists():
        with open(args.overlay) as f:
            cfg.update(yaml.safe_load(f) or {})
    if args.rate_hz:
        cfg["rate_hz"] = args.rate_hz
    predict_cfg = MP.load_cfg("predict")

    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray
    try:
        from nav2_msgs.msg import SpeedLimit
    except ImportError:         # a stack without Nav2 has nothing to cap
        SpeedLimit = None

    robot_id = args.robot_id
    base_frame = f"{robot_id}/base_link"
    odom_frame = f"{robot_id}/odom"

    def to_rt(tf):
        q, t = tf.transform.rotation, tf.transform.translation
        return (quat_to_matrix(q.x, q.y, q.z, q.w),
                np.array([t.x, t.y, t.z], dtype=np.float32))

    class ObstacleDetector(Node):
        def __init__(self):
            super().__init__(f"{robot_id}_obstacle_detector")
            self._info = None
            self._floor = None
            self._last_run = 0.0
            self._tracker = Tracker(cfg)
            self._extent: dict[int, float] = {}   # track id -> last cluster extent
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, self)
            # sensor_data (BEST_EFFORT) on both camera topics, never RELIABLE:
            # a RELIABLE image subscriber kills Isaac's image writers at around
            # sim-t=100-140 s (CLAUDE.md).
            qos = qos_profile_sensor_data
            self.create_subscription(Image, f"/{robot_id}/camera/depth",
                                     self._on_depth, qos)
            self.create_subscription(CameraInfo, f"/{robot_id}/camera/camera_info",
                                     self._on_info, qos)
            self.json_pub = self.create_publisher(String, f"/{robot_id}/obstacle_tracks", 1)
            self.cloud_pub = self.create_publisher(
                PointCloud2, f"/{robot_id}/obstacle_points", qos)
            # The swept footprints of moving tracks over the next
            # pred_cloud_horizon_s, in base_link (nav2's ObstacleLayer measures
            # obstacle_max_range from the cloud frame's origin, so an odom-frame
            # cloud would be dropped once the robot is 4 m from where it
            # started). Published EVERY frame, empty when nothing moves: the
            # costmap source keeps only the latest message.
            self.pred_pub = self.create_publisher(
                PointCloud2, f"/{robot_id}/predicted_obstacles", qos) if cfg["predict_cloud"] else None
            self.viz_pub = self.create_publisher(
                MarkerArray, f"/{robot_id}/obstacles_viz", 1)
            # Nav2's controller_server reads <ns>/speed_limit (nav2_msgs/SpeedLimit)
            # and MPPI scales its velocity limits by it. 0.0 means "no limit" to
            # Nav2, which is how the cap is released; a full stop is therefore
            # yield_creep_mps, never 0.
            self.limit_pub = self.create_publisher(
                SpeedLimit, f"/{robot_id}/speed_limit", 1) if cfg["yield_enabled"] and SpeedLimit else None
            self._yield_cap = None      # the cap in force, m/s
            self._yield_seen = 0.0      # stamp of the last frame that asked for one
            self._warned: set[str] = set()
            self.get_logger().info(
                f"obstacle detector: camera/depth -> obstacle_tracks, obstacle_points, "
                f"{'predicted_obstacles, ' if cfg['predict_cloud'] else ''}"
                f"obstacles_viz for {robot_id} (config {args.config})")

        def _warn_once(self, key: str, text: str):
            if key not in self._warned:
                self._warned.add(key)
                self.get_logger().warn(text)

        def _on_info(self, msg):
            self._info = msg

        def _lookup(self, target: str, source: str, stamp):
            # At the image's stamp first; the latest transform if TF hasn't
            # caught up (a static mount makes the two the same anyway).
            for when in (Time.from_msg(stamp), Time()):
                try:
                    return self._tf.lookup_transform(target, source, when,
                                                     timeout=Duration(seconds=0.0))
                except Exception:  # noqa: BLE001 — tf2 raises several types
                    continue
            return None

        def _on_depth(self, msg):
            # Throttled on the steady clock, not the node clock: this is a
            # CPU budget, not a sim-time deadline (CLAUDE.md, ROS timers).
            now = time.monotonic()
            if now - self._last_run < 1.0 / cfg["rate_hz"]:
                return
            if self._info is None:
                self._warn_once("info", "waiting for camera_info")
                return
            depth = depth_to_metres(msg.data, msg.encoding, msg.height, msg.width)
            if depth is None:
                self._warn_once("enc", f"unsupported depth encoding {msg.encoding}")
                return
            cam_tf = self._lookup(base_frame, msg.header.frame_id, msg.header.stamp)
            if cam_tf is None:
                self._warn_once("tf", f"no TF {base_frame} <- {msg.header.frame_id} yet")
                return
            self._last_run = now
            R, t = to_rt(cam_tf)
            obstacles, pts, floor_z = detect(depth, self._info.k, R, t, cfg,
                                             floor_prior=self._floor)
            a = cfg["floor_smoothing"]
            self._floor = floor_z if self._floor is None else (
                a * floor_z + (1 - a) * self._floor)

            stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            odom_tf = self._lookup(odom_frame, base_frame, msg.header.stamp)
            world = odom_frame if odom_tf is not None else None
            if odom_tf is None:
                self._warn_once("odom", f"no TF {odom_frame} <- {base_frame}: "
                                "tracking in base_link, so `moving` is only "
                                "meaningful while the robot is still")
                Ro, to = np.eye(3, dtype=np.float32), np.zeros(3, np.float32)
            else:
                Ro, to = to_rt(odom_tf)
            positions = []
            for o in obstacles:
                w = Ro @ np.asarray(o["centroid"], np.float32) + to
                positions.append((float(w[0]), float(w[1])))
            states = self._tracker.update(
                positions, stamp_s, [can_move(o, cfg) for o in obstacles])
            if cfg["pred_modes"] and len(pts):
                mode_predictions(states, obstacles,
                                 (np.asarray(pts, np.float32)[:, :3] @ Ro.T + to)[:, :2],
                                 cfg, predict_cfg)
            for o, s in zip(obstacles, states):
                o.update(s)
                self._extent[s["track_id"]] = o["extent_m"]
            self._extent = {k: v for k, v in self._extent.items()
                            if k in self._tracker.tracks}
            coasted = self._tracker.coasted(stamp_s)
            for s in coasted:
                s["extent_m"] = self._extent.get(s["track_id"], 0.0)

            payload = build_payload(obstacles, stamp=stamp_s, frame=base_frame,
                                    floor_z=floor_z, width=msg.width,
                                    height=msg.height, world_frame=world,
                                    coasted=coasted)
            self.json_pub.publish(String(data=json.dumps(payload)))
            self.cloud_pub.publish(self._cloud(msg.header.stamp, pts))
            if self.pred_pub is not None:
                ahead = predicted_cloud_points(states, obstacles, cfg)
                if len(ahead):
                    # world (odom) -> base_link: the inverse of the odom TF
                    # looked up above (identity when tracking fell back).
                    w = np.column_stack([ahead, np.full(len(ahead), cfg["pred_cloud_z_m"],
                                                        dtype=np.float32)])
                    ahead = (w - to) @ Ro
                else:
                    ahead = np.zeros((0, 3), dtype=np.float32)
                self.pred_pub.publish(self._cloud(msg.header.stamp, ahead))
            self.viz_pub.publish(self._markers(msg.header.stamp, obstacles))
            if self.limit_pub is not None:
                self._yield(msg.header.stamp, stamp_s, states + coasted, Ro, to)

        def _yield(self, stamp, stamp_s, tracks, Ro, to):
            movers = []
            for st in tracks:
                if not st.get("moving") or st["hits"] < cfg["track_min_hits"]:
                    continue
                # world (odom) -> base_link, as for the predicted cloud.
                pb = (np.array([*st["pos_w"], 0.0], np.float32) - to) @ Ro
                vb = np.array([*st["vel"], 0.0], np.float32) @ Ro
                r = max(self._extent.get(st["track_id"], 0.0) / 2.0,
                        float(cfg["pred_cloud_min_radius_m"]))
                movers.append((float(pb[0]), float(pb[1]), float(vb[0]), float(vb[1]), r))
            cap = yield_speed(movers, cfg)
            if cap is not None:
                self._yield_seen = stamp_s
            elif self._yield_cap is not None and stamp_s - self._yield_seen < cfg["yield_hold_s"]:
                # A track that drops out for a frame (the mover at the image
                # edge) must not release the robot into the lane.
                cap = self._yield_cap
            if cap is None and self._yield_cap is None:
                return
            out = SpeedLimit()
            out.header.stamp = stamp
            out.percentage = False
            out.speed_limit = float(cap) if cap is not None else 0.0
            self.limit_pub.publish(out)
            if (cap is None) != (self._yield_cap is None):
                self.get_logger().info(
                    f"yield: {'cap %.2f m/s' % cap if cap is not None else 'released'}")
            self._yield_cap = cap

        def _cloud(self, stamp, pts):
            out = PointCloud2()
            out.header.stamp = stamp
            out.header.frame_id = base_frame
            out.height, out.width = 1, int(pts.shape[0])
            out.fields = [PointField(name=n, offset=4 * i,
                                     datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate("xyz")]
            out.is_bigendian = False
            out.point_step = 12
            out.row_step = 12 * out.width
            out.is_dense = True
            out.data = pts.astype(np.float32).tobytes()
            return out

        def _markers(self, stamp, obstacles):
            arr = MarkerArray()
            clear = Marker()
            clear.action = Marker.DELETEALL
            arr.markers.append(clear)
            for i, o in enumerate(obstacles):
                lo, hi = o["min"], o["max"]
                box = Marker()
                box.header.stamp = stamp
                box.header.frame_id = base_frame
                box.ns, box.id = "obstacles", i
                box.type, box.action = Marker.CUBE, Marker.ADD
                box.pose.position.x = (lo[0] + hi[0]) / 2
                box.pose.position.y = (lo[1] + hi[1]) / 2
                box.pose.position.z = (lo[2] + hi[2]) / 2
                box.pose.orientation.w = 1.0
                box.scale.x = max(hi[0] - lo[0], 0.02)
                box.scale.y = max(hi[1] - lo[1], 0.02)
                box.scale.z = max(hi[2] - lo[2], 0.02)
                # Red = moving, amber = static; matches the dashboard overlay.
                box.color.r, box.color.g, box.color.b = (
                    (1.0, 0.2, 0.2) if o.get("moving") else (1.0, 0.7, 0.1))
                box.color.a = 0.45
                arr.markers.append(box)
                label = Marker()
                label.header = box.header
                label.ns, label.id = "obstacle_labels", i
                label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                label.pose.position.x = box.pose.position.x
                label.pose.position.y = box.pose.position.y
                label.pose.position.z = hi[2] + 0.15
                label.pose.orientation.w = 1.0
                label.scale.z = 0.15
                label.color.r = label.color.g = label.color.b = label.color.a = 1.0
                label.text = (f"#{o.get('track_id', '?')} {o['range_m']:.1f} m"
                              + (f" {o['speed_mps']:.1f} m/s" if o.get("moving") else ""))
                arr.markers.append(label)
            return arr

    rclpy.init(args=ros_args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # How rclpy reports the SIGTERM teardown sends: a normal stop.
        pass
    except Exception:  # noqa: BLE001
        # The same SIGTERM can land mid-spin and surface as RCLError ("context
        # is not valid") instead; only a failure with the context still up is real.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
