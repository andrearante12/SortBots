#!/usr/bin/env python3
"""The zone survey's maths, with no ROS: nodes/zone_survey.py is only the wiring.

What a pick or drop zone looks like near the floor, from a few depth frames taken with the
head tilted down at the stage pose. The nav pose's camera (15 deg down, 1.23 m up) meets the
floor only ~1.2-1.7 m ahead, and the real obstacle band starts 12 cm up (nav2_real.yaml), so
a box, a chair leg or a cable near the work area is never in the map the pick's line-up
moves drive through. This is the other half: per head pose,

    depth -> points in base_link (strided) -> drop the robot itself (self box)
          -> fit the floor (RANSAC, so a head-model error of a degree or two doesn't read
             as a 3 cm step a metre out) -> height above that floor per point
          -> floor / obstacle / cliff by a RANGE-DEPENDENT threshold (D435 depth error grows
             about with range squared: 3 cm near, the nav band's 12 cm far)
          -> a 2D grid in the map frame: free, occupied (with its height), unknown

and over the whole survey a verdict: how much of the ring the pick may drive in was seen,
per sector round the robot, and whether anything stands against the robot.

Numpy only. tests/zone_grid_test.py runs it on synthetic depth.
"""
from __future__ import annotations

import math

import numpy as np

# Every key is documented in configs/zone_survey.yaml, which may override any of them.
DEFAULTS = {
    "stride": 4,                   # 848x480 -> 212x120 points per frame
    "min_range_m": 0.25,           # D435 min-z
    "max_range_m": 3.0,            # past this the floor/obstacle split is noise at 3-12 cm
    "max_height_m": 1.5,           # the nav band's top
    # Height above the fitted floor that counts as an obstacle, at slant range r from the
    # camera: clip(near + k * max(0, r - r0)^2, near, far). r0 because the camera is 1.23 m
    # up: no floor point is nearer than ~1.3 m of slant, so "near" starts there.
    "height": {"near_m": 0.03, "far_m": 0.12, "r0_m": 1.3, "k": 0.031},
    "floor_tol_m": 0.02,           # |height| under this (and under the obstacle threshold): floor
    "cliff_m": 0.06,               # this far BELOW the floor: a step down, a hole, a table edge
    "floor": {"band_m": 0.08, "iters": 60, "inlier_m": 0.015, "max_tilt_deg": 8.0,
              "min_inliers": 300, "sample": 6000, "max_fit_range_m": 2.5},
    # base_link box the robot's own body, basket and folded arm sit in: never an obstacle
    "self_box": {"x": [-0.28, 0.25], "y": [-0.42, 0.25], "z": [-0.5, 1.7]},
    "grid": {"size_m": 4.0, "cell_m": 0.05, "min_hits": 2},
    "footprint": {"x": [-0.225, 0.225], "y": [-0.20, 0.20]},   # nav2_real.yaml's
    "verdict": {"inner_m": 0.40, "outer_m": 1.20, "min_seen": 0.85, "contact_m": 0.10,
                "gate_sectors": ["front", "left", "right"]},
}

FREE, OCCUPIED, CLIFF, UNKNOWN = ".", "#", "v", "?"
SECTORS = {"front": (-45.0, 45.0), "left": (45.0, 135.0), "rear": (135.0, 225.0), "right": (225.0, 315.0)}


def merged(cfg: dict | None) -> dict:
    import copy
    out = copy.deepcopy(DEFAULTS)
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
    return out


# -- per frame ------------------------------------------------------------------------------

def deproject(depth_m: np.ndarray, K, stride: int, min_range_m: float, max_range_m: float):
    """(N, 3) optical-frame points and their (N,) ranges from the camera, strided."""
    fx, fy, cx, cy = K
    z = depth_m[::stride, ::stride]
    v, u = np.mgrid[0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride]
    ok = np.isfinite(z) & (z > 0)
    z, u, v = z[ok], u[ok].astype(np.float32), v[ok].astype(np.float32)
    pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1).astype(np.float32)
    r = np.linalg.norm(pts, axis=1)
    keep = (r >= min_range_m) & (r <= max_range_m)
    return pts[keep], r[keep]


def transform(pts: np.ndarray, T: np.ndarray) -> np.ndarray:
    return (pts @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)).astype(np.float32)


def outside_box(pts: np.ndarray, box: dict) -> np.ndarray:
    """True for points NOT inside the axis-aligned box {x: [lo, hi], y: ..., z: ...}."""
    inside = np.ones(len(pts), bool)
    for i, k in enumerate("xyz"):
        lo, hi = box[k]
        inside &= (pts[:, i] >= lo) & (pts[:, i] <= hi)
    return ~inside


# -- per head pose ----------------------------------------------------------------------------

def fit_floor(pts: np.ndarray, ranges: np.ndarray, cfg: dict, seed: int = 0):
    """RANSAC plane z = a x + b y + c through the points near base_link's z = 0.
    -> (a, b, c, inliers) or None (too few floor points, or the best plane tilts more than
    max_tilt_deg: that is a ramp or a table, not the floor under the wheels)."""
    f = cfg["floor"]
    near = (np.abs(pts[:, 2]) <= f["band_m"]) & (ranges <= f["max_fit_range_m"])
    cand = pts[near]
    if len(cand) < f["min_inliers"]:
        return None
    rng = np.random.default_rng(seed)
    if len(cand) > f["sample"]:
        cand = cand[rng.choice(len(cand), f["sample"], replace=False)]
    best, best_n = None, 0
    cos_max = math.cos(math.radians(f["max_tilt_deg"]))
    for _ in range(f["iters"]):
        p = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9 or abs(n[2]) / norm < cos_max:
            continue
        n = n / norm
        d = np.abs((cand - p[0]) @ n)
        cnt = int((d <= f["inlier_m"]).sum())
        if cnt > best_n:
            best, best_n = (n, p[0]), cnt
    if best is None or best_n < f["min_inliers"] * min(1.0, len(cand) / max(1, f["sample"])):
        return None
    # least squares on the inliers for the final plane
    n, p0 = best
    inl = cand[np.abs((cand - p0) @ n) <= f["inlier_m"]]
    A = np.c_[inl[:, 0], inl[:, 1], np.ones(len(inl))]
    (a, b, c), *_ = np.linalg.lstsq(A, inl[:, 2], rcond=None)
    return float(a), float(b), float(c), int(len(inl))


def heights(pts: np.ndarray, plane) -> np.ndarray:
    """Height of each point above the floor plane (above base_link z = 0 with no plane)."""
    if plane is None:
        return pts[:, 2].copy()
    a, b, c = plane[:3]
    return ((pts[:, 2] - (a * pts[:, 0] + b * pts[:, 1] + c)) / math.sqrt(a * a + b * b + 1.0)).astype(np.float32)


def obstacle_threshold(ranges: np.ndarray, cfg: dict) -> np.ndarray:
    h = cfg["height"]
    grow = np.maximum(0.0, ranges - h.get("r0_m", 0.0)) ** 2
    return np.clip(h["near_m"] + h["k"] * grow, h["near_m"], h["far_m"])


def classify(h: np.ndarray, ranges: np.ndarray, cfg: dict):
    """-> (floor, obstacle, cliff) boolean masks. Between the floor tolerance and the
    obstacle threshold a point is neither: too uncertain at that range to say."""
    thr = obstacle_threshold(ranges, cfg)
    obstacle = (h >= thr) & (h <= cfg["max_height_m"])
    floor = np.abs(h) <= np.minimum(cfg["floor_tol_m"] + 0.5 * (thr - cfg["height"]["near_m"]), thr)
    cliff = h <= -cfg["cliff_m"]
    return floor, obstacle, cliff


def plane_tilt_deg(plane) -> float | None:
    if plane is None:
        return None
    a, b = plane[:2]
    return math.degrees(math.atan(math.hypot(a, b)))


# -- the grid ----------------------------------------------------------------------------------

def pose_matrix(x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    m[:2, 3] = (x, y)
    return m


class ZoneGrid:
    """Counts per cell of a square grid in the map frame, centred where the survey began."""

    def __init__(self, centre_xy, cfg: dict):
        g = cfg["grid"]
        self.cfg = cfg
        self.cell = float(g["cell_m"])
        self.n = int(round(g["size_m"] / self.cell))
        self.origin = (centre_xy[0] - self.n * self.cell / 2.0, centre_xy[1] - self.n * self.cell / 2.0)
        self.floor = np.zeros((self.n, self.n), np.int32)      # [row = y, col = x]
        self.obst = np.zeros((self.n, self.n), np.int32)
        self.cliff = np.zeros((self.n, self.n), np.int32)
        self.top = np.zeros((self.n, self.n), np.float32)      # tallest obstacle point seen

    def _ij(self, xy: np.ndarray):
        j = np.floor((xy[:, 0] - self.origin[0]) / self.cell).astype(int)
        i = np.floor((xy[:, 1] - self.origin[1]) / self.cell).astype(int)
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        return i[ok], j[ok], ok

    def add(self, xy_map: np.ndarray, h: np.ndarray, floor, obstacle, cliff) -> None:
        for mask, arr in ((floor, self.floor), (obstacle, self.obst), (cliff, self.cliff)):
            i, j, _ = self._ij(xy_map[mask])
            np.add.at(arr, (i, j), 1)
        i, j, ok = self._ij(xy_map[obstacle])
        np.maximum.at(self.top, (i, j), h[obstacle][ok])

    def states(self) -> np.ndarray:
        """(n, n) array of FREE / OCCUPIED / CLIFF / UNKNOWN characters."""
        k = self.cfg["grid"]["min_hits"]
        out = np.full((self.n, self.n), UNKNOWN, dtype="<U1")
        out[self.floor > 0] = FREE
        out[self.cliff >= k] = CLIFF
        out[self.obst >= k] = OCCUPIED
        return out

    def centres(self):
        c = (np.arange(self.n) + 0.5) * self.cell
        X, Y = np.meshgrid(self.origin[0] + c, self.origin[1] + c)
        return X, Y

    def as_text(self) -> list[str]:
        """Rows from y min to y max, one character a cell: compact enough for a status topic."""
        return ["".join(r) for r in self.states()]

    def verdict(self, robot_pose: tuple, cfg: dict | None = None) -> dict:
        """How much of the ring round the robot was seen, per sector, and what stands in it.

        The ring (inner_m..outer_m from base_link's origin) is where the pick's line-up moves
        drive; inside inner_m is the body and the strip in front of it no tilt can see. The
        gate is on gate_sectors only: the rear is reported, but the head can't look behind the
        mast (an ultrasonic is planned for that)."""
        v = (cfg or self.cfg)["verdict"]
        fp = (cfg or self.cfg)["footprint"]
        st = self.states()
        X, Y = self.centres()
        x0, y0, yaw = robot_pose
        c, s = math.cos(yaw), math.sin(yaw)
        bx = c * (X - x0) + s * (Y - y0)          # cell centres in base_link
        by = -s * (X - x0) + c * (Y - y0)
        r = np.hypot(bx, by)
        ang = np.degrees(np.arctan2(by, bx)) % 360.0
        ring = (r >= v["inner_m"]) & (r <= v["outer_m"])
        seen = st != UNKNOWN
        sectors = {}
        for name, (lo, hi) in SECTORS.items():
            a = ang if lo >= 0 else np.where(ang > 180.0, ang - 360.0, ang)
            m = ring & (a >= lo) & (a < hi)
            tot = int(m.sum())
            sectors[name] = {"seen": round(float(seen[m].sum()) / tot, 3) if tot else 0.0,
                             "occupied": int((m & (st == OCCUPIED)).sum()),
                             "cliff": int((m & (st == CLIFF)).sum())}
        # something against the robot: an obstacle or a drop within contact_m of the footprint
        dx = np.maximum(0.0, np.maximum(fp["x"][0] - bx, bx - fp["x"][1]))
        dy = np.maximum(0.0, np.maximum(fp["y"][0] - by, by - fp["y"][1]))
        gap = np.hypot(dx, dy)
        bad = (st == OCCUPIED) | (st == CLIFF)
        contact = bad & (gap > 0.0) & (gap <= v["contact_m"])
        near = bad & (r <= v["outer_m"])
        nearest = float(gap[near].min()) if near.any() else None
        gate = [sectors[k]["seen"] >= v["min_seen"] for k in v["gate_sectors"]]
        why = []
        low = [k for k in v["gate_sectors"] if sectors[k]["seen"] < v["min_seen"]]
        if low:
            why.append("not enough seen " + ", ".join(f"{k} {sectors[k]['seen']:.0%}" for k in low)
                       + f" (want {v['min_seen']:.0%})")
        if contact.any():
            why.append(f"{int(contact.sum())} cell(s) occupied within {v['contact_m'] * 100:.0f} cm of the robot")
        return {"ok": all(gate) and not contact.any(), "sectors": sectors,
                "contact": int(contact.sum()), "nearest_m": None if nearest is None else round(nearest, 3),
                "occupied": int((ring & (st == OCCUPIED)).sum()), "cliff": int((ring & (st == CLIFF)).sum()),
                "note": "; ".join(why) or "zone clear and seen"}


def voxel_down(pts: np.ndarray, voxel_m: float) -> np.ndarray:
    """One point per voxel_m cube (the first in it): the zone cloud's size bound."""
    if len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel_m).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return pts[np.sort(idx)]
