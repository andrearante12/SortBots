"""A free spot on a table top to set a package down on, from one depth frame. numpy only (no
cv2, no ROS): the real robot's free-spot place (pick_core.PickCore.survey_surface) and the
offline tests both run it.

There are no markers at a drop station: what the robot knows is "a table about here".
Everything is in one frame whose +z is up (the SO-101 arm's base frame on the robot, from
head_cam.HeadCam.matrix; any z-up frame works):

    1. points    back-project every few depth pixels into the frame, keep those near the
                 spot asked about (the robot's own body and the floor are not the table)
    2. height    the height most points agree on: a flat top piles up in one bin
    3. plane     RANSAC over the points near that height; the normal must be within
                 max_tilt_deg of vertical, else the surface is refused as not level
    4. outline   the largest connected patch of plane cells, holes filled, as cells and a
                 rotated rectangle
    5. occupied  cells with points more than clear_m above the plane (what already sits there)
    6. free      plane cells (or cells a ray went through to a point under the plane: glare), not occupied, at least clutter_m from anything occupied and
                 edge_m from anything that isn't seen plane (the edge, or the shadow behind a
                 box, which the camera can't vouch for)

choose_spot then takes the free cell nearest a requested point among those a reach test
passes. Nothing here knows the arm: reachable(p) is the caller's.
"""
from __future__ import annotations

import math

import numpy as np

DEFAULTS = {
    "stride": 2,              # every n-th depth pixel
    "min_range_m": 0.15,
    "max_range_m": 2.0,
    "near_m": 0.6,            # only points this far (horizontally) from the look point
    "min_z": -0.70,           # heights the plane may be at; the arm frame's z=0 is ~0.81 m off
    "max_z": 0.30,            #   the floor, so -0.70 keeps the floor out of the histogram
    "bin_m": 0.01,
    "band_m": 0.03,           # points this near the histogram's peak go to the plane fit
    "inlier_m": 0.008,        # ...and this near the fitted plane are the surface
    "min_plane_pts": 300,
    "max_tilt_deg": 10.0,
    "cell_m": 0.02,
    "clear_m": 0.015,         # a point this far above the plane occupies its cell
    "max_above_m": 0.50,      # above this it's not on the table (a shelf over it, a person)
    "min_occ_pts": 3,         # points a cell needs to count as occupied (depth speckle)
    "radius_m": 0.08,         # the held package's footprint, as a radius round the magnet point
    "clutter_m": 0.02,        # ...plus this from anything on the table
    "edge_m": 0.03,           # ...plus this from the edge / what the camera didn't see
}


def merged(cfg: dict | None) -> dict:
    return {**DEFAULTS, **(cfg or {})}


def frame_points(depth_m: np.ndarray, K, T: np.ndarray, c: dict, mask: np.ndarray | None = None):
    """(N, 3) points in T's frame of the usable depth pixels, every `stride`-th, and (N,) bool:
    which of them `mask` (HxW bool, same image) marks (all, without one)."""
    K = np.asarray(K, float)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    s = int(c["stride"])
    vs, us = np.mgrid[0:depth_m.shape[0]:s, 0:depth_m.shape[1]:s]
    z = depth_m[::s, ::s].astype(np.float64)
    ok = np.isfinite(z) & (z > c["min_range_m"]) & (z < c["max_range_m"])
    marked = np.asarray(mask, bool)[::s, ::s][ok] if mask is not None else np.ones(int(ok.sum()), bool)
    us, vs, z = us[ok], vs[ok], z[ok]
    cam = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], axis=1)
    return cam @ np.asarray(T, float)[:3, :3].T + np.asarray(T, float)[:3, 3], marked


def _ransac_plane(pts, inlier_m, iters=120, seed=0):
    """(point, unit normal with +z, inlier mask) of the dominant plane, seeded; None if none."""
    if len(pts) < 3:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b, c_ = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c_ - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((pts - a) @ n) < inlier_m
        if best is None or inl.sum() > best[2].sum():
            best = (a, n, inl)
    if best is None:
        return None
    # least squares on the inliers, then once more on the refit's own inliers
    inl = best[2]
    for _ in range(2):
        q = pts[inl]
        c0 = q.mean(0)
        # full_matrices=False: the full U of ~40k points is 40k x 40k (10.8 GB, OOM-killed 2026-11-28)
        n = np.linalg.svd(q - c0, full_matrices=False)[2][2]
        inl = np.abs((pts - c0) @ n) < inlier_m
    n = n if n[2] >= 0 else -n
    return c0, n / np.linalg.norm(n), inl


def _label(grid: np.ndarray):
    """(n, labels) of 8-connected True cells, labels 1..n-1 (0 = background)."""
    lab = np.zeros(grid.shape, int)
    n = 1
    h, w = grid.shape
    for i0, j0 in zip(*np.nonzero(grid)):
        if lab[i0, j0]:
            continue
        stack = [(i0, j0)]
        lab[i0, j0] = n
        while stack:
            i, j = stack.pop()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if 0 <= a < h and 0 <= b < w and grid[a, b] and not lab[a, b]:
                        lab[a, b] = n
                        stack.append((a, b))
        n += 1
    return n, lab


def _shift_or(mask: np.ndarray, r_cells: float):
    """Every cell within r_cells (cell centres) of a True cell: a dilation by a disc."""
    out = mask.copy()
    k = int(math.floor(r_cells))
    h, w = mask.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di or dj) and di * di + dj * dj <= r_cells * r_cells:
                src = mask[max(0, -di):h - max(0, di), max(0, -dj):w - max(0, dj)]
                out[max(0, di):h - max(0, -di), max(0, dj):w - max(0, -dj)] |= src
    return out


def _fill_holes(mask: np.ndarray):
    """mask with every False region not connected to the border made True."""
    pad = np.pad(~mask, 1, constant_values=True)
    n, lab = _label(pad)
    outside = lab == lab[0, 0]
    return mask | ~outside[1:-1, 1:-1]


def min_area_rect(xy: np.ndarray, step_deg=1.0):
    """((cx, cy), (w, h), angle_rad) of the smallest rectangle round xy, by angle search."""
    best = None
    for a in np.radians(np.arange(0.0, 90.0, step_deg)):
        R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        uv = xy @ R.T
        lo, hi = uv.min(0), uv.max(0)
        area = float(np.prod(hi - lo))
        if best is None or area < best[0]:
            mid = (lo + hi) / 2
            best = (area, R.T @ mid, hi - lo, float(a))
    _, c, wh, a = best
    return (float(c[0]), float(c[1])), (float(wh[0]), float(wh[1])), a


def find_surface(depth_m, K, T, near=None, cfg=None, mask=None):
    """The table top in view near `near` (x, y[, z] in T's frame; None: anywhere). ->
    (surface dict, None), (None, why) for nothing found, or ({"level": False, ...}, why) for a
    plane too steep to set a package on. The dict:

        z, normal, tilt_deg     the plane (height at its centroid) and its slope
        origin, cell_m          the grid: cell (i, j) is centred at origin + (j, i) * cell_m
        surface, occupied, free HxW bool grids (free already kept clear of clutter and edge)
        rect                    ((cx, cy), (w, h), angle) round the surface
        n_points                points on the plane
    """
    c = merged(cfg)
    pts, marked = frame_points(depth_m, K, T, c, mask)
    if near is not None:
        keep = np.hypot(pts[:, 0] - near[0], pts[:, 1] - near[1]) < c["near_m"]
        pts, marked = pts[keep], marked[keep]
    # A segmenter's mask (the table class) picks the plane and its outline: its masks take in the
    # legs and bleed over the edges, so only its points ON the plane count. What sits on the table
    # is judged from every point: a mask may or may not include the clutter on top.
    zs = pts[:, 2]
    band = pts[marked & (zs >= c["min_z"]) & (zs <= c["max_z"])]
    if len(band) < c["min_plane_pts"]:
        return None, f"too few depth points near there ({len(band)}): is the table in view?"
    edges = np.arange(c["min_z"], c["max_z"] + c["bin_m"], c["bin_m"])
    counts, _ = np.histogram(band[:, 2], bins=edges)
    k = int(np.argmax(counts))
    if counts[k] < c["min_plane_pts"] / 3:
        return None, "no flat surface in view there (no height most of the points agree on)"
    z_peak = edges[k] + c["bin_m"] / 2
    cand = band[np.abs(band[:, 2] - z_peak) < c["band_m"]]
    fit = _ransac_plane(cand, c["inlier_m"])
    if fit is None or fit[2].sum() < c["min_plane_pts"]:
        return None, "no plane fits the surface there (too few points on it)"
    p0, n, _ = fit
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(n[2])))))
    if tilt > c["max_tilt_deg"]:
        # found, but not to set a package on: {"level": False}, so a caller can tell this from
        # "nothing there" (which may fall back to a taught pose; a slope must not)
        return ({"level": False, "z": float(p0[2]), "normal": n, "tilt_deg": tilt},
                f"the surface there isn't level ({tilt:.0f} deg; max {c['max_tilt_deg']:.0f})")
    above = (pts - p0) @ n             # height of every point over the plane
    on = np.abs(above) < c["inlier_m"]
    occ = (above > c["clear_m"]) & (above < c["max_above_m"])

    cell = float(c["cell_m"])
    xy_on = pts[on & marked, :2]
    origin = xy_on.min(0) - 3 * cell
    span = xy_on.max(0) + 3 * cell - origin
    shape = (int(span[1] / cell) + 2, int(span[0] / cell) + 2)

    def ij(xy):
        q = np.floor((xy - origin) / cell + 0.5).astype(int)
        keep = (q[:, 0] >= 0) & (q[:, 0] < shape[1]) & (q[:, 1] >= 0) & (q[:, 1] < shape[0])
        return q[keep, 1], q[keep, 0]
    seen = np.zeros(shape, bool)
    seen[ij(xy_on)] = True
    lab_n, lab = _label(seen)
    if lab_n < 2:
        return None, "no plane cells there"
    sizes = np.bincount(lab.ravel(), minlength=lab_n)[1:]
    top = lab == 1 + int(np.argmax(sizes))
    surface = _fill_holes(top)
    n_occ = np.zeros(shape, int)
    np.add.at(n_occ, ij(pts[occ, :2]), 1)
    occupied = (n_occ >= c["min_occ_pts"]) & surface
    # A ray that ends under the plane went through the space over it: nothing stands where it
    # crosses the plane, so that cell is clear table though no point lies on it. Glare on a white
    # table reads 2-23 cm too deep: a 15 cm patch in the middle of the only table in view had no
    # plane points, the edge margin then took every cell, and Unload found no spot (2026-12-07).
    # A shadow behind a box has no points at all, and stays unseen.
    o = np.asarray(T, float)[:3, 3]
    deep = (above < -c["inlier_m"]) & (above > -c["max_above_m"])
    h_o = float((o - p0) @ n)
    if h_o > 0 and deep.any():
        t = h_o / (h_o - above[deep])             # along camera -> point, where it is at the plane
        cross = o[:2] + t[:, None] * (pts[deep, :2] - o[:2])
        n_thru = np.zeros(shape, int)
        np.add.at(n_thru, ij(cross), 1)
        thru = (n_thru >= c["min_occ_pts"]) & surface
    else:
        thru = np.zeros(shape, bool)
    plane_seen = (top | thru) & ~occupied
    # the package is radius_m round the magnet point: clutter_m from what's on the table, edge_m
    # from anything not seen as plane (outside the outline, or a shadow the camera can't vouch for)
    r_clutter = (c["radius_m"] + c["clutter_m"]) / cell
    r_edge = (c["radius_m"] + c["edge_m"]) / cell
    free = plane_seen & ~_shift_or(occupied, r_clutter) & ~_shift_or(~plane_seen & ~occupied, r_edge)
    ii, jj = np.nonzero(surface)
    rect = min_area_rect(origin + np.stack([jj, ii], 1) * cell)
    z_c = float(p0[2])
    return {"level": True, "z": z_c, "normal": n, "tilt_deg": tilt, "point": p0, "origin": origin, "cell_m": cell,
            "surface": surface, "occupied": occupied, "free": free, "rect": rect,
            "n_points": int((on & marked).sum()), "seen": plane_seen}, None


def cell_xyz(s, i, j):
    """The centre of cell (i, j) on the plane, in the frame."""
    xy = s["origin"] + np.array([j, i], float) * s["cell_m"]
    n, p0 = s["normal"], s["point"]
    z = p0[2] - (n[0] * (xy[0] - p0[0]) + n[1] * (xy[1] - p0[1])) / n[2]
    return np.array([xy[0], xy[1], z])


def plane_z_at(s, xy):
    n, p0 = s["normal"], s["point"]
    return float(p0[2] - (n[0] * (xy[0] - p0[0]) + n[1] * (xy[1] - p0[1])) / n[2])


def choose_spot(s, reachable, want=None, in_band=None, max_tries=40):
    """(spot (x, y, z on the plane), None) or (None, why): the free cell nearest `want` (x, y;
    None: the centre of the free cells in_band keeps) that reachable(spot) passes, nearest
    first, at most max_tries tested. in_band(xy) is a cheap pre-filter (the arm's reach band)
    run on every free cell; reachable(p) is the full test."""
    ii, jj = np.nonzero(s["free"])
    if not len(ii):
        if not s["surface"].any() or not (s["surface"] & ~s["occupied"]).any():
            return None, "the table is full: no free spot on it"
        return None, "no spot on the table is clear enough for the package (too much on it, or too small)"
    pts = np.array([cell_xyz(s, i, j) for i, j in zip(ii, jj)])
    if in_band is not None:
        keep = np.array([bool(in_band(p)) for p in pts])
        if not keep.any():
            return None, "the free part of the table is out of the arm's reach from here"
        pts = pts[keep]
    if want is None:
        want = pts[:, :2].mean(0)
    order = np.argsort(np.hypot(pts[:, 0] - want[0], pts[:, 1] - want[1]))
    for k in order[:max_tries]:
        if reachable(pts[k]):
            return pts[k], None
    return None, "no free spot on the table is inside the arm's reach"
