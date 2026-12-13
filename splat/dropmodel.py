#!/usr/bin/env python3
"""A clean, clickable model of a saved map: the operator view's Reconstruction mode.

    python3 splat/dropmodel.py DATASET_DIR OUT_DIR      # a keyframe set from splat/dataset.py

The splat is for looking at, not for pointing into. It is fog wherever the head camera
never looked (above the shelves, behind the walls, the far side of everything), so from
far enough out the operator sees mostly floaters; and a gaussian has no surface, so a
click has no exact depth to land on. This builds what a drop point needs instead, from
the same keyframe set (depth + poses in the fleet `map` frame), numpy + scipy + Pillow:

  voxels    every keyframe's depth back-projected into VOXEL_M cubes, and only cubes
            that pass all of these survive:
              * depth in [depth_min, depth_max] (5 m: see DEFAULTS for why not less);
              * no depth edge: a pixel that bends the surface by more than edge_frac
                (flying_mask) is half foreground half background, and floats in mid-air;
              * seen from min_views different keyframes: one frame's noise is in one
                frame, a real surface is in every frame that looks at it;
              * between the floor and ceiling_m above it (the floor is found, not assumed);
              * in a connected cluster of min_cluster cubes or more.
  surfaces  the flat, horizontal tops the arm could set a package on: top cubes (with
            clear_m of nothing above them) at min_height..max_height over the floor,
            joined, one height band of flat_tol at a time (a table with things on it is
            still a table), into sheets of min_area or more that survive losing solid_m
            off every edge (a strip holds no package), the max_surfaces biggest, and STANDING
            on something: min_support cubes between the floor and the top, under it or within
            support_m of its edge (legs, shelf sides). Each one is a footprint of cells at
            one height, what the view highlights and hit-tests.

Writes OUT_DIR/drop.json (metadata + surfaces) and OUT_DIR/drop.bin (the voxels:
int16 ix, iy, iz + uint8 r, g, b + 1 pad byte, little endian, 10 bytes each, cube
centre = origin + (i + 0.5) * voxel). Cells are [ix, iy] in the same grid.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import movers  # noqa: E402

DEFAULTS = {
    "voxel_m": 0.04,
    "decimate": 2,          # every Nth depth pixel each way; a keyframe overlaps its neighbours anyway
    "depth_min": 0.3,       # m, the D435's near limit
    # m. Not 3 (where D435 noise starts to grow): a head camera 1.24 m up and looking level
    # first sees the floor ~3.1 m out, and without the floor every height is wrong
    # (fleet_warehouse_test, 2026-12-03: the "floor" came out at a shelf, 1.12 m). min_views
    # is what removes far noise; 5 m only drops the worst of it.
    "depth_max": 5.0,
    "edge_frac": 0.04,      # a bend this big (fraction of depth) marks a flying pixel (flying_mask)
    "min_views": 3,         # keyframes that must see a cube
    "min_views_above": 6,   # ...and this many for a cube above the floor
    "ceiling_m": 2.4,       # crop this far above the floor: the roof is never a drop point
    "min_cluster": 40,      # cubes; smaller connected clusters are floaters
    # surfaces
    # m over the floor: lower is floor clutter, not a table. Was 0.15 until seh6040_4
    # (2026-12-06), where every "surface" under 0.3 m was a second lap's floor or a chair base.
    "min_height": 0.30,
    "max_height": 1.6,      # m over the floor
    "clear_m": 0.20,        # nothing this far above a top cube (a package has to fit)
    "flat_tol": 0.06,       # m: a sheet thicker than this is not one flat top
    "min_area": 0.12,       # m^2 (~35 x 35 cm): a package and room to miss by
    "table_band_m": 0.0,    # > 0: only tops this close to the room's table height (tables_only); 0: all
    "surface_m": 0.04,      # tops are looked for on cubes at least this big (find_surfaces)
    "solid_m": 0.12,        # a top must survive losing this much off every edge (strips don't)
    # ...and what survived then takes back the flat cells within this of it. solid_m decides
    # WHETHER there is a top; it must not also decide its outline. A bench with a keyboard
    # and a monitor on it is a wide top with notches, and shaving 12 cm off every notch and
    # giving back only what a square can left clearly flat bench unmarked: seh5040,
    # 2026-12-12, 5.5 of 11.1 m2 of clear table-height top marked; 7.2 with this, the same
    # 10 tops. Bounded, not the whole connected flat band: unbounded it ran out along
    # every ledge and cable tray the bench touches. 0 turns it off.
    "regrow_m": 0.24,
    "regrow_tol": 0.06,     # ...also through flat cells this far above or below its band
    "stack_m": 0.30,        # two tops over the same spot closer than this in height are one
    # The biggest N. A cluttered room has a hundred small flat things (chair seats, box
    # lids, the top of a monitor); offered all at once they bury the tables.
    "max_surfaces": 40,
    # A table or shelf stands on legs or sides; a "ghost floor" stands on nothing. A map
    # recorded in two sessions can hold the floor twice, the second copy offset in z
    # (warehouse, 2026-12-03: an 8.9 m^2 "surface" 0.20 m up, the floor under it and
    # nothing between). Every real top in that map had 100+ cubes of support; it had 0.
    "min_support": 5,       # cubes between the floor and the top...
    "support_m": 0.12,      # ...under the top or this close to its edge
    "max_grid_cells": 250_000_000,  # dense grid for the cluster / surface steps; skip them above
}
FRAME_REDUCE = 40           # keyframes between merges of the running voxel tally
BIN_DTYPE = np.dtype([("ix", "<i2"), ("iy", "<i2"), ("iz", "<i2"),
                      ("r", "u1"), ("g", "u1"), ("b", "u1"), ("pad", "u1")])
WIDE_NAME = "drop.wide.bin"   # every cube min_views saw, positions only (for splat/clean.py)
OFFSET = 1 << 20            # key packing: 21 bits per axis, +-40 km at 4 cm


class DropModelError(RuntimeError):
    pass


def _pack(k: np.ndarray) -> np.ndarray:
    k = k.astype(np.int64) + OFFSET
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def _unpack(p: np.ndarray) -> np.ndarray:
    m = (1 << 21) - 1
    return np.stack([(p >> 42) & m, (p >> 21) & m, p & m], axis=1) - OFFSET


def flying_mask(z: np.ndarray, frac: float) -> np.ndarray:
    """True where a depth pixel is not on a smooth surface: its second difference along a
    row or a column, |z[i-1] - 2 z[i] + z[i+1]|, is over frac * z, or a neighbour has no
    depth. Both pixels beside a depth jump fail it, and so does a "flying pixel" halfway
    between the near and the far surface: those back-project to the classic mid-air streaks.

    Not the first difference: a surface seen at a low angle (a table top from across the
    room, the floor a few metres out) has a large depth step from row to row but no bend,
    and a first-difference test threw nearly all of a synthetic table top away (2026-12-03)."""
    bad = np.zeros(z.shape, bool)
    tol = frac * z
    d2 = np.abs(z[:-2, :] - 2 * z[1:-1, :] + z[2:, :])
    bad[1:-1, :] |= d2 > tol[1:-1, :]
    d2 = np.abs(z[:, :-2] - 2 * z[:, 1:-1] + z[:, 2:])
    bad[:, 1:-1] |= d2 > tol[:, 1:-1]
    # a missing neighbour is an edge too: the far side of a silhouette reads as no data
    miss = z <= 0
    bad[1:, :] |= miss[:-1, :]
    bad[:-1, :] |= miss[1:, :]
    bad[:, 1:] |= miss[:, :-1]
    bad[:, :-1] |= miss[:, 1:]
    return bad


def frame_points(depth_m: np.ndarray, rgb: np.ndarray | None, f: dict, c: dict):
    """One keyframe -> (xyz in map, rgb uint8) after the depth-range and edge filters."""
    dec = max(1, int(c["decimate"]))
    z = depth_m[::dec, ::dec].astype(np.float32)
    z = np.where((z >= c["depth_min"]) & (z <= c["depth_max"]), z, 0.0)
    ok = (z > 0) & ~flying_mask(z, c["edge_frac"])
    dh, dw = depth_m.shape
    sx, sy = dw / f["w"], dh / f["h"]          # depth may be stored at another size
    v, u = np.nonzero(ok)
    zz = z[v, u].astype(np.float64)
    uu = u.astype(np.float64) * dec
    vv = v.astype(np.float64) * dec
    x = (uu - f["cx"] * sx) / (f["fl_x"] * sx) * zz
    y = (vv - f["cy"] * sy) / (f["fl_y"] * sy) * zz
    T = np.asarray(f["transform_matrix"], dtype=np.float64)   # OpenCV c2w
    pts = np.stack([x, y, zz], axis=1) @ T[:3, :3].T + T[:3, 3]
    if rgb is not None:
        ih, iw = rgb.shape[:2]
        ui = np.clip((uu / sx * iw / f["w"]).astype(int), 0, iw - 1)
        vi = np.clip((vv / sy * ih / f["h"]).astype(int), 0, ih - 1)
        col = rgb[vi, ui].astype(np.uint8)
    else:
        col = np.full((len(pts), 3), 160, np.uint8)
    return pts, col


class _Tally:
    """Voxel key -> (keyframes that saw it, colour sum), merged every FRAME_REDUCE frames."""

    def __init__(self):
        self.keys = np.zeros(0, np.int64)
        self.views = np.zeros(0, np.int64)
        self.rgb = np.zeros((0, 4), np.float64)     # colour, and the points' mean z
        self.pend: list[tuple] = []

    def add_frame(self, keys: np.ndarray, rgb: np.ndarray) -> None:
        if not len(keys):
            return
        u, inv = np.unique(keys, return_inverse=True)
        n = np.bincount(inv, minlength=len(u)).astype(np.float64)
        s = np.stack([np.bincount(inv, weights=rgb[:, a], minlength=len(u)) for a in range(rgb.shape[1])], 1)
        # one VIEW per frame, whatever number of pixels landed in the cube
        self.pend.append((u, np.ones(len(u), np.int64), s / n[:, None]))
        if len(self.pend) >= FRAME_REDUCE:
            self.reduce()

    def reduce(self) -> None:
        if not self.pend:
            return
        ks = np.concatenate([self.keys] + [p[0] for p in self.pend])
        vs = np.concatenate([self.views] + [p[1] for p in self.pend])
        cs = np.concatenate([self.rgb * self.views[:, None]] + [p[2] for p in self.pend])
        self.pend = []
        u, inv = np.unique(ks, return_inverse=True)
        self.views = np.bincount(inv, weights=vs, minlength=len(u)).astype(np.int64)
        tot = np.stack([np.bincount(inv, weights=cs[:, a], minlength=len(u)) for a in range(cs.shape[1])], 1)
        self.rgb = tot / np.maximum(self.views, 1)[:, None]
        self.keys = u


def find_floor(iz: np.ndarray) -> int:
    """The floor's cube layer: the most populated layer in the lowest 40% of the cubes.
    A warehouse floor is the biggest horizontal surface the head camera sees."""
    if not len(iz):
        raise DropModelError("no voxels survived the filters")
    lo = np.percentile(iz, 40)
    low = iz[iz <= lo]
    vals, counts = np.unique(low, return_counts=True)
    return int(vals[np.argmax(counts)])


def find_surfaces(ijk: np.ndarray, voxel: float, floor_iz: int, c: dict, log=print,
                  zs: np.ndarray | None = None, views: np.ndarray | None = None) -> list[dict]:
    """Flat tops (_find_surfaces), looked for on cubes of surface_m or more whatever size
    the model's own cubes are. A whole number of model cubes makes one surface cube, so a
    top's cells come back as model cells and nothing lands half in one.

    Finer cubes each catch fewer depth points and fewer keyframes, so a table top built at
    3 cm is a sheet full of holes and the bands cut it into strips: the same three maps
    marked 6.1, 6.0 and 7.0 m2 of top at 3 cm against 10 to 15 at 4 cm (seh6040_4, seh3040,
    seh5040, 2026-12-12). Found on 6 cm cubes made of those 3 cm ones: 11.0, 10.7, 9.6."""
    f = int(math.ceil(c.get("surface_m", 0.0) / voxel - 1e-6))
    if f <= 1 or not len(ijk):
        return tables_only(_find_surfaces(ijk, voxel, floor_iz, c, log, zs=zs, views=views), c, log)
    big, inv = np.unique(ijk // f, axis=0, return_inverse=True)
    inv = inv.ravel()
    bz = bv = None
    if zs is not None:
        # A surface cube's height is that of the model cubes in its highest filled layer:
        # the ones under them are the inside of the thing, not its top.
        w = np.ones(len(ijk), np.float64) if views is None else np.asarray(views, np.float64)
        kmax = np.full(len(big), -(1 << 30))
        np.maximum.at(kmax, inv, ijk[:, 2])
        on_top = (ijk[:, 2] == kmax[inv]) & (w > 0)
        sw = np.bincount(inv[on_top], w[on_top], len(big))
        sz = np.bincount(inv[on_top], (w * zs)[on_top], len(big))
        bz = np.where(sw > 0, sz / np.maximum(sw, 1e-9), np.nan).astype(np.float32)
        bv = np.zeros(len(big), np.float32)
        np.maximum.at(bv, inv, w.astype(np.float32))
    out = _find_surfaces(big, voxel * f, int(round((floor_iz + 1) / f)) - 1, c, log, zs=bz, views=bv)
    di, dj = [a.ravel() for a in np.meshgrid(np.arange(f), np.arange(f), indexing="ij")]
    for s in out:
        cells = np.asarray(s["cells"], int)
        s["cells"] = np.stack([(cells[:, :1] * f + di).ravel(), (cells[:, 1:] * f + dj).ravel()], 1).tolist()
        s["height"] = round(s["z"] - (floor_iz + 1.0) * voxel, 4)
    return tables_only(out, c, log)


def tables_only(surfaces: list, c: dict, log=print) -> list:
    """The tops at the room's table height, when table_band_m says so (0: all of them).

    A lab's benches are all one height, and most of the flat top in the room is theirs: the
    height with the most top area within table_band_m of it is the tables', and a top
    further than that from it is something else. In the three seh maps every bench is at
    0.81 to 0.93 m, and what else was offered was a cardboard box, a cabinet, a wall ledge,
    monitor and shelf tops at 0.98 to 1.45 m and low boxes at 0.23 m (2026-12-12: "only
    the tables should be detected")."""
    band = float(c.get("table_band_m", 0.0))
    if band <= 0 or not surfaces:
        return surfaces
    h = np.array([s["height"] for s in surfaces])
    a = np.array([s["area_m2"] for s in surfaces])
    table = h[int(np.argmax([a[np.abs(h - x) <= band].sum() for x in h]))]
    near = np.abs(h - table) <= band
    table = float(np.average(h[near], weights=a[near]))        # the benches' own height, not one bench's
    keep = [s for s in surfaces if abs(s["height"] - table) <= band]
    log(f"  tables at {table:.2f} m: {len(keep)} of {len(surfaces)} tops within {band:.2f} m of it kept")
    for i, s in enumerate(keep):
        s["id"] = i
    return keep


def _find_surfaces(ijk: np.ndarray, voxel: float, floor_iz: int, c: dict, log=print,
                   zs: np.ndarray | None = None, views: np.ndarray | None = None) -> list[dict]:
    """Flat horizontal tops over the floor (see the module docstring).

    zs, views: the mean height of the depth points in each cube and how many keyframes saw
    it, when known. A top's z is then where most keyframes put it: the view-weighted
    median of zs over its columns, through the band and flat_tol below it. Without them it
    is the top face of the cube layer, and that is the upper edge of the depth noise, not
    the table: against the splat the highlighted top floated 4.5 cm over it (seh6040_4,
    2026-12-07; the mean height of the top cubes alone still left 3 cm)."""
    from scipy import ndimage

    if not len(ijk):
        return []
    lo = ijk.min(axis=0)
    dims = ijk.max(axis=0) - lo + 1
    if int(np.prod(dims)) > c["max_grid_cells"]:
        log(f"  surfaces: grid {tuple(dims)} too big, skipped")
        return []
    occ = np.zeros(tuple(dims), bool)
    rel = ijk - lo
    occ[rel[:, 0], rel[:, 1], rel[:, 2]] = True
    zgrid = None
    if zs is not None:
        zgrid = np.full(tuple(dims), np.nan, np.float32)
        zgrid[rel[:, 0], rel[:, 1], rel[:, 2]] = zs
        wgrid = np.zeros(tuple(dims), np.float32)
        wgrid[rel[:, 0], rel[:, 1], rel[:, 2]] = 1.0 if views is None else views
    clear = max(1, int(round(c["clear_m"] / voxel)))
    # above[i, j, k]: any cube in k+1..k+clear. A cumulative sum along z does it in one pass.
    cs = np.concatenate([np.zeros(tuple(dims[:2]) + (1,), np.int32), np.cumsum(occ, axis=2, dtype=np.int32)], axis=2)
    k = np.arange(dims[2])
    hi = np.minimum(k + clear, dims[2] - 1)
    above = (cs[:, :, hi + 1] - cs[:, :, k + 1]) > 0
    top = occ & ~above
    fz = floor_iz - lo[2]
    kmin = fz + int(math.ceil(c["min_height"] / voxel))
    kmax = fz + int(math.floor(c["max_height"] / voxel))
    top[:, :, :max(0, kmin)] = False
    top[:, :, max(0, kmax + 1):] = False
    # A flat top is looked for one height band at a time, not as a connected blob of top
    # cubes. A real table has things on it, and their tops touch the table's: the blob is
    # then the table plus every monitor, box and chair back, far too thick to pass as
    # flat, and the whole table was thrown out (seh6040_4, 2026-12-06: 15 m2 of bench
    # tops at 0.88-0.96 m in one blob 23 layers tall, no surface found over 0.2 m). A band
    # is flat_tol thick (a top sampled by noisy depth wanders a layer up and down), bands
    # overlap, and the bigger candidate wins where two bands see the same top.
    flat_layers = max(1, int(round(c["flat_tol"] / voxel)))
    min_cells = c["min_area"] / (voxel * voxel)
    solid = max(1, int(round(c["solid_m"] / voxel)))
    stack = max(flat_layers + 1, int(round(c["stack_m"] / voxel)))
    cands = []
    for k0 in range(max(0, kmin), min(dims[2], kmax + 1)):
        k1 = min(dims[2], k0 + flat_layers + 1, kmax + 1)
        slab = top[:, :, k0:k1]
        flat = slab.any(axis=2)
        if flat.sum() < min_cells:
            continue
        lab, n = ndimage.label(flat, structure=np.ones((3, 3), bool))
        for li, sl in enumerate(ndimage.find_objects(lab), start=1):
            m = lab[sl] == li
            if m.sum() < min_cells / 2:          # closing below can still fill it out
                continue
            # Depth leaves pinholes in a top (specular spots, the arm's own shadow): close
            # them so a click in one still hits the table.
            cells2 = ndimage.binary_closing(np.pad(m, 1), iterations=1)[1:-1, 1:-1]
            cells2 = ndimage.binary_fill_holes(cells2)
            # What is left after shaving solid_m off every edge is the part a package can
            # sit on. A band cut through anything sloped or cluttered is a strip or a
            # scatter of them, with plenty of area and nowhere to put a box; opened, it is
            # gone (seh6040_4 without this: 403 "surfaces").
            core = ndimage.binary_opening(np.pad(cells2, solid + 1), np.ones((3, 3), bool),
                                          iterations=solid)[solid + 1:-solid - 1, solid + 1:-solid - 1]
            if core.sum() < min_cells:
                continue
            # The flat cells around what survived (DEFAULTS regrow_m): only through cells
            # of this band's own closed top, so never over an edge or onto what stands on it.
            grow = int(round(c.get("regrow_m", 0.0) / voxel))
            ext_up = int(round(c.get("regrow_tol", 0.0) / voxel)) if grow > 0 else 0
            if grow > 0:
                # ...and of the bands next to it (regrow_tol): one table is not one height
                # across a map. Its far end sits a few centimetres off after a second lap,
                # and a band stopped there (seh5040, 2026-12-12: benches marked in patches).
                ext = int(round(c.get("regrow_tol", 0.0) / voxel))
                sl2 = tuple(slice(max(0, a.start - grow), min(d, a.stop + grow)) for a, d in zip(sl, dims[:2]))
                off = (sl[0].start - sl2[0].start, sl[1].start - sl2[1].start)
                inner = (slice(off[0], off[0] + cells2.shape[0]), slice(off[1], off[1] + cells2.shape[1]))
                mask = top[sl2[0], sl2[1], max(0, k0 - ext):min(dims[2], k1 + ext)].any(axis=2) if ext > 0 \
                    else np.zeros((sl2[0].stop - sl2[0].start, sl2[1].stop - sl2[1].start), bool)
                if ext > 0:
                    mask = ndimage.binary_closing(np.pad(mask, 1), iterations=1)[1:-1, 1:-1]
                mask[inner] |= cells2
                seed = np.zeros_like(mask)
                seed[inner] = core
                core = ndimage.binary_dilation(seed, np.ones((3, 3), bool), iterations=grow, mask=mask)
                core = ndimage.binary_fill_holes(core)
                sl = sl2
                m = flat[sl]
            # Not the cells with something standing on them. Closing and filling holes put
            # them back (the top is not seen under a box, so it is a hole in it), and the
            # operator was offered the bag on the bench as bench (seh5040, 2026-12-12).
            # Anything from just over the top, past the height steps regrow allows, up to
            # clear_m counts; a hole with nothing over it is still filled.
            over = min(dims[2], k1 + ext_up)
            core = core & ~occ[sl[0], sl[1], over:min(dims[2], over + clear)].any(axis=2)
            if core.sum() < min_cells:
                continue
            cells2 = core
            m = m & core
            if not m.any():
                continue
            ii, jj = np.nonzero(m)
            kk = k0 + np.argmax(slab[sl][ii, jj], axis=1)     # each column's lowest top cube in the band
            zmeas = None
            if zgrid is not None:
                ka = max(0, k0 - flat_layers - 1)
                zm = zgrid[ii + sl[0].start, jj + sl[1].start, ka:k1].ravel()
                wm = wgrid[ii + sl[0].start, jj + sl[1].start, ka:k1].ravel()
                ok = np.isfinite(zm) & (wm > 0)
                if ok.any():
                    o = np.argsort(zm[ok])
                    cw = np.cumsum(wm[ok][o])
                    zmeas = float(zm[ok][o][np.searchsorted(cw, cw[-1] / 2)])
            cands.append((int(cells2.sum()), k0, sl, cells2, float(np.median(kk)), zmeas))
    cands.sort(key=lambda t: -t[0])
    taken = np.zeros(tuple(dims[:2]), np.int32)     # 1 + the band an accepted top took a cell in
    out = []
    for _, k0, sl, cells2, top_rel, zmeas in cands:
        prev = taken[sl][cells2]
        # A top already taken at about this height, under or over this one: the same top
        # seen again a layer off, the same top from a second lap a few centimetres higher,
        # or the lid of whatever is standing on it. One of them is the drop point, and it
        # is the bigger. Further apart than stack_m they are shelves, and both stay.
        same = (prev > 0) & (np.abs(prev - 1 - k0) <= stack)
        if same.mean() > 0.3:
            continue
        if _support(occ, cells2, sl, int(round(top_rel)), fz, c, voxel) < c["min_support"]:
            continue
        taken[sl][cells2 & (taken[sl] == 0)] = k0 + 1
        top_k = top_rel + lo[2]
        ci, cj = np.nonzero(cells2)
        gi, gj = ci + sl[0].start + lo[0], cj + sl[1].start + lo[1]
        z = zmeas if zmeas is not None else (top_k + 1.0) * voxel   # measured, else the layer's top face
        cx, cy = (gi.mean() + 0.5) * voxel, (gj.mean() + 0.5) * voxel
        out.append({
            "z": round(z, 4),
            "height": round(z - (floor_iz + 1.0) * voxel, 4),
            "area_m2": round(float(len(gi)) * voxel * voxel, 4),
            "center": [round(cx, 4), round(cy, 4)],
            "bbox": [round(float(gi.min()) * voxel, 4), round(float(gj.min()) * voxel, 4),
                     round(float(gi.max() + 1) * voxel, 4), round(float(gj.max() + 1) * voxel, 4)],
            "cells": np.stack([gi, gj], 1).astype(int).tolist(),
        })
    out.sort(key=lambda s: -s["area_m2"])
    del out[int(c["max_surfaces"]):]
    for i, s in enumerate(out):
        s["id"] = i
    return out


def _support(occ, cells2, sl, top_k: int, fz: int, c: dict, voxel: float) -> int:
    """Cubes strictly between the floor (+1 layer of slack) and the top (-1), under the
    footprint grown by support_m. All indices are in occ's grid."""
    from scipy import ndimage

    grow = max(1, int(round(c["support_m"] / voxel)))
    x0, y0 = sl[0].start - grow, sl[1].start - grow
    m = ndimage.binary_dilation(np.pad(cells2, grow), iterations=grow)
    # clip the grown footprint to the grid
    gx0, gy0 = max(0, x0), max(0, y0)
    gx1, gy1 = min(occ.shape[0], x0 + m.shape[0]), min(occ.shape[1], y0 + m.shape[1])
    m = m[gx0 - x0:gx1 - x0, gy0 - y0:gy1 - y0]
    k0, k1 = max(0, fz + 2), max(0, top_k - 1)
    if k1 <= k0:
        return 0
    return int((occ[gx0:gx1, gy0:gy1, k0:k1] & m[:, :, None]).sum())


# A corrected pose further than this from the dataset's is not a correction of it: the
# file is from another recording of the map (train.py moves a keyframe by about half a
# centimetre and a quarter of a degree, a few cm at most).
POSE_MAX_M, POSE_MAX_DEG = 0.25, 5.0


def load_poses(path: Path, frames: list[dict]) -> list | None:
    """train.py's corrected cameras (keyframe_poses.json: one c2w per keyframe, in
    transforms.json order) when they are corrections of THESE frames; else None.

    The splat is trained from the corrected cameras and the cubes used to be built from
    the dataset's, so in the Reconstruction view the highlighted top sat a few centimetres off
    the table the splat draws (2026-12-07). Built from the same cameras, they agree.
    """
    try:
        poses = np.asarray(json.loads(Path(path).read_text()), dtype=np.float64)
    except (OSError, ValueError):
        return None
    if poses.shape != (len(frames), 4, 4):
        return None
    ref = np.asarray([f["transform_matrix"] for f in frames], dtype=np.float64)
    if np.linalg.norm(poses[:, :3, 3] - ref[:, :3, 3], axis=1).max() > POSE_MAX_M:
        return None
    rel = np.einsum("nij,nkj->nik", poses[:, :3, :3], ref[:, :3, :3])
    ang = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    if ang.max() > POSE_MAX_DEG:
        return None
    return poses.tolist()


def build(ds_dir: Path, out_dir: Path, cfg: dict | None = None, log=print, should_stop=None,
          poses: list | None = None, poses_from: str | None = None) -> dict:
    """Keyframe set -> drop.json + drop.bin. Returns the summary that drop.json carries.

    poses: a c2w per frame of transforms.json, used in place of its own (load_poses);
    poses_from says whose they are, for drop.json."""
    from PIL import Image

    c = {**DEFAULTS, **(cfg or {})}
    voxel = float(c["voxel_m"])
    ds_dir, out_dir = Path(ds_dir), Path(out_dir)
    meta = json.loads((ds_dir / "transforms.json").read_text())
    scale = float(meta.get("depth_unit_scale_factor", 0.001))
    every = meta.get("frames", [])
    if poses is not None:
        if len(poses) != len(every):
            raise DropModelError(f"{len(poses)} poses for {len(every)} keyframes")
        every = [{**f, "transform_matrix": p} for f, p in zip(every, poses)]
    frames = [f for f in every if f.get("depth_file_path")]
    if not frames:
        raise DropModelError("the keyframe set has no depth")
    # Tops are found on cubes of surface_m whatever size the model's are, from a second
    # tally of the same depth points. Small cubes each catch few points from few keyframes,
    # so min_views thins a table top out before any surface step sees it: seh5040 at 1.5 cm
    # kept 3 tops of the 12 it has at 3 cm (2026-12-12). Joining the small cubes back into
    # big ones (find_surfaces) only helps with what survived that.
    sv = float(c.get("surface_m", 0.0))
    sv = sv if sv > voxel + 1e-9 else None
    tally, stally = _Tally(), (_Tally() if sv else None)
    n_masked = 0
    for n, f in enumerate(frames):
        if should_stop and should_stop():
            raise InterruptedError("cancelled")
        d = np.asarray(Image.open(ds_dir / f["depth_file_path"]), dtype=np.float32) * scale
        # What moves (splat/movers.py) is not the room: a chair's cubes would keep its
        # gaussians through Clean, and a chair seat is flat enough to be offered as a drop.
        m = movers.load(ds_dir, f, (d.shape[1], d.shape[0]))
        if m is not None:
            d = np.where(m, 0.0, d)
            n_masked += 1
        try:
            rgb = np.asarray(Image.open(ds_dir / f["file_path"]).convert("RGB"))
        except OSError:
            rgb = None
        pts, col = frame_points(d, rgb, f, c)
        # The points' height rides along with their colour: a fourth column, averaged the same way.
        cols = np.column_stack([col.astype(np.float64), pts[:, 2]])
        tally.add_frame(_pack(np.floor(pts / voxel)), cols)
        if stally is not None:
            stally.add_frame(_pack(np.floor(pts / sv)), cols)
        if n and n % 200 == 0:
            log(f"  {n}/{len(frames)} keyframes")
    if n_masked:
        log(f"  movers masked out of {n_masked} keyframes")
    ijk, rgb, floor_iz, wide = _solid_cubes(tally, voxel, c, log)
    floor_z = (floor_iz + 1.0) * voxel
    rgb, zs, seen = rgb[:, :3], rgb[:, 3], rgb[:, 4]
    if stally is None:
        surfaces = find_surfaces(ijk, voxel, floor_iz, c, log, zs=zs, views=seen)
    else:
        quiet = lambda m: None
        sijk, srgb, sfloor, _ = _solid_cubes(stally, sv, c, quiet, wide=False)
        surfaces = find_surfaces(sijk, sv, sfloor, c, log, zs=srgb[:, 3], views=srgb[:, 4])
        for s in surfaces:
            # ...handed back in the model's own cells: every one whose centre is in a
            # surface cube. Height is over the MODEL's floor, the one the page draws.
            s["cells"] = _fine_cells(np.asarray(s["cells"], int), sv, voxel)
            s["height"] = round(s["z"] - floor_z, 4)
    log(f"  {len(surfaces)} flat tops between {c['min_height']} and {c['max_height']} m"
        + (": " + ", ".join(f"{s['height']:.2f} m / {s['area_m2']:.2f} m2" for s in surfaces[:6]) if surfaces else ""))
    if len(ijk) and (np.abs(ijk).max() >= 32767):
        raise DropModelError("the map is too large for int16 voxel indices")
    rec = np.zeros(len(ijk), BIN_DTYPE)
    rec["ix"], rec["iy"], rec["iz"] = ijk.T
    c8 = np.clip(np.rint(rgb), 0, 255).astype(np.uint8)
    rec["r"], rec["g"], rec["b"] = c8.T
    lo = ijk.min(axis=0) if len(ijk) else np.zeros(3, int)
    hi = ijk.max(axis=0) + 1 if len(ijk) else np.zeros(3, int)
    summary = {
        "schema": 1,
        "frame": meta.get("world_frame", "map"),
        "map": (meta.get("meta") or {}).get("map"),
        "voxel": voxel,
        "count": int(len(rec)),
        "floor_z": round(floor_z, 4),
        "bounds": {"min": (lo * voxel).round(4).tolist(), "max": (hi * voxel).round(4).tolist()},
        "keyframes": len(frames),
        "poses": (poses_from or "corrected") if poses is not None else "dataset",
        "masked_frames": n_masked,
        "params": {k: c[k] for k in DEFAULTS},
        "surfaces": surfaces,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp = out_dir / ".drop.bin.tmp"
    rec.tofile(tmp)
    os.replace(tmp, out_dir / "drop.bin")
    wrec = np.zeros(len(wide), BIN_DTYPE)
    if len(wide) and np.abs(wide).max() < 32767:
        wrec["ix"], wrec["iy"], wrec["iz"] = wide.T
    tmp = out_dir / ".drop.wide.bin.tmp"
    wrec.tofile(tmp)
    os.replace(tmp, out_dir / WIDE_NAME)
    tmp = out_dir / ".drop.json.tmp"
    tmp.write_text(json.dumps(summary, separators=(",", ":")))
    os.replace(tmp, out_dir / "drop.json")
    return summary


def _fine_cells(cells: np.ndarray, big: float, small: float) -> list:
    """The cells of a grid of `small` metres whose centres lie in the given cells of a
    grid of `big` metres. [[i, j], ...]."""
    out = []
    for axis in (0, 1):
        lo = np.ceil(cells[:, axis] * big / small - 0.5 - 1e-9).astype(int)
        hi = np.ceil((cells[:, axis] + 1) * big / small - 0.5 - 1e-9).astype(int)   # exclusive
        out.append((lo, hi))
    (ilo, ihi), (jlo, jhi) = out
    res = []
    for a, b, c0, d in zip(ilo, ihi, jlo, jhi):
        ii, jj = np.meshgrid(np.arange(a, b), np.arange(c0, d), indexing="ij")
        res.append(np.stack([ii.ravel(), jj.ravel()], 1))
    return np.concatenate(res).tolist() if res else []


def _solid_cubes(tally, voxel: float, c: dict, log, wide: bool = True):
    """A tally of depth points -> the cubes that are the room: (ijk, [r, g, b, mean z, views]
    per cube, the floor's layer, the looser set for splat/clean.py or None)."""
    tally.reduce()
    total = len(tally.keys)
    keep = tally.views >= int(c["min_views"])
    ijk = _unpack(tally.keys[keep])
    views = tally.views[keep]
    rgb = np.column_stack([tally.rgb[keep], views])   # colour, mean z, views: filtered together below
    log(f"  {total} cubes seen, {int(keep.sum())} seen from {c['min_views']}+ keyframes")
    floor_iz = find_floor(ijk[:, 2])
    # Stricter above the floor. The floor is seen at a grazing angle from far off, by few
    # keyframes each, and thinning it leaves holes where a waypoint goes; an object is
    # seen from close by many, and the cubes only a few saw are its halo: the same chair
    # where a second lap put it, a few centimetres over (seh6040_4, 2026-12-06).
    # The looser set is still written, as drop.wide.bin: splat/clean.py keeps a gaussian
    # that is near a cube, and for that a halo cube is evidence of a surface, not noise.
    wide_set = None
    if wide:
        wide_iz = floor_iz + int(math.ceil(c["ceiling_m"] / voxel))
        wide_set = ijk[(ijk[:, 2] >= floor_iz - 1) & (ijk[:, 2] <= wide_iz)]
        wide_set, _ = _drop_small_clusters(wide_set, np.zeros((len(wide_set), 3)), int(c["min_cluster"]),
                                           int(c["max_grid_cells"]), lambda m: None)
    solid = (ijk[:, 2] <= floor_iz + 1) | (views >= int(c["min_views_above"]))
    ijk, rgb = ijk[solid], rgb[solid]
    log(f"  {int(solid.sum())} left with {c['min_views_above']}+ keyframes above the floor")
    top_iz = floor_iz + int(math.ceil(c["ceiling_m"] / voxel))
    band = (ijk[:, 2] >= floor_iz - 1) & (ijk[:, 2] <= top_iz)
    ijk, rgb = ijk[band], rgb[band]
    log(f"  floor at z = {(floor_iz + 1.0) * voxel:.2f} m; {len(ijk)} cubes between it and {c['ceiling_m']} m above")
    ijk, rgb = _drop_small_clusters(ijk, rgb, int(c["min_cluster"]), int(c["max_grid_cells"]), log)
    return ijk, rgb, floor_iz, wide_set


def _drop_small_clusters(ijk, rgb, min_cluster: int, max_cells: int, log):
    from scipy import ndimage

    if not len(ijk) or min_cluster <= 1:
        return ijk, rgb
    lo = ijk.min(axis=0)
    dims = ijk.max(axis=0) - lo + 1
    if int(np.prod(dims)) > max_cells:
        log(f"  clusters: grid {tuple(dims)} too big, skipped")
        return ijk, rgb
    occ = np.zeros(tuple(dims), bool)
    rel = ijk - lo
    occ[rel[:, 0], rel[:, 1], rel[:, 2]] = True
    lab, n = ndimage.label(occ, structure=np.ones((3, 3, 3), bool))
    sizes = np.bincount(lab.ravel())
    keep = sizes[lab[rel[:, 0], rel[:, 1], rel[:, 2]]] >= min_cluster
    log(f"  {n} clusters, {int((~keep).sum())} cubes in clusters under {min_cluster} removed")
    return ijk[keep], rgb[keep]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dataset", type=Path)
    ap.add_argument("out", type=Path)
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=type(v), default=None)
    a = ap.parse_args(argv)
    cfg = {k: getattr(a, k) for k in DEFAULTS if getattr(a, k) is not None}
    try:
        s = build(a.dataset, a.out, cfg)
    except DropModelError as e:
        print(f"dropmodel: {e}", file=sys.stderr)
        return 1
    print(f"{s['count']} voxels, {len(s['surfaces'])} surfaces -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
