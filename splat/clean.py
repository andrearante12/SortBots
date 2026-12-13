#!/usr/bin/env python3
"""Clean a trained splat against the map's own depth: floaters and fog out.

    python3 splat/clean.py JOB_DIR        # reads model.splat + drop.json/drop.bin there,
                                          # writes model.clean.splat beside them
    python3 splat/clean.py --map NAME     # the map's newest job that has both
                                          # (scripts/splat.sh clean NAME)

The worker runs this at the end of every splat job. Run by hand it redoes only the
filter, in seconds: change `clean:` in configs/splat.yaml (or pass --margin-m ...),
run it, reload the Splat view. The worker serves the file as it is on disk.

A splat is trained to reproduce the keyframes, nothing else. Where no keyframe
constrains it (free space between the camera and a wall, above the shelves, behind
everything) the trainer leaves whatever lowered the loss: floaters, haze, needles.
From a keyframe's own pose they are invisible; from any other, they are the picture.

Most splat pipelines have only RGB to tell a floater from a surface. We have metric
depth for every keyframe, and splat/dropmodel.py already turns it into an occupancy
that is hard to fool: cubes seen from several keyframes, no flying pixels, floor to
ceiling, no small clusters (drop.bin). A gaussian that is not near one of those cubes
is not on anything any camera measured. This keeps a gaussian only when:

  near      its centre is within margin_m of an occupied cube, OR it lies on the floor
            (within floor_keep_m of the floor's height, inside the room's outline). A
            D435 gives no depth on a shiny floor at a grazing angle, so the floor has
            holes in the cubes where the trainer, from colour, got it right
            (seh6040_4, 2026-12-06: cubes under 78% of the free floor);
  band      it is between the floor (less margin_m) and ceiling_m above it;
  opacity   its opacity is min_opacity or more: fainter ones are haze that only
            adds up when many are seen through at once, zoomed out;
  size      its longest axis is max_scale_m or less;
  needle    it is not a needle: longest axis over needle_min_m AND over needle_ratio
            times the middle one. Not longest / SHORTEST: a gaussian on a wall is a
            flat disc, a thousand times wider than thick, and is exactly what to keep.

It works on model.splat (splat/convert.py's 32-byte records), not model.ply: position,
linear scale and opacity are all there, the order (most visible first) is kept, and a
splat fetched from the worker can be cleaned on another machine. model.splat is never
touched: real surfaces that gave no depth (glass, black or shiny things, anything past
the drop model's depth_max) fail `near` too, so the viewer keeps Raw one click away.

Then the floor is filled in (floor_fill): where the room's outline has no floor
gaussian at all, because no keyframe looked there, a flat patch goes in at the height
and colour of the nearest floor that was seen. The floor is the one surface this is
honest for: its plane is measured, and it is where a hole reads as "broken" from an
orbiting camera. A patch is a guess at COLOUR only, it is in model.clean.splat only,
and nothing is patched further than fill_reach_m from real floor.

The flat tops the drop model found get the same (top_fill): a table top is one measured
plane, and the trainer left it a scatter of 5 mm specks with gaps between them that read
as see-through smear from anywhere but a keyframe (seh3040, 2026-12-07: the 2 m2 bench
had opaque cover over half its cells). Each top over top_min_area_m2 gets a flat patch
in every cell its trained gaussians don't cover, coloured from the top's own gaussians
nearest it, never where something stands on it.

numpy + scipy, no torch, no GPU; ~1.5 M gaussians against ~0.5 M cubes is seconds.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from convert import SPLAT_DTYPE, write_splat  # noqa: E402
from dropmodel import BIN_DTYPE, WIDE_NAME  # noqa: E402

CONFIG = HERE.parent / "configs" / "splat.yaml"

DEFAULTS = {
    "enabled": True,
    # m, three 4 cm cubes. The cubes are a strict set (min_views, the edge test), so a real
    # surface's rim and its thin parts are often a cube or two short of the gaussians on them.
    "margin_m": 0.12,
    # ...and for a job splat/fill.py has trained on painted views: the back of a chair is
    # further from the cubes on its front than a rim is. Still near something measured: a
    # wall the painter made up where no depth ever was does not pass.
    "fill_margin_m": 0.30,
    "ceiling_m": 2.4,        # over the floor, as the drop model's own crop
    "min_opacity": 0.05,
    "max_scale_m": 0.5,      # longest axis (one standard deviation, as stored)
    "needle_ratio": 10.0,    # longest / middle axis...
    "needle_min_m": 0.10,    # ...and only when the longest is over this
    # the floor
    "floor_keep_m": 0.06,    # this close to the floor's height counts as on it
    "outline_close_m": 0.6,  # the room's outline: the cubes' footprint, gaps this wide closed
    "floor_fill": True,
    "fill_cover": 0.70,     # a cell the floor gaussians hide less than this much of gets a patch
    "floor_dark_frac": 0.25, # a floor gaussian darker than this much of the floor's median is a black spot: removed
    "fill_cell_m": 0.04,     # one patch per cell of this size
    "fill_alpha": 0.30,      # a floor gaussian this opaque lends a patch its height and colour
    "fill_reach_m": 1.5,     # no patch further than this from floor that was seen
    # the flat tops (drop.json surfaces; top_patches())
    "top_fill": True,
    "top_min_area_m2": 0.3,  # smaller tops (box lids, chair seats) are left as trained
    # A gaussian this close to a top's height is on it. The trained top is a sheet a few cm
    # thick, mostly under the measured height (seh3040's bench: opaque ones down to -6 cm).
    "top_plane_m": 0.05,
    # A top whose gaussians cover less than this share of its cells is not filled: that is
    # inventing a surface the splat never had (seh3040: a "top" 1.38 m up, 8 opaque gaussians
    # on its plane, the rest of the shelf 10-30 cm under it), not closing gaps in one.
    "top_min_seen": 0.3,
    "top_cover": 0.6,        # a cell its gaussians cover this much of (0..1) needs no patch
    "top_grow_m": 0.12,      # the top's cells grown back by this (dropmodel's solid_m)
    # Something stands on a cell when top_clear_n cubes (drop.bin's strict set) are over it
    # from top_clear_m up to top_clear_hi_m, or top_clear_n opaque gaussians are over the
    # plane. Not the wide set: its noise has cubes 0.10-0.22 m over cells that are bare,
    # well-covered table, and with it 45% of the seh3040 bench was "occupied" and its worst
    # see-through gaps went unfilled (2026-12-07).
    "top_clear_m": 0.10,
    "top_clear_hi_m": 0.40,  # higher is a shelf or a lamp over the table, not on it
    "top_clear_n": 2,
    # which side was seen (sides())
    "sided": True,
    "side_flat_ratio": 0.5,  # thinnest / middle axis under this: flat enough to have a side
    "side_range_m": 6.0,     # a camera further off than this did not see it (depth_max + slack)
    "side_fov_deg": 50.0,    # ...nor one it is this far off the axis of
    "side_both_frac": 0.2,   # a flat one: this share of the views from its other face is "both"
    "side_focus": 0.5,       # a blob: the views agree when their mean direction is this long
}
RULES = ("near", "band", "opacity", "size", "needle")
OUT_NAME = "model.clean.splat"
INFO_NAME = "clean.json"     # the summary, beside it: the worker reads `sided` from here


class CleanError(RuntimeError):
    pass


def read_splat(path: Path) -> np.ndarray:
    size = path.stat().st_size
    if size % SPLAT_DTYPE.itemsize:
        raise CleanError(f"{path}: {size} bytes is not a whole number of gaussians")
    return np.fromfile(path, dtype=SPLAT_DTYPE)


def read_drop(job_dir: Path) -> tuple[np.ndarray, dict]:
    """drop.json + drop.bin -> (cube centres in the map frame, the summary)."""
    try:
        meta = json.loads((job_dir / "drop.json").read_text())
        # The wider set when the model has one: the view's own cubes are thinned above
        # the floor (dropmodel min_views_above) to look clean, and a gaussian on a
        # surface few keyframes saw is still on a surface.
        wide = job_dir / WIDE_NAME
        rec = np.fromfile(wide if wide.is_file() else job_dir / "drop.bin", dtype=BIN_DTYPE)
    except (OSError, ValueError) as e:
        raise CleanError(f"no drop model in {job_dir}: {e}") from e
    voxel = float(meta["voxel"])
    ijk = np.stack([rec["ix"], rec["iy"], rec["iz"]], axis=1).astype(np.float64)
    return (ijk + 0.5) * voxel, meta


def read_strict(job_dir: Path, meta: dict) -> np.ndarray | None:
    """drop.bin's cube centres when read_drop took the wide set instead, else None."""
    if not (job_dir / WIDE_NAME).is_file():
        return None
    try:
        rec = np.fromfile(job_dir / "drop.bin", dtype=BIN_DTYPE)
    except (OSError, ValueError):
        return None
    ijk = np.stack([rec["ix"], rec["iy"], rec["iz"]], axis=1).astype(np.float64)
    return (ijk + 0.5) * float(meta["voxel"])


class Outline:
    """The room seen from above: every XY cell with a cube over it, gaps of close_m
    closed and the inside filled. What is inside is floor, seen or not."""

    def __init__(self, centres: np.ndarray, cell: float, close_m: float):
        from scipy import ndimage
        self.cell = float(cell)
        ij = np.floor(centres[:, :2] / self.cell).astype(np.int64)
        n = max(1, int(round(close_m / self.cell)))
        self.lo = ij.min(axis=0) - n - 1         # room for the closing to grow into
        shape = ij.max(axis=0) - self.lo + n + 2
        mask = np.zeros(shape, bool)
        mask[tuple((ij - self.lo).T)] = True
        # Closed with a round brush (two distance transforms). A square or diamond one
        # leaves saw teeth outside every wall that is not along x or y, and seh6040's
        # room sits at 45 degrees in its map (2026-12-06).
        grown = ndimage.distance_transform_edt(~mask) <= n
        mask = ndimage.distance_transform_edt(grown) > n
        self.mask = ndimage.binary_fill_holes(mask)

    def index(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """-> (cell indices, which of them are inside the array at all)."""
        ij = np.floor(np.asarray(xy, np.float64) / self.cell).astype(np.int64) - self.lo
        ok = (ij >= 0).all(axis=1) & (ij < self.mask.shape).all(axis=1)
        return ij, ok

    def inside(self, xy: np.ndarray) -> np.ndarray:
        ij, ok = self.index(xy)
        out = np.zeros(len(ij), bool)
        out[ok] = self.mask[tuple(ij[ok].T)]
        return out


def keep_masks(splat: np.ndarray, centres: np.ndarray, floor_z: float, cfg: dict,
               outline: Outline | None = None) -> dict:
    """One boolean mask per rule (True = passes). A gaussian is kept when all are True."""
    from scipy.spatial import cKDTree

    c = {**DEFAULTS, **(cfg or {})}
    pos = splat["pos"].astype(np.float64)
    scale = np.sort(splat["scale"].astype(np.float64), axis=1)       # short, middle, long
    longest, middle = scale[:, 2], scale[:, 1]
    alpha = splat["rgba"][:, 3].astype(np.float64) / 255.0
    margin = float(c["margin_m"])
    if len(centres) and len(pos):
        d, _ = cKDTree(centres).query(pos, k=1, distance_upper_bound=float(c.get("near_m", margin)))
        near = np.isfinite(d)            # nothing within the bound comes back as inf
    else:
        near = np.zeros(len(pos), bool)
    if outline is not None and float(c["floor_keep_m"]) > 0:
        near |= (np.abs(pos[:, 2] - floor_z) <= float(c["floor_keep_m"])) & outline.inside(pos[:, :2])
    return {
        "near": near,
        "band": (pos[:, 2] >= floor_z - margin) & (pos[:, 2] <= floor_z + float(c["ceiling_m"])),
        "opacity": alpha >= float(c["min_opacity"]),
        "size": longest <= float(c["max_scale_m"]),
        "needle": ~((longest > float(c["needle_min_m"]))
                    & (longest > float(c["needle_ratio"]) * np.maximum(middle, 1e-9))),
    }


def floor_patches(kept: np.ndarray, outline: Outline, floor_z: float, cfg: dict) -> np.ndarray:
    """Flat gaussians for the outline's cells that no kept floor gaussian covers."""
    from scipy import ndimage
    from scipy.spatial import cKDTree

    c = {**DEFAULTS, **(cfg or {})}
    cell = outline.cell
    alpha = kept["rgba"][:, 3].astype(np.float64) / 255.0
    at_floor = np.abs(kept["pos"][:, 2] - floor_z) <= 2 * float(c["floor_keep_m"])
    floor = kept[at_floor & (alpha >= float(c["fill_alpha"]))]   # what a patch takes its height and colour from
    if not len(floor):
        return kept[:0]
    # How much of each cell the floor gaussians hide, all of them together: 1 - the light
    # that gets through every one whose footprint reaches the cell (its second-longest
    # axis: a floor gaussian is a disc, and one long streak should not count for its whole
    # length). It used to be yes or no, "some gaussian of fill_alpha reaches this cell",
    # and a floor of thin gaussians passed as covered while the dark behind it showed
    # through in blotches all over (seh5040, 2026-12-12).
    thin = kept[at_floor]
    a = np.clip(thin["rgba"][:, 3].astype(np.float64) / 255.0, 0.0, 0.999)
    reach = np.clip(np.sort(thin["scale"], axis=1)[:, 1] / cell, 0, 4).round().astype(int)
    ij, ok = outline.index(thin["pos"][:, :2])
    through = np.zeros(outline.mask.shape, np.float64)            # sum of log(1 - alpha)
    for r in range(int(reach.max()) + 1):
        sel = ok & (reach == r)
        if not sel.any():
            continue
        m = np.zeros_like(through)
        np.add.at(m, tuple(ij[sel].T), np.log1p(-a[sel]))
        if r:
            # ...falling off from its centre as the gaussian does (sigma = r cells).
            d = np.arange(-2 * r, 2 * r + 1, dtype=np.float64)
            m = ndimage.convolve(m, np.exp(-(d[:, None] ** 2 + d[None, :] ** 2) / (2.0 * r * r)), mode="constant")
        through += m
    covered = (1.0 - np.exp(through)) >= float(c["fill_cover"])
    holes = np.argwhere(outline.mask & ~covered)
    if not len(holes):
        return kept[:0]
    xy = (holes + outline.lo + 0.5) * cell
    k = min(8, len(floor))
    d, idx = cKDTree(floor["pos"][:, :2].astype(np.float64)).query(xy, k=k)
    d, idx = d.reshape(len(xy), k), idx.reshape(len(xy), k)
    near = d[:, 0] <= float(c["fill_reach_m"])
    xy, idx = xy[near], idx[near]
    out = np.zeros(len(xy), SPLAT_DTYPE)
    out["pos"][:, :2] = xy
    out["pos"][:, 2] = np.median(floor["pos"][:, 2][idx], axis=1)      # the floor as trained, not as binned
    out["scale"] = (0.6 * cell, 0.6 * cell, 0.1 * cell)
    out["rgba"][:, :3] = np.median(floor["rgba"][:, :3][idx], axis=1).round().astype(np.uint8)
    out["rgba"][:, 3] = 230
    out["rot"] = (255, 128, 128, 128)                                # w = 1: thin axis is z
    return out


def _cell_cover(g: np.ndarray, cell: float) -> np.ndarray:
    """How much of a cell each gaussian covers, 0..1: its opacity times its footprint (the
    ellipse at two standard deviations of its two longer axes) over the cell's area."""
    sc = np.sort(g["scale"].astype(np.float64), axis=1)
    area = 4.0 * math.pi * sc[:, 1] * sc[:, 2]
    return np.clip(g["rgba"][:, 3] / 255.0 * area / (cell * cell), 0.0, 1.0)


def top_patches(kept: np.ndarray, centres: np.ndarray, surfaces: list, voxel: float,
                cfg: dict, cubes: np.ndarray | None = None) -> tuple[np.ndarray, int]:
    """Flat gaussians for the cells of each big flat top that its gaussians leave open.

    surfaces: drop.json's, cells in the drop model's voxel grid. Their cells are the top
    with solid_m shaved off every edge (dropmodel: a strip holds no package), so they are
    grown back first, onto columns that have a cube at the top's height (in centres, the
    wide set), but only to close gaps between its gaussians, not to push past them.

    A cell is open when the gaussians on the plane (top_plane_m) cover less than top_cover
    of it, as 1 - prod(1 - cover) over the ones centred in it: one opaque 5 mm speck is not
    a covered 4 cm cell. A cell with something standing on it (top_clear_*: cubes, the
    strict set, or opaque gaussians over the plane), or next to one, is left alone: a
    patch there would cut a box off at the table. Nor is a top the splat barely has
    (top_min_seen). Returns (patches, how many tops got any)."""
    from scipy import ndimage
    from scipy.spatial import cKDTree

    c = {**DEFAULTS, **(cfg or {})}
    out, n_tops = [], 0
    if not len(kept) or not len(centres):
        return kept[:0], 0
    cubes = centres if cubes is None or not len(cubes) else cubes
    pos = kept["pos"].astype(np.float64)
    gij = np.floor(pos[:, :2] / voxel).astype(np.int64)
    cij = np.floor(centres[:, :2] / voxel).astype(np.int64)
    sij = np.floor(cubes[:, :2] / voxel).astype(np.int64)
    cover = _cell_cover(kept, voxel)
    opaque = kept["rgba"][:, 3] >= 128
    plane, hi = float(c["top_plane_m"]), float(c["top_clear_hi_m"])
    n_clear = max(1, int(c["top_clear_n"]))
    grow = max(1, int(round(float(c["top_grow_m"]) / voxel)))
    for s in surfaces or []:
        if float(s.get("area_m2", 0.0)) < float(c["top_min_area_m2"]) or not s.get("cells"):
            continue
        z = float(s["z"])
        cells = np.asarray(s["cells"], np.int64).reshape(-1, 2)
        lo = cells.min(axis=0) - grow - 1
        shape = tuple(cells.max(axis=0) - lo + grow + 2)

        def count(ij, sel):
            ij = ij - lo
            ok = sel & (ij >= 0).all(axis=1) & (ij < shape).all(axis=1)
            m = np.zeros(shape, np.int32)
            np.add.at(m, tuple(ij[ok].T), 1)
            return m

        gz, dz = pos[:, 2] - z, cubes[:, 2] - z
        level = count(cij, np.abs(centres[:, 2] - z) <= plane + voxel / 2) > 0
        above = (count(sij, (dz > float(c["top_clear_m"])) & (dz <= hi)) >= n_clear) \
            | (count(gij, opaque & (gz > plane) & (gz <= hi)) >= n_clear)
        core = count(cells, np.ones(len(cells), bool)) > 0
        rim = ndimage.binary_dilation(core, iterations=grow) & level & ~core
        rel = gij - lo
        inb = (np.abs(gz) <= plane) & (rel >= 0).all(axis=1) & (rel < shape).all(axis=1)
        inb[inb] = (core | rim)[tuple(rel[inb].T)]
        if inb.sum() < 8:
            continue                                                 # nothing to take a colour from
        miss = np.ones(shape)
        np.multiply.at(miss, tuple(rel[inb].T), 1.0 - cover[inb])
        covered = 1.0 - miss >= float(c["top_cover"])
        if (covered & core).sum() < float(c["top_min_seen"]) * core.sum():
            continue
        # The rim only where it is a gap BETWEEN trained gaussians (inside their closing),
        # never past the last of them: its cubes are also the table's front face and the
        # depth's own spill off the edge, and filled out to those the bench grew a dark
        # fringe hanging in the air in front of it (seh3040, 2026-12-07).
        pad = grow + 1
        closed = ndimage.binary_closing(np.pad(covered, pad), iterations=grow)[pad:-pad, pad:-pad]
        # next to something standing on the top is not open either (its base is a cube short)
        holes = np.argwhere((core | (rim & closed)) & ~covered
                            & ~ndimage.binary_dilation(above, iterations=1))
        if not len(holes):
            continue
        # Colour and height from the top's own gaussians, the opaque ones when there are, and
        # only those over its measured cells: the grown rim also takes in whatever dark
        # thing beside the table reaches its height (chair backs, the table's own edge), and
        # a rim coloured from that was a row of black squares round the bench (2026-12-07).
        src = inb.copy()
        src[inb] = core[tuple(rel[inb].T)]
        src = np.nonzero(src)[0] if src.sum() >= 8 else np.nonzero(inb)[0]
        if opaque[src].sum() >= 8:
            src = src[opaque[src]]
        xy = (holes + lo + 0.5) * voxel
        k = min(16, len(src))
        _, idx = cKDTree(pos[src, :2]).query(xy, k=k)
        idx = src[idx.reshape(len(xy), k)]
        p = np.zeros(len(xy), SPLAT_DTYPE)
        p["pos"][:, :2] = xy
        p["pos"][:, 2] = np.median(pos[:, 2][idx], axis=1)        # the top as trained, not as binned
        p["scale"] = (0.6 * voxel, 0.6 * voxel, 0.1 * voxel)
        p["rgba"][:, :3] = np.median(kept["rgba"][:, :3][idx], axis=1).round().astype(np.uint8)
        p["rgba"][:, 3] = 230
        p["rot"] = (255, 128, 128, 128)                             # w = 1: thin axis is z
        out.append(p)
        n_tops += 1
    return (np.concatenate(out) if out else kept[:0]), n_tops


def _quat(splat: np.ndarray) -> np.ndarray:
    q = (splat["rot"].astype(np.float64) - 128.0) / 128.0
    return q / np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-9)


def _axes(q: np.ndarray) -> np.ndarray:
    """wxyz quaternions -> rotation matrices; column j is the gaussian's axis j in the map."""
    w, x, y, z = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], 1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], 1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)], 1)


def _scale_low(splat: np.ndarray) -> np.ndarray:
    """A (N, 3) uint8 VIEW of the lowest byte of each scale float (little-endian)."""
    return splat["scale"].view(np.uint8).reshape(len(splat), 3, 4)[:, :, 0]


def side_vectors(splat: np.ndarray) -> np.ndarray:
    """What the viewer reads back out of a sided splat: (N, 3), the direction each gaussian
    was seen from, length 1 for a flat one and 0.5 for a blob; zeros where it has no side."""
    b = _scale_low(splat).astype(np.float64)
    return np.where((b == 0).all(axis=1)[:, None], 0.0, (b - 128.0) / 127.0)


def sides(splat: np.ndarray, c2w: np.ndarray, cfg: dict | None = None) -> tuple[np.ndarray, int]:
    """Write into each gaussian the direction the cameras saw it from.

    The robot looks at a wall, a cabinet or a chair back from where it drove, and the
    trainer only ever had to make the gaussians look right from there. Seen from behind
    they are whatever was left over: smears and haze, which is all an orbit round the
    outside of the room showed (2026-12-07). Nothing was measured from there, so the
    honest picture is nothing: the viewer drops a gaussian it is behind, and the room
    opens up like a doll's house.

    The direction is the mean of the unit vectors to the cameras that had it in view,
    nearer ones counting for more. A gaussian has a side when those agree (their mean is
    at least side_focus long; seen from all round, it is near zero). A FLAT one is given
    its own normal instead, turned to that side: a wall seen only at a slant is still
    visible from the whole room, not just from the slant. A blob has no normal, so it
    keeps the mean, marked (half length) for the viewer to be more forgiving with.

    Where: there is no byte to spare in the 32, so in the lowest byte of each scale
    float, one component each, as round(127 v) + 128; all three zero is "no side". That
    costs a scale 8 of its 24 bits of mantissa, an error of one part in 65,000. Only a
    file the worker lists as sided is read this way (clean.json): in any other those
    bytes are just the scale. Returns (splat, how many have a side).
    """
    c = {**DEFAULTS, **(cfg or {})}
    out = splat.copy()
    n_all = len(out)
    k = np.argmin(out["scale"], axis=1)
    s = np.sort(out["scale"].astype(np.float64), axis=1)
    normal = _axes(_quat(out))[np.arange(n_all), :, k]
    flat = s[:, 0] <= float(c["side_flat_ratio"]) * s[:, 1]
    cam, fwd = c2w[:, :3, 3], c2w[:, :3, 2]                 # OpenCV: z looks forward
    cos_fov = math.cos(math.radians(float(c["side_fov_deg"])))
    mean, total = np.zeros((n_all, 3)), np.zeros(n_all)
    front, back = np.zeros(n_all), np.zeros(n_all)
    pos = out["pos"].astype(np.float64)
    for a in range(0, n_all, 20000):                        # N x K at once is gigabytes
        v = cam[None] - pos[a:a + 20000, None]              # gaussian -> camera
        d = np.linalg.norm(v, axis=2)
        v /= np.maximum(d, 1e-6)[..., None]
        saw = (d < float(c["side_range_m"])) & (-(v * fwd[None]).sum(2) > cos_fov)
        w = saw / np.maximum(d, 0.3) ** 2                   # a close look counts for more
        mean[a:a + 20000] = (w[..., None] * v).sum(1)
        total[a:a + 20000] = w.sum(1)
        f = (v * normal[a:a + 20000, None]).sum(2)
        front[a:a + 20000] = (w * (f > 0)).sum(1)
        back[a:a + 20000] = (w * (f < 0)).sum(1)
    length = np.linalg.norm(mean, axis=1)
    seen = total > 0
    # flat: by its own normal, unless a real share of the views were from the other face
    one_flat = flat & seen & (np.minimum(front, back) <= float(c["side_both_frac"]) * (front + back))
    vec = np.where((back > front)[:, None], -normal, normal)
    # blob: by where it was seen from, when the views agree
    one_blob = ~flat & seen & (length >= float(c["side_focus"]) * np.maximum(total, 1e-12))
    vec = np.where(one_blob[:, None], 0.5 * mean / np.maximum(length, 1e-12)[:, None], vec)
    one = one_flat | one_blob
    low = _scale_low(out)
    low[:] = np.where(one[:, None], np.clip(np.rint(127.0 * vec) + 128, 1, 255), 0).astype(np.uint8)
    # (0, 0, 0) is "no side": a side whose bytes all came out 0 cannot happen (clip at 1).
    return out, int(one.sum())


def read_cameras(job_dir: Path, fill: bool = True) -> np.ndarray | None:
    """The keyframes' c2w, (K, 4, 4): as training corrected them, else the dataset's when
    the job kept it; None when the job has neither (then nothing is given a side). With
    `fill`, the views splat/fill.py trained on as well: what a painted view showed was
    seen from there, and hiding it from that side would undo the fill."""
    cams = None
    for f, pick in ((job_dir / "keyframe_poses.json", lambda d: d),
                    (job_dir / "dataset" / "transforms.json",
                     lambda d: [x["transform_matrix"] for x in d["frames"]])):
        try:
            m = np.asarray(pick(json.loads(f.read_text())), dtype=np.float64)
        except (OSError, ValueError, KeyError, TypeError):
            continue
        if m.ndim == 3 and m.shape[1:] == (4, 4) and len(m):
            cams = m
            break
    if cams is None or not fill:
        return cams
    extra = fill_cameras(job_dir)
    return cams if extra is None else np.concatenate([cams, extra])


def fill_cameras(job_dir: Path) -> np.ndarray | None:
    """The painted views a filled job was trained on (splat/fill.py), None when it was not."""
    try:
        m = np.asarray(json.loads((job_dir / "fill" / "views.json").read_text())["c2w"], dtype=np.float64)
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return m if m.ndim == 3 and m.shape[1:] == (4, 4) and len(m) else None


def clean(splat: np.ndarray, centres: np.ndarray, floor_z: float, cfg: dict | None = None,
          surfaces: list | None = None, voxel: float | None = None,
          cubes: np.ndarray | None = None):
    """-> (kept gaussians in their original order, then any floor patches, then any top
    patches; summary). surfaces, voxel: the drop model's flat tops and its cube size;
    cubes: its strict cube set when centres is the wide one (top_patches)."""
    c = {**DEFAULTS, **(cfg or {})}
    outline = Outline(centres, float(c["fill_cell_m"]), float(c["outline_close_m"])) \
        if len(centres) else None
    masks = keep_masks(splat, centres, floor_z, c, outline)
    keep = np.ones(len(splat), bool)
    for m in masks.values():
        keep &= m
    # Black spots in the floor: opaque gaussians at the floor's height far darker than the
    # floor is. The trainer leaves them where it had nothing better (seh5040, 2026-12-12:
    # 2,979 of them, luminance 0, and the dark blotches all over the floor were these plus
    # the patches that took their colour from them). They go, and the floor fill below
    # paints what they leave. Only with the fill: without it they would leave holes.
    n_dark = 0
    if outline is not None and c["floor_fill"] and float(c["floor_dark_frac"]) > 0 and keep.any():
        lum = splat["rgba"][:, :3].astype(np.float64).mean(axis=1)
        at_floor = keep & (np.abs(splat["pos"][:, 2] - floor_z) <= 2 * float(c["floor_keep_m"])) \
            & (splat["rgba"][:, 3] >= 255 * float(c["fill_alpha"]))
        if at_floor.any():
            dark = at_floor & (lum < float(c["floor_dark_frac"]) * np.median(lum[at_floor]))
            n_dark = int(dark.sum())
            keep &= ~dark
    out = splat[keep]
    summary = {
        "gaussians": int(len(splat)),
        "kept": int(keep.sum()),
        # failed by each rule; a gaussian can fail several, so these don't add up
        "removed": {k: int((~masks[k]).sum()) for k in RULES},
        "floor_patches": 0,
        "top_patches": 0,
        "tops_filled": 0,
    }
    if n_dark:
        summary["floor_dark"] = n_dark
    if outline is not None and c["floor_fill"] and len(out):
        patches = floor_patches(out, outline, floor_z, c)
        summary["floor_patches"] = int(len(patches))
        out = np.concatenate([out, patches])
    if surfaces and voxel and c["top_fill"] and len(out):
        # from the trained gaussians only: a floor patch is never on a top
        patches, n = top_patches(out[:summary["kept"]], centres, surfaces, float(voxel), c, cubes)
        summary["top_patches"], summary["tops_filled"] = int(len(patches)), n
        out = np.concatenate([out, patches])
    return out, summary


def build(job_dir: Path, cfg: dict | None = None, log=print) -> dict:
    """JOB_DIR/model.splat + drop model -> JOB_DIR/model.clean.splat. Returns the summary."""
    job_dir = Path(job_dir)
    src = job_dir / "model.splat"
    if not src.is_file():
        raise CleanError(f"no model.splat in {job_dir}")
    splat = read_splat(src)
    centres, meta = read_drop(job_dir)
    if not len(centres):
        # An empty drop model would "clean" the splat down to nothing.
        raise CleanError("the drop model has no cubes")
    c = {**DEFAULTS, **(cfg or {})}
    filled = fill_cameras(job_dir) is not None
    if filled:
        c["near_m"] = max(float(c["margin_m"]), float(c["fill_margin_m"]))   # `near` only, not `band`
    out, summary = clean(splat, centres, float(meta["floor_z"]), c,
                         surfaces=meta.get("surfaces"), voxel=meta.get("voxel"),
                         cubes=read_strict(job_dir, meta))
    if not len(out):
        raise CleanError("no gaussian is near the drop model (is it the same map and frame?)")
    if filled:
        summary["filled"] = True
    cams = read_cameras(job_dir) if c["sided"] else None
    summary["sided"] = 0
    if cams is not None:
        out, summary["sided"] = sides(out, cams, c)
        log(f"  clean: {summary['sided']} of {len(out)} gaussians seen from one side only")
    # The summary first: a viewer told "sided" must never get a file that is not.
    (job_dir / INFO_NAME).write_text(json.dumps(summary))
    write_splat(job_dir / OUT_NAME, out)
    # A job with class cubes (splat/hide.py): the labels are per gaussian in file order,
    # so they are written again with the file, here, whoever ran the clean.
    import hide
    hide.write_labels(job_dir, log=log)
    r = summary["removed"]
    log(f"  clean: kept {summary['kept']} of {summary['gaussians']} gaussians "
        f"({100.0 * summary['kept'] / max(1, summary['gaussians']):.0f}%); failed "
        + ", ".join(f"{k} {r[k]}" for k in RULES)
        + (f"; {summary['floor_patches']} floor patches added" if summary["floor_patches"] else "")
        + (f"; {summary['top_patches']} top patches added on {summary['tops_filled']} flat tops"
           if summary["top_patches"] else ""))
    return summary


def load_yaml(path: Path = CONFIG) -> dict:
    import yaml
    with open(path) as f:
        return yaml.safe_load(f) or {}


def latest_job_dir(root: Path, map_name: str) -> Path:
    """The map's newest job dir holding a splat AND a drop model. Job ids are
    <map>-<utc stamp>, so the newest sorts last."""
    dirs = [d for d in sorted((root / map_name).glob("*"))
            if (d / "model.splat").is_file() and (d / "drop.json").is_file()]
    if not dirs:
        raise CleanError(f"no job under {root / map_name} has both model.splat and drop.json "
                         "(a splat trained before the drop model existed needs a rebuild)")
    return dirs[-1]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("job_dir", type=Path, nargs="?")
    ap.add_argument("--map", help="clean this map's newest job instead of naming a JOB_DIR")
    ap.add_argument("--config", type=Path, default=CONFIG)
    for k, v in DEFAULTS.items():
        if not isinstance(v, bool):
            ap.add_argument("--" + k.replace("_", "-"), type=type(v), default=None)
    args = ap.parse_args(argv)
    if (args.job_dir is None) == (args.map is None):
        ap.error("give a JOB_DIR or --map NAME")
    full = load_yaml(args.config) if args.config.is_file() else {}
    cfg = dict(full.get("clean") or {})
    for k in DEFAULTS:
        if getattr(args, k, None) is not None:
            cfg[k] = getattr(args, k)
    try:
        job_dir = args.job_dir
        if args.map:
            # the worker's own rule for where splats live (worker.splat_root)
            root = os.environ.get("SORTBOTS_SPLAT_DIR") or (full.get("worker") or {}).get(
                "dir", "~/.cache/sortbots/splats")
            job_dir = latest_job_dir(Path(os.path.expanduser(root)), args.map)
            print(f"clean: {job_dir}")
        build(job_dir, cfg)
    except CleanError as e:
        print(f"clean: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
