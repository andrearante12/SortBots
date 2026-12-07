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

numpy + scipy, no torch, no GPU; ~1.5 M gaussians against ~0.5 M cubes is seconds.
"""
from __future__ import annotations

import argparse
import json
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
    "ceiling_m": 2.4,        # over the floor, as the drop model's own crop
    "min_opacity": 0.05,
    "max_scale_m": 0.5,      # longest axis (one standard deviation, as stored)
    "needle_ratio": 10.0,    # longest / middle axis...
    "needle_min_m": 0.10,    # ...and only when the longest is over this
    # the floor
    "floor_keep_m": 0.06,    # this close to the floor's height counts as on it
    "outline_close_m": 0.6,  # the room's outline: the cubes' footprint, gaps this wide closed
    "floor_fill": True,
    "fill_cell_m": 0.04,     # one patch per cell of this size
    "fill_alpha": 0.30,      # a floor gaussian this opaque covers its cell
    "fill_reach_m": 1.5,     # no patch further than this from floor that was seen
}
RULES = ("near", "band", "opacity", "size", "needle")
OUT_NAME = "model.clean.splat"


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
        d, _ = cKDTree(centres).query(pos, k=1, distance_upper_bound=margin)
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
    on = (np.abs(kept["pos"][:, 2] - floor_z) <= 2 * float(c["floor_keep_m"])) \
        & (alpha >= float(c["fill_alpha"]))
    floor = kept[on]
    if not len(floor):
        return kept[:0]
    # A gaussian covers the cells its footprint reaches (its second-longest axis: a floor
    # gaussian is a disc, and one long streak should not count for its whole length).
    reach = np.clip(np.sort(floor["scale"], axis=1)[:, 1] / cell, 0, 4).round().astype(int)
    ij, ok = outline.index(floor["pos"][:, :2])
    covered = np.zeros(outline.mask.shape, bool)
    disc = ndimage.generate_binary_structure(2, 1)
    for r in range(int(reach.max()) + 1):
        sel = ok & (reach == r)
        if not sel.any():
            continue
        m = np.zeros_like(covered)
        m[tuple(ij[sel].T)] = True
        covered |= ndimage.binary_dilation(m, disc, iterations=r) if r else m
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


def clean(splat: np.ndarray, centres: np.ndarray, floor_z: float, cfg: dict | None = None):
    """-> (kept gaussians in their original order, then any floor patches; summary)."""
    c = {**DEFAULTS, **(cfg or {})}
    outline = Outline(centres, float(c["fill_cell_m"]), float(c["outline_close_m"])) \
        if len(centres) else None
    masks = keep_masks(splat, centres, floor_z, c, outline)
    keep = np.ones(len(splat), bool)
    for m in masks.values():
        keep &= m
    out = splat[keep]
    summary = {
        "gaussians": int(len(splat)),
        "kept": int(keep.sum()),
        # failed by each rule; a gaussian can fail several, so these don't add up
        "removed": {k: int((~masks[k]).sum()) for k in RULES},
        "floor_patches": 0,
    }
    if outline is not None and c["floor_fill"] and len(out):
        patches = floor_patches(out, outline, floor_z, c)
        summary["floor_patches"] = int(len(patches))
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
    out, summary = clean(splat, centres, float(meta["floor_z"]), cfg)
    if not len(out):
        raise CleanError("no gaussian is near the drop model (is it the same map and frame?)")
    write_splat(job_dir / OUT_NAME, out)
    r = summary["removed"]
    log(f"  clean: kept {summary['kept']} of {summary['gaussians']} gaussians "
        f"({100.0 * summary['kept'] / max(1, summary['gaussians']):.0f}%); failed "
        + ", ".join(f"{k} {r[k]}" for k in RULES)
        + (f"; {summary['floor_patches']} floor patches added" if summary["floor_patches"] else ""))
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
