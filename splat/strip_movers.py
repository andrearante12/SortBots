#!/usr/bin/env python3
"""A copy of a saved map with the visual features on chairs, people and carts removed.

RTAB-Map localizes by matching the camera's features against those stored with each
keyframe. In a room of chairs most of the near, well-textured features ARE chairs, and
once they have been pushed around the stored ones vote for places that no longer look
like that: seh6040_4, a week after it was mapped, rejected 185 of 185 candidates with
0 inliers and never placed the robot (2026-12-12). The desks and walls are still where
they were. With the chairs' features out of the map, they are all that is matched.

    python3 splat/strip_movers.py maps/NAME/map.db OUT.db [--work DIR] [--grow-px 8]

The masks are splat/movers.py's (the robot's detector + SAM, then the 3D vote), built
on the workstation from the keyframes in the DB. Only Feature rows are deleted: images,
depth, poses, links and the dictionary are as saved, so the copy is the same map to
everything else. A word left with no feature simply never matches.

Not touched: the occupancy grid. A chair that was mapped is still an obstacle where it
stood, in Nav2's static layer and in maps/NAME/grid.pgm. And the camera still sees
today's chairs: their features find no partner in the map, which costs matches, not
correctness.

Never run on a map in place (CLAUDE.md, "A saved map is loaded by COPY"): OUT.db is a
new file, and the tool refuses to write over its input.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sqlite3
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import movers  # noqa: E402


class StripError(RuntimeError):
    pass


def strip(db: Path, ds_dir: Path, grow_px: int = 8, log=print) -> dict:
    """Delete from `db` (in place: the caller's copy) every feature that lies on a masked
    pixel of its keyframe. ds_dir: the keyframe set with movers' masks. -> counts."""
    frames = json.loads((Path(ds_dir) / "transforms.json").read_text()).get("frames", [])
    con = sqlite3.connect(str(db))
    try:
        total = con.execute("SELECT COUNT(*) FROM Feature").fetchone()[0]
        gone = nodes = 0
        for f in frames:
            m = movers.load(ds_dir, f)
            if m is None:
                continue
            # A descriptor reads a patch around its corner: one just off a chair's edge is
            # still half chair.
            m = movers.grow(m, grow_px)
            h, w = m.shape
            rows = con.execute("SELECT rowid, pos_x, pos_y FROM Feature WHERE node_id=?", (int(f["id"]),)).fetchall()
            if not rows:
                continue
            xy = np.array([(r[1], r[2]) for r in rows])
            # Features are in the pixels of the image as stored, which is what the mask is of.
            u = np.clip(np.round(xy[:, 0]).astype(int), 0, w - 1)
            v = np.clip(np.round(xy[:, 1]).astype(int), 0, h - 1)
            hit = [(rows[i][0],) for i in np.nonzero(m[v, u])[0]]
            if hit:
                con.executemany("DELETE FROM Feature WHERE rowid=?", hit)
                gone += len(hit)
                nodes += 1
        con.commit()
        left = con.execute("SELECT COUNT(*) FROM Feature").fetchone()[0]
        fewest = con.execute("SELECT MIN(n) FROM (SELECT COUNT(*) AS n FROM Feature GROUP BY node_id)").fetchone()[0]
    finally:
        con.close()
    if left != total - gone:
        raise StripError(f"{total} features, {gone} deleted, but {left} left")
    out = {"features": total, "removed": gone, "left": left, "keyframes_touched": nodes,
           "fewest_left_in_a_keyframe": fewest}
    log(f"strip: {gone} of {total} features removed in {nodes} keyframes; "
        f"the thinnest keyframe keeps {fewest}")
    return out


def build_masks(db: Path, work: Path, cfg: dict | None = None, log=print) -> Path:
    """The DB's keyframes as a keyframe set under `work`, with movers' masks. No GPU."""
    import dataset
    import extract
    export_dir, ds_dir = work / "export", work / "dataset"
    with open(work / "export.log", "w") as lf:
        extract.run_export(db, export_dir, "robot_0", lf, backend="python")
    dataset.build_dataset([{"export_dir": export_dir, "prefix": "robot_0", "robot_id": "robot_0",
                            "anchor": np.eye(4)}], ds_dir, meta={"map": db.parent.name})
    info = movers.build(ds_dir, cfg, log=log)
    log(f"masks: {info['masked']}/{info['frames']} keyframes, "
        + ", ".join(f"{k} {v}" for k, v in info["classes"].items()))
    return ds_dir


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("db", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--work", type=Path, help="scratch dir, kept (default: a temp dir, removed)")
    ap.add_argument("--dataset", type=Path, help="a keyframe set that already has masks/")
    ap.add_argument("--grow-px", type=int, default=8)
    a = ap.parse_args(argv)
    if a.out.resolve() == a.db.resolve():
        print("ERROR: OUT is the input map; a saved map is never edited in place", file=sys.stderr)
        return 2
    tmp = None
    try:
        if a.dataset:
            ds_dir = a.dataset
        else:
            work = a.work or Path(tmp := tempfile.mkdtemp(prefix="strip_movers_"))
            work.mkdir(parents=True, exist_ok=True)
            ds_dir = build_masks(a.db, work)
        a.out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(a.db, a.out)
        print(json.dumps(strip(a.out, ds_dir, a.grow_px)))
    except (StripError, movers.MoversError, RuntimeError, OSError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
