"""splat/clean.py: a trained splat filtered against the drop model's cubes.

No GPU, no map: a few hand-placed gaussians (splat/convert.py's 32-byte records) around a
small synthetic drop model, one per rule. Needs numpy and scipy, as the worker does.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import clean as C  # noqa: E402
from convert import SPLAT_DTYPE  # noqa: E402
from dropmodel import BIN_DTYPE  # noqa: E402

VOXEL = 0.04
FLOOR_Z = 0.0


def write_drop(job_dir: Path, ijk, floor_z=FLOOR_Z):
    rec = np.zeros(len(ijk), BIN_DTYPE)
    if len(ijk):
        rec["ix"], rec["iy"], rec["iz"] = np.asarray(ijk).T
    rec.tofile(job_dir / "drop.bin")
    (job_dir / "drop.json").write_text(json.dumps(
        {"schema": 1, "voxel": VOXEL, "count": len(ijk), "floor_z": floor_z}))


def floor_cubes(n=25):
    """An n x n sheet of floor cubes, top face at z = 0."""
    i = np.arange(n)
    ix, iy = np.meshgrid(i, i)
    return np.stack([ix.ravel(), iy.ravel(), np.full(n * n, -1)], axis=1)


def gaussian(pos, scale=(0.03, 0.03, 0.005), alpha=200):
    g = np.zeros(1, SPLAT_DTYPE)
    g["pos"], g["scale"] = pos, scale
    g["rgba"] = (120, 120, 120, alpha)
    g["rot"] = (255, 128, 128, 128)
    return g


ON_FLOOR = (0.5, 0.5, 0.0)


NO_FILL = {"floor_fill": False}      # the rules on their own; the floor fill has its tests below


def run(gs, cfg=None):
    splat = np.concatenate(gs)
    centres = (floor_cubes() + 0.5) * VOXEL
    out, s = C.clean(splat, centres, FLOOR_Z, {**NO_FILL, **(cfg or {})})
    s.pop("floor_patches")
    return out, s


def test_a_gaussian_on_a_surface_is_kept():
    out, s = run([gaussian(ON_FLOOR)])
    assert len(out) == 1 and s["kept"] == 1 and not any(s["removed"].values())


def test_a_floater_in_free_space_is_removed():
    out, s = run([gaussian(ON_FLOOR), gaussian((0.5, 0.5, 0.6))])
    assert len(out) == 1 and s["removed"]["near"] == 1
    np.testing.assert_allclose(out["pos"][0], ON_FLOOR)


def test_margin_reaches_a_few_cubes_off_the_surface():
    # 10 cm over the floor cubes' centres' plane: inside the 12 cm margin, outside a 4 cm one
    g = gaussian((0.5, 0.5, 0.08))
    assert run([g])[1]["kept"] == 1
    assert run([g], {"margin_m": 0.04})[1]["kept"] == 0


def test_above_the_ceiling_and_under_the_floor_are_removed():
    # each next to a cube of its own, so only the band rule can remove it
    splat = np.concatenate([gaussian((0.5, 0.5, 3.0)), gaussian((0.5, 0.5, -1.0)),
                            gaussian(ON_FLOOR)])
    cubes = np.concatenate([floor_cubes(), [[12, 12, 75], [12, 12, -25]]])
    out, s = C.clean(splat, (cubes + 0.5) * VOXEL, FLOOR_Z, NO_FILL)
    assert s["removed"]["near"] == 0 and s["removed"]["band"] == 2 and len(out) == 1


def test_haze_is_removed_by_opacity():
    out, s = run([gaussian(ON_FLOOR, alpha=5), gaussian(ON_FLOOR, alpha=13)])
    assert s["removed"]["opacity"] == 1 and len(out) == 1 and out["rgba"][0, 3] == 13


def test_a_blob_is_removed_by_size():
    out, s = run([gaussian(ON_FLOOR, scale=(0.8, 0.8, 0.8))])
    assert s["removed"]["size"] == 1 and s["removed"]["needle"] == 0 and not len(out)


def test_a_needle_is_removed_and_a_flat_disc_is_not():
    needle = gaussian(ON_FLOOR, scale=(0.3, 0.01, 0.01))
    disc = gaussian(ON_FLOOR, scale=(0.3, 0.3, 0.0003))        # a wall patch: 1000x wider than thick
    short = gaussian(ON_FLOOR, scale=(0.05, 0.002, 0.002))     # thin but small: an edge, not a streak
    out, s = run([needle, disc, short])
    assert s["removed"]["needle"] == 1 and len(out) == 2
    np.testing.assert_allclose(sorted(out["scale"].max(axis=1)), [0.05, 0.3], rtol=1e-5)


def test_order_is_kept():
    gs = [gaussian((0.1 * k, 0.5, 0.0 if k % 2 else 0.9)) for k in range(1, 9)]
    out, _ = run(gs)
    np.testing.assert_allclose(out["pos"][:, 0], [0.1, 0.3, 0.5, 0.7], rtol=1e-5)


def test_build_writes_beside_the_raw_splat(tmp_path):
    write_drop(tmp_path, floor_cubes())
    raw = np.concatenate([gaussian(ON_FLOOR), gaussian((0.5, 0.5, 0.6))])
    raw.tofile(tmp_path / "model.splat")
    lines = []
    s = C.build(tmp_path, NO_FILL, log=lines.append)
    assert s == {"gaussians": 2, "kept": 1, "floor_patches": 0, "sided": 0,
                 "top_patches": 0, "tops_filled": 0,
                 "removed": {"near": 1, "band": 0, "opacity": 0, "size": 0, "needle": 0}}
    assert (tmp_path / "model.clean.splat").stat().st_size == 32
    assert (tmp_path / "model.splat").read_bytes() == raw.tobytes()      # untouched
    assert "kept 1 of 2" in lines[0]


def test_build_refuses_rather_than_write_an_empty_splat(tmp_path):
    gaussian(ON_FLOOR).tofile(tmp_path / "model.splat")
    with pytest.raises(C.CleanError, match="no drop model"):
        C.build(tmp_path, {}, log=lambda m: None)
    write_drop(tmp_path, np.zeros((0, 3), int))
    with pytest.raises(C.CleanError, match="no cubes"):
        C.build(tmp_path, {}, log=lambda m: None)
    write_drop(tmp_path, floor_cubes() + [1000, 0, 0])       # another map's model
    with pytest.raises(C.CleanError, match="no gaussian is near"):
        C.build(tmp_path, {}, log=lambda m: None)
    assert not (tmp_path / "model.clean.splat").exists()


def test_cli(tmp_path, capsys):
    write_drop(tmp_path, floor_cubes())
    np.concatenate([gaussian(ON_FLOOR), gaussian((0.5, 0.5, 0.08))]).tofile(tmp_path / "model.splat")
    assert C.main([str(tmp_path), "--margin-m", "0.04"]) == 0
    out = capsys.readouterr().out
    assert "kept 1 of 2" in out and "floor patches added" in out
    assert C.main([str(tmp_path / "nope")]) == 1


def test_cli_map_picks_the_newest_job_with_a_drop_model(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("SORTBOTS_SPLAT_DIR", str(tmp_path))
    old, new, bare = (tmp_path / "wh" / n for n in ("wh-20261201T000000Z", "wh-20261203T000000Z",
                                                    "wh-20261205T000000Z"))
    for d in (old, new, bare):
        d.mkdir(parents=True)
        gaussian(ON_FLOOR).tofile(d / "model.splat")
    write_drop(old, floor_cubes())
    write_drop(new, floor_cubes())           # `bare` is newest but has no drop model
    assert C.main(["--map", "wh"]) == 0
    assert (new / "model.clean.splat").is_file() and not (old / "model.clean.splat").exists()
    assert C.main(["--map", "nope"]) == 1
    assert "has both" in capsys.readouterr().err


def room_cubes(n=50):
    """Four walls, 2 m square and 5 cubes high, and floor cubes under the left half only:
    the right half is floor the depth camera never returned."""
    i = np.arange(n)
    wall = [(a, b, k) for a in i for b in (0, n - 1) for k in range(5)]
    wall += [(b, a, k) for a in i for b in (0, n - 1) for k in range(5)]
    ix, iy = np.meshgrid(np.arange(n // 2), i)
    floor = np.stack([ix.ravel(), iy.ravel(), np.full(ix.size, -1)], axis=1)
    return np.concatenate([np.array(wall), floor])


def test_floor_without_depth_is_kept_inside_the_room_only():
    centres = (room_cubes() + 0.5) * VOXEL
    inside = gaussian((1.5, 1.0, 0.02))          # on the floor, 0.5 m from any cube
    over = gaussian((1.5, 1.0, 0.30))            # same place, in the air
    outside = gaussian((3.5, 1.0, 0.02))         # floor height, past the wall
    out, s = C.clean(np.concatenate([inside, over, outside]), centres, FLOOR_Z, NO_FILL)
    assert len(out) == 1 and s["removed"]["near"] == 2
    np.testing.assert_allclose(out["pos"][0], (1.5, 1.0, 0.02), rtol=1e-5)
    assert C.clean(inside, centres, FLOOR_Z, {**NO_FILL, "floor_keep_m": 0})[1]["kept"] == 0


def test_unseen_floor_is_patched_from_the_floor_beside_it():
    centres = (room_cubes() + 0.5) * VOXEL
    # floor gaussians over the left half, one per cube, all one colour, 1 cm up
    ix, iy = np.meshgrid(np.arange(25), np.arange(50))
    seen = np.concatenate([gaussian(((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, 0.01), scale=(0.02, 0.02, 0.002))
                           for a, b in zip(ix.ravel(), iy.ravel())])
    seen["rgba"][:, :3] = (90, 80, 70)
    out, s = C.clean(seen, centres, FLOOR_Z, None)
    patches = out[len(seen):]
    assert s["kept"] == len(seen) and s["floor_patches"] == len(patches) > 1000
    np.testing.assert_array_equal(out[:len(seen)], seen)              # the trained ones first, untouched
    assert patches["pos"][:, 0].min() > 0.9                            # only where nothing was
    assert patches["pos"][:, 0].max() < 2.0 and patches["pos"][:, 1].max() < 2.0   # and only inside
    np.testing.assert_allclose(patches["pos"][:, 2], 0.01, atol=1e-6)  # at the trained floor's height
    assert (patches["rgba"][:, :3] == (90, 80, 70)).all()
    assert (patches["scale"][:, 2] < patches["scale"][:, 0] / 3).all() # flat
    # reach: nothing further than fill_reach_m from floor that was seen
    near, _ = C.clean(seen, centres, FLOOR_Z, {"fill_reach_m": 0.3})
    assert 0 < len(near) - len(seen) < len(patches)
    assert near["pos"][len(seen):, 0].max() < 1.0 + 0.3 + VOXEL


def test_a_covered_floor_gets_no_patches():
    ix, iy = np.meshgrid(np.arange(25), np.arange(25))
    seen = np.concatenate([gaussian(((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, 0.0)) for a, b in zip(ix.ravel(), iy.ravel())])
    out, s = C.clean(seen, (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, None)
    assert s["floor_patches"] == 0 and len(out) == len(seen)


def test_the_wider_cube_set_is_used_when_the_model_has_one(tmp_path):
    # dropmodel thins the view's cubes above the floor; clean keeps to what was seen at all
    from dropmodel import WIDE_NAME
    write_drop(tmp_path, floor_cubes())
    shelf = gaussian((0.5, 0.5, 0.6))
    np.concatenate([gaussian(ON_FLOOR), shelf]).tofile(tmp_path / "model.splat")
    assert C.build(tmp_path, NO_FILL, log=lambda m: None)["kept"] == 1
    rec = np.zeros(1, BIN_DTYPE)
    rec["ix"], rec["iy"], rec["iz"] = 12, 12, 14           # a cube at the shelf, in the wide set only
    np.concatenate([np.fromfile(tmp_path / "drop.bin", BIN_DTYPE), rec]).tofile(tmp_path / WIDE_NAME)
    assert C.build(tmp_path, NO_FILL, log=lambda m: None)["kept"] == 2


# -- the flat tops (clean.top_patches) ------------------------------------------------------

TOP_Z = 0.80                       # a table's top face: cubes at iz 19 (0.76-0.80)
TABLE = (5, 25)                    # its cells, i and j both: 20 x 20 cubes, 0.64 m2
HOLE = (8, 13)                     # a block of it no keyframe gave a gaussian on
BOX = (17, 21)                     # a box standing on it, 0.2 m tall
NO_FLOOR = {"floor_fill": False, "sided": False}


def table_cubes(lo=TABLE[0], hi=TABLE[1]):
    i = np.arange(lo, hi)
    ix, iy = np.meshgrid(i, i)
    top = np.stack([ix.ravel(), iy.ravel(), np.full(ix.size, 19)], axis=1)
    b = np.arange(*BOX)
    bx, by, bz = np.meshgrid(b, b, np.arange(20, 25))
    return np.concatenate([floor_cubes(30), top, np.stack([bx.ravel(), by.ravel(), bz.ravel()], 1)])


def in_block(ij, block):
    return ((ij >= block[0]) & (ij < block[1])).all(axis=1)


def table_gaussians(lo=TABLE[0], hi=TABLE[1], skip=lambda ij: False):
    """One flat, opaque gaussian per cube of the top, the table's colour, 1 cm under its
    face; none in HOLE or under BOX; the box itself in blue."""
    gs = []
    for a in range(lo, hi):
        for b in range(lo, hi):
            ij = np.array([[a, b]])
            if in_block(ij, HOLE)[0] or in_block(ij, BOX)[0] or skip(ij[0]):
                continue
            g = gaussian(((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, TOP_Z - 0.01), scale=(0.02, 0.02, 0.002))
            g["rgba"][:, :3] = (200, 100, 50)
            gs.append(g)
    for a in range(*BOX):
        for b in range(*BOX):
            for z in (0.9, 1.0):          # top_clear_n is 2: one stray gaussian is not a box
                g = gaussian(((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, z), scale=(0.02, 0.02, 0.002))
                g["rgba"][:, :3] = (0, 0, 255)
                gs.append(g)
    return np.concatenate(gs)


def table_surface(lo=TABLE[0], hi=TABLE[1]):
    i = np.arange(lo, hi)
    cells = [[int(a), int(b)] for a in i for b in i]
    return [{"id": 0, "z": TOP_Z, "area_m2": len(cells) * VOXEL * VOXEL, "cells": cells}]


def clean_table(splat, cfg=None, surfaces=None, cubes=None):
    centres = (table_cubes() + 0.5) * VOXEL
    return C.clean(splat, centres, FLOOR_Z, {**NO_FLOOR, **(cfg or {})},
                   surfaces=table_surface() if surfaces is None else surfaces, voxel=VOXEL,
                   cubes=cubes)


def test_a_hole_in_a_table_top_is_patched_flat_at_its_height_in_its_colour():
    splat = table_gaussians()
    out, s = clean_table(splat)
    patches = out[s["kept"]:]
    assert s["kept"] == len(splat) and s["tops_filled"] == 1
    np.testing.assert_array_equal(out[:len(splat)], splat)            # the trained ones first, untouched
    ij = np.floor(patches["pos"][:, :2] / VOXEL).astype(int)
    assert s["top_patches"] == len(patches) == 25 and in_block(ij, HOLE).all()   # the hole, all of it
    np.testing.assert_allclose(patches["pos"][:, 2], TOP_Z - 0.01, atol=1e-6)    # the top as trained
    assert (patches["rgba"][:, :3] == (200, 100, 50)).all() and (patches["rgba"][:, 3] > 200).all()
    assert (patches["scale"][:, 2] < patches["scale"][:, 0] / 3).all()           # flat
    np.testing.assert_allclose(patches["scale"][:, 0], 0.6 * VOXEL, rtol=1e-6)   # sized to the cell


def test_nothing_is_patched_under_or_beside_what_stands_on_the_top():
    # The box's footprint has no gaussian on the plane either, but it has cubes over it...
    out, s = clean_table(table_gaussians())
    ij = np.floor(out[s["kept"]:]["pos"][:, :2] / VOXEL).astype(int)
    assert not in_block(ij, (BOX[0] - 1, BOX[1] + 1)).any()
    # ...and the box's lid alone, with no cubes at all (black, shiny: no depth), keeps it too
    cubes = (np.concatenate([floor_cubes(30), table_cubes()[table_cubes()[:, 2] == 19]]) + 0.5) * VOXEL
    out, s = clean_table(table_gaussians(), cubes=cubes)
    ij = np.floor(out[s["kept"]:]["pos"][:, :2] / VOXEL).astype(int)
    assert not in_block(ij, (BOX[0] - 1, BOX[1] + 1)).any() and in_block(ij, HOLE).sum() == 25


def test_a_cell_with_one_speck_on_it_is_still_open():
    speck = gaussian(((HOLE[0] + 0.5) * VOXEL, (HOLE[0] + 0.5) * VOXEL, TOP_Z), scale=(0.004, 0.004, 0.001), alpha=255)
    speck["rgba"][:, :3] = (200, 100, 50)
    out, s = clean_table(np.concatenate([table_gaussians(), speck]))
    assert s["top_patches"] == 25


def test_the_rim_is_filled_between_gaussians_not_past_them():
    # dropmodel's cells are the top with solid_m (3 cubes) shaved off every edge; the cubes
    # and gaussians reach the true edge, and the cubes (the edge's own face, depth spill) a
    # cube further. One rim cell has no gaussian: a gap, patched. Past the last gaussian: not.
    gap = (TABLE[0] + 1, TABLE[0] + 10)
    splat = table_gaussians(skip=lambda ij: tuple(ij) == gap)
    centres = (table_cubes(TABLE[0] - 1, TABLE[1] + 1) + 0.5) * VOXEL
    out, s = C.clean(splat, centres, FLOOR_Z, NO_FLOOR, surfaces=table_surface(TABLE[0] + 3, TABLE[1] - 3),
                     voxel=VOXEL)
    ij = np.floor(out[s["kept"]:]["pos"][:, :2] / VOXEL).astype(int)
    assert in_block(ij, TABLE).all()
    assert {tuple(x) for x in ij} == {gap} | {(a, b) for a in range(*HOLE) for b in range(*HOLE)}


def test_small_tops_barely_seen_tops_and_the_switch():
    splat = table_gaussians()
    assert clean_table(splat, {"top_fill": False})[1]["top_patches"] == 0
    assert clean_table(splat, {"top_min_area_m2": 1.0})[1]["top_patches"] == 0
    # a top whose gaussians cover under top_min_seen of it is not filled: that is inventing it
    sparse = splat[np.floor(splat["pos"][:, 0] / VOXEL).astype(int) < TABLE[0] + 4]
    assert clean_table(sparse)[1]["top_patches"] == 0
    assert clean_table(sparse, {"top_min_seen": 0.1})[1]["top_patches"] > 0


def test_build_fills_the_tops_in_drop_json_and_says_so(tmp_path):
    write_drop(tmp_path, table_cubes())
    meta = json.loads((tmp_path / "drop.json").read_text())
    meta["surfaces"] = table_surface()
    (tmp_path / "drop.json").write_text(json.dumps(meta))
    table_gaussians().tofile(tmp_path / "model.splat")
    lines = []
    s = C.build(tmp_path, NO_FLOOR, log=lines.append)
    assert s["top_patches"] == 25 and "25 top patches added on 1 flat tops" in lines[-1]
    assert json.loads((tmp_path / "clean.json").read_text())["top_patches"] == 25


# -- which side the cameras saw (clean.sides) ------------------------------------------------

def camera(pos, look_at):
    """An OpenCV c2w at pos, z towards look_at."""
    pos, look_at = np.asarray(pos, float), np.asarray(look_at, float)
    z = (look_at - pos) / np.linalg.norm(look_at - pos)
    x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, pos
    return m


def wall(pos, rot=(255, 128, 128, 128)):
    """A flat gaussian standing in the y-z plane: its thin axis is x (identity rotation)."""
    g = gaussian(pos, scale=(0.005, 0.05, 0.05))
    g["rot"] = rot
    return g


WALL = (2.0, 0.0, 1.0)
INSIDE = [camera((0.0, y, 1.1), WALL) for y in (-0.5, 0.0, 0.5)]      # the room side: -x
OUTSIDE = [camera((4.0, y, 1.1), WALL) for y in (-0.5, 0.0, 0.5)]


def test_a_wall_gets_the_side_the_cameras_were_on():
    # Whichever way its quaternion happened to have the thin axis, the side is the one the
    # cameras were on, at full length (a flat gaussian: its own normal).
    for rot in ((255, 128, 128, 128), (128, 128, 255, 128)):          # identity; half a turn about y
        g = wall(WALL, rot)
        out, n = C.sides(g, np.array(INSIDE))
        v = C.side_vectors(out)[0]
        assert n == 1 and np.allclose(v, (-1, 0, 0), atol=0.02), (rot, v)
        # Nothing else about it changed, and the scales by less than a part in 10,000.
        assert (out["pos"] == g["pos"]).all() and (out["rgba"] == g["rgba"]).all() and (out["rot"] == g["rot"]).all()
        assert np.allclose(out["scale"], g["scale"], rtol=1e-4)
    out, _ = C.sides(wall(WALL), np.array(OUTSIDE))
    assert np.allclose(C.side_vectors(out)[0], (1, 0, 0), atol=0.02)
    # Seen only at a slant, it still faces the room squarely: the normal, not the slant.
    out, _ = C.sides(wall(WALL), np.array([camera((1.0, 3.0, 1.0), WALL)]))
    assert np.allclose(C.side_vectors(out)[0], (-1, 0, 0), atol=0.02)


def test_a_blob_gets_the_direction_it_was_seen_from_at_half_length():
    ball = gaussian(WALL, scale=(0.05, 0.05, 0.04))
    out, n = C.sides(ball, np.array(INSIDE))
    v = C.side_vectors(out)[0]
    assert n == 1 and abs(np.linalg.norm(v) - 0.5) < 0.02 and v[0] < -0.45, v
    # Seen from all round, the views cancel: no side.
    ring = [camera((2 + 2 * np.cos(a), 2 * np.sin(a), 1.0), WALL) for a in np.linspace(0, 2 * np.pi, 8, endpoint=False)]
    out, n = C.sides(ball, np.array(ring))
    assert n == 0 and not C.side_vectors(out).any()


def test_seen_from_both_sides_or_unseen_has_no_side():
    both, n = C.sides(wall(WALL), np.array(INSIDE + OUTSIDE))
    assert n == 0 and not C.side_vectors(both).any()
    far = [camera((40.0, 0.0, 1.1), WALL)]                            # out of range
    assert C.sides(wall(WALL), np.array(far))[1] == 0
    away = [camera((0.0, 0.0, 1.1), (-5.0, 0.0, 1.1))]                # looking the other way
    assert C.sides(wall(WALL), np.array(away))[1] == 0
    # One stray view from behind among many from the front is not "both".
    out, n = C.sides(wall(WALL), np.array(INSIDE * 3 + OUTSIDE[:1]))
    assert n == 1 and C.side_vectors(out)[0, 0] < -0.98


def test_build_marks_sides_only_when_the_job_has_its_cameras(tmp_path):
    write_drop(tmp_path, floor_cubes())
    np.concatenate([gaussian(ON_FLOOR)]).tofile(tmp_path / "model.splat")
    s = C.build(tmp_path, NO_FILL, log=lambda m: None)
    assert s["sided"] == 0 and json.loads((tmp_path / C.INFO_NAME).read_text())["sided"] == 0
    (tmp_path / "keyframe_poses.json").write_text(json.dumps(
        [camera((0.0, 0.0, 1.1), ON_FLOOR).tolist(), camera((1.0, 0.0, 1.1), ON_FLOOR).tolist()]))
    s = C.build(tmp_path, NO_FILL, log=lambda m: None)
    out = np.fromfile(tmp_path / C.OUT_NAME, SPLAT_DTYPE)
    assert s["sided"] == 1 and C.side_vectors(out)[0, 2] > 0.98        # the floor faces up
    assert json.loads((tmp_path / C.INFO_NAME).read_text())["sided"] == 1
    assert C.build(tmp_path, {**NO_FILL, "sided": False}, log=lambda m: None)["sided"] == 0


# --- a job splat/fill.py has trained on painted views -----------------------------------

def filled(job_dir, cams):
    (job_dir / "fill").mkdir()
    (job_dir / "fill" / "views.json").write_text(json.dumps({"c2w": np.asarray(cams).tolist()}))


def test_painted_views_count_as_cameras_for_the_side(tmp_path):
    real = camera((1.0, 0.5, 0.5), (0.5, 0.5, 0.5))
    (tmp_path / "keyframe_poses.json").write_text(json.dumps([real.tolist()]))
    assert len(C.read_cameras(tmp_path)) == 1 and C.fill_cameras(tmp_path) is None
    filled(tmp_path, [camera((0.0, 0.5, 0.5), (0.5, 0.5, 0.5))])
    assert len(C.read_cameras(tmp_path)) == 2
    assert len(C.read_cameras(tmp_path, fill=False)) == 1      # what fill.py itself plans from
    # a wall the robot saw from +x and a painted view showed from -x has no hidden side
    _, n = C.sides(wall((0.5, 0.5, 0.5)), C.read_cameras(tmp_path))
    assert n == 0
    _, n = C.sides(wall((0.5, 0.5, 0.5)), C.read_cameras(tmp_path, fill=False))
    assert n == 1


def test_a_filled_job_keeps_what_is_a_little_further_from_the_cubes(tmp_path):
    write_drop(tmp_path, floor_cubes())
    back = gaussian((0.5, 0.5, 0.25))            # 25 cm over the floor's cubes: the back of something
    far = gaussian((0.5, 0.5, 0.60))             # nothing measured anywhere near
    under = gaussian((0.5, 0.5, -0.25))          # under the floor: the wider reach is not a taller band
    np.concatenate([gaussian(ON_FLOOR), back, far, under]).tofile(tmp_path / "model.splat")
    s = C.build(tmp_path, NO_FILL, log=lambda m: None)
    assert s["kept"] == 1 and "filled" not in s
    filled(tmp_path, [camera((1.0, 0.5, 0.5), (0.5, 0.5, 0.5))])
    s = C.build(tmp_path, NO_FILL, log=lambda m: None)
    assert s["kept"] == 2 and s["filled"] is True
    assert s["removed"]["near"] == 1 and s["removed"]["band"] == 1


def test_a_floor_of_faint_gaussians_is_patched():
    # seh5040 (2026-12-12): dark blotches all over the cleaned splat's floor. Each cell had
    # a gaussian over fill_alpha, so it counted as covered, and the dark showed through it
    ix, iy = np.meshgrid(np.arange(25), np.arange(25))
    at = [((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, 0.0) for a, b in zip(ix.ravel(), iy.ravel())]
    faint = np.concatenate([gaussian(p, scale=(0.02, 0.02, 0.002), alpha=40) for p in at])   # 0.16 each
    out, s = C.clean(faint, (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, None)
    assert s["floor_patches"] == 0                       # none is opaque enough to lend a patch its colour
    some = np.concatenate([faint, gaussian(at[0], alpha=200)])
    out, s = C.clean(some, (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, None)
    assert s["floor_patches"] == len(faint) - 1 and len(out) == len(some) + len(faint) - 1
    # ...and eight such in a cell hide enough between them
    out, s = C.clean(np.concatenate([faint] * 8 + [gaussian(at[0], alpha=200)]), (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, None)
    assert s["floor_patches"] == 0


def test_black_spots_in_the_floor_are_removed_and_painted_over():
    # seh5040 (2026-12-12): opaque black gaussians at the floor's height, and the floor
    # patches beside them took their colour
    ix, iy = np.meshgrid(np.arange(25), np.arange(25))
    at = [((a + 0.5) * VOXEL, (b + 0.5) * VOXEL, 0.0) for a, b in zip(ix.ravel(), iy.ravel())]
    floor = np.concatenate([gaussian(p, scale=(0.02, 0.02, 0.002)) for p in at])   # each covers its own cell
    black = np.arange(len(floor)) % 7 == 0
    floor["rgba"][black, :3] = 0
    out, s = C.clean(floor, (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, None)
    assert s["floor_dark"] == int(black.sum()) and s["kept"] == int((~black).sum())
    assert s["floor_patches"] == int(black.sum())
    assert (out["rgba"][:, :3] == 120).all()                       # the floor's own colour everywhere
    # not without the fill: they would leave holes
    out, s = C.clean(floor, (floor_cubes() + 0.5) * VOXEL, FLOOR_Z, NO_FILL)
    assert "floor_dark" not in s and len(out) == len(floor)
