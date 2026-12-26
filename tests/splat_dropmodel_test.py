"""splat/dropmodel.py: the clean, clickable model behind the operator view's Drop point mode.

No GPU, no ROS, no real map: a keyframe set is RENDERED here, depth by ray casting against
boxes (a floor, a table on four legs, a "ghost floor" floating over nothing), from cameras on
a ring looking at the table, in the layout splat/dataset.py writes (transforms.json, OpenCV
c2w, uint16 mm depth PNGs). Needs numpy, scipy and Pillow, as the worker does.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
Image = pytest.importorskip("PIL.Image")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import dropmodel as D  # noqa: E402

W, H, F = 212, 120, 150.0                             # a D435 at quarter resolution
FLOOR = ((-3.0, -3.0, -0.05), (3.0, 3.0, 0.0))
TOP = ((0.4, -0.5, 0.68), (1.4, 0.5, 0.72))           # a 1 x 1 m table top, face at 0.72 m
LEGS = [((x, y, 0.0), (x + 0.05, y + 0.05, 0.68)) for x in (0.4, 1.35) for y in (-0.5, 0.45)]
GHOST = ((-2.6, -2.6, 0.18), (-1.4, -1.4, 0.20))      # floats: no legs, nothing under it


def look_at(pos, target):
    """OpenCV c2w: x right, y down, z forward."""
    f = np.asarray(target, float) - pos
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    d = np.cross(f, r)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = r, d, f, pos
    return T


def render_depth(T, boxes):
    """z-depth (m) along the optical axis; 0 where the ray hits nothing."""
    v, u = np.mgrid[0:H, 0:W].astype(float)
    dirs_c = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones_like(u)], -1)   # z = 1
    dirs = dirs_c @ T[:3, :3].T
    o = T[:3, 3]
    best = np.full((H, W), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for lo, hi in boxes:
            t1 = (np.asarray(lo) - o) / dirs
            t2 = (np.asarray(hi) - o) / dirs
            tn = np.nanmax(np.minimum(t1, t2), -1)
            tf = np.nanmin(np.maximum(t1, t2), -1)
            hit = (tf >= tn) & (tn > 0)
            best = np.where(hit & (tn < best), tn, best)
    return np.where(np.isfinite(best), best, 0.0)    # dirs_c has z = 1, so t IS z-depth


def make_dataset(root: Path, *, n=16, noise_frame=None, ghost=True):
    (root / "images").mkdir(parents=True)
    (root / "depth").mkdir()
    boxes = [FLOOR, TOP, *LEGS] + ([GHOST] if ghost else [])
    frames = []
    targets = [(0.9, 0.0, 0.5), (-2.0, -2.0, 0.1)]
    for i in range(n):
        a = 2 * np.pi * i / n
        tgt = targets[i % 2]
        pos = np.array([tgt[0] + 2.2 * np.cos(a), tgt[1] + 2.2 * np.sin(a), 1.1])
        T = look_at(pos, tgt)
        z = render_depth(T, boxes)
        if i == noise_frame:
            # One frame's worth of garbage: depth that puts points in mid-air.
            rng = np.random.default_rng(0)
            vv, uu = rng.integers(0, H, 400), rng.integers(0, W, 400)
            z[vv, uu] = rng.uniform(0.8, 1.6, 400)
        Image.fromarray(np.round(z * 1000).astype(np.uint16)).save(root / "depth" / f"{i}.png")
        Image.fromarray(np.full((H, W, 3), 128, np.uint8)).save(root / "images" / f"{i}.jpg")
        frames.append({"id": i, "file_path": f"images/{i}.jpg", "depth_file_path": f"depth/{i}.png",
                       "w": W, "h": H, "fl_x": F, "fl_y": F, "cx": W / 2, "cy": H / 2,
                       "transform_matrix": T.tolist()})
    (root / "transforms.json").write_text(json.dumps({
        "frame_convention": "opencv", "world_frame": "map", "depth_unit_scale_factor": 0.001,
        "meta": {"map": "synthetic"}, "frames": frames}))
    return root


# 16 cameras on a ring: a cube is seen by a handful, so the stricter count for cubes above
# the floor (min_views_above, tuned on a 419-keyframe map) is its own test below.
CFG = {"decimate": 1, "min_cluster": 10, "voxel_m": 0.04, "min_views_above": 3}


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    root = tmp_path_factory.mktemp("drop")
    ds = make_dataset(root / "ds", noise_frame=3)
    s = D.build(ds, root / "out", CFG, log=lambda m: None)
    rec = np.fromfile(root / "out" / "drop.bin", D.BIN_DTYPE)
    return s, rec, root


def test_writes_the_files_the_view_reads(built):
    s, rec, root = built
    on_disk = json.loads((root / "out" / "drop.json").read_text())
    assert on_disk["count"] == len(rec) == s["count"] > 1000
    assert rec.dtype.itemsize == 10              # operator_droppoint.js BIN_STRIDE
    assert on_disk["frame"] == "map" and on_disk["map"] == "synthetic"
    assert on_disk["voxel"] == 0.04


def test_finds_the_floor(built):
    s, _, _ = built
    assert abs(s["floor_z"] - 0.0) <= 0.04


def test_the_table_is_one_surface_at_its_height(built):
    s, _, _ = built
    tables = [x for x in s["surfaces"] if abs(x["z"] - 0.72) <= 0.05]
    assert len(tables) == 1, s["surfaces"]
    t = tables[0]
    assert abs(t["height"] - 0.72) <= 0.06
    # The height the depth measured (the table's top is at 0.72), not the top face of its cube
    # layer, which is 0.76: over the splat that floated the highlight above the table.
    assert abs(t["z"] - 0.72) <= 0.015, t["z"]
    assert 0.6 <= t["area_m2"] <= 1.3, t["area_m2"]          # 1 m^2, voxel-rounded
    assert abs(t["center"][0] - 0.9) < 0.1 and abs(t["center"][1]) < 0.1
    cells = np.array(t["cells"])
    assert len(cells) * 0.04 ** 2 == pytest.approx(t["area_m2"])


def test_a_ghost_floor_is_not_a_surface(built):
    """Flat, big, 0.2 m up, but standing on nothing: the double floor of a two-session map."""
    s, _, _ = built
    ghost = [x for x in s["surfaces"] if x["center"][0] < -1 and x["center"][1] < -1]
    assert ghost == [], ghost


def test_the_ghost_would_be_a_surface_without_the_support_rule(tmp_path):
    ds = make_dataset(tmp_path / "ds")
    s = D.build(ds, tmp_path / "out", {**CFG, "min_support": 0, "min_height": 0.15},   # the ghost floats 0.2 m up
                log=lambda m: None)
    assert any(x["center"][0] < -1 and x["center"][1] < -1 for x in s["surfaces"]), s["surfaces"]


def test_the_floor_is_never_a_surface(built):
    s, _, _ = built
    assert all(x["height"] >= D.DEFAULTS["min_height"] for x in s["surfaces"])


def air_voxels(rec, voxel):
    """Cubes in empty air: over the floor, outside the table's and the ghost's columns.
    Nothing in the scene is there, so anything there is noise."""
    x, y, z = ((rec[k] + 0.5) * voxel for k in ("ix", "iy", "iz"))
    on_table = (x > 0.3) & (x < 1.5) & (y > -0.6) & (y < 0.6)
    in_ghost = (x > -2.7) & (x < -1.3) & (y > -2.7) & (y < -1.3)
    return int(((z > 0.1) & ~on_table & ~in_ghost).sum())


def test_one_frames_noise_does_not_survive(built):
    """400 mid-air points in ONE keyframe: min_views and the edge test throw every one away."""
    s, rec, _ = built
    assert air_voxels(rec, s["voxel"]) == 0


def test_the_noise_shows_up_without_the_filters(tmp_path):
    ds = make_dataset(tmp_path / "ds", noise_frame=3)
    s = D.build(ds, tmp_path / "out", {**CFG, "min_views": 1, "min_views_above": 1, "min_cluster": 1, "edge_frac": 1e9},
                log=lambda m: None)
    rec = np.fromfile(tmp_path / "out" / "drop.bin", D.BIN_DTYPE)
    assert air_voxels(rec, s["voxel"]) > 20


def test_crops_to_the_ceiling(tmp_path):
    ds = make_dataset(tmp_path / "ds")
    s = D.build(ds, tmp_path / "out", {**CFG, "ceiling_m": 0.5}, log=lambda m: None)
    rec = np.fromfile(tmp_path / "out" / "drop.bin", D.BIN_DTYPE)
    assert ((rec["iz"] + 0.5) * s["voxel"]).max() <= s["floor_z"] + 0.5 + 0.04
    assert all(x["z"] <= s["floor_z"] + 0.5 + 0.04 for x in s["surfaces"])


def test_flying_pixels_at_a_depth_edge():
    z = np.full((5, 6), 1.0, np.float32)
    z[:, 3:] = 3.0                              # an edge between columns 2 and 3
    bad = D.flying_mask(z, 0.04)
    assert bad[:, 2].all() and bad[:, 3].all()
    assert not bad[:, 0].any() and not bad[:, 5].any()
    z[2, 0] = 0.0                               # a hole: its neighbours are edges too
    assert D.flying_mask(z, 0.04)[1, 0]


def test_a_surface_seen_at_a_low_angle_is_not_an_edge():
    """The floor 3-5 m out: big steps from row to row, but smooth. It must survive."""
    rows = 3.0 / (1 - np.linspace(0, 0.4, 40))  # depth of a plane seen at a grazing angle
    z = np.repeat(rows[:, None], 8, axis=1).astype(np.float32)
    assert np.abs(np.diff(rows) / rows[1:]).max() > 0.01
    assert not D.flying_mask(z, 0.04)[1:-1, 1:-1].any()
    z[20, 4] = 2.0                              # one pixel off the plane
    assert D.flying_mask(z, 0.04)[20, 4]


def test_no_depth_is_an_error(tmp_path):
    ds = make_dataset(tmp_path / "ds", n=2)
    meta = json.loads((ds / "transforms.json").read_text())
    for f in meta["frames"]:
        del f["depth_file_path"]
    (ds / "transforms.json").write_text(json.dumps(meta))
    with pytest.raises(D.DropModelError):
        D.build(ds, tmp_path / "out", CFG, log=lambda m: None)


def test_should_stop_cancels(tmp_path):
    ds = make_dataset(tmp_path / "ds", n=4)
    with pytest.raises(InterruptedError):
        D.build(ds, tmp_path / "out", CFG, log=lambda m: None, should_stop=lambda: True)
    assert not (tmp_path / "out" / "drop.json").exists()


def slab(x0, x1, y0, y1, k):
    ix, iy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1))
    return np.stack([ix.ravel(), iy.ravel(), np.full(ix.size, k)], axis=1)


def legs(x, y, k):
    return np.array([(x, y, j) for j in range(1, k)])


def cluttered_table():
    """Floor at layer 0, a 1.2 x 0.8 m table top at layer 20 on four legs, and on it a box
    whose sides climb 0.4 m from the top in steps: its cubes touch the table's."""
    parts = [slab(-10, 50, -10, 40, 0), slab(0, 30, 0, 20, 20)]
    parts += [legs(x, y, 20) for x in (0, 29) for y in (0, 19)]
    for step in range(10):                              # a pyramid: every layer has top cubes
        parts.append(slab(10 + step // 2, 20 - step // 2, 5 + step // 2, 15 - step // 2, 21 + step))
    return np.concatenate(parts)


def test_a_table_with_something_on_it_is_still_a_surface():
    # seh6040_4 (2026-12-06): bench tops joined to the monitors and boxes on them into one
    # blob 23 layers tall, and no surface over 0.2 m was found in a room full of tables
    out = D.find_surfaces(cluttered_table(), 0.04, 0, {**D.DEFAULTS}, log=lambda m: None)
    tables = [s for s in out if abs(s["height"] - 0.80) <= 0.05]
    assert len(tables) == 1, [(s["height"], s["area_m2"]) for s in out]
    assert 0.6 <= tables[0]["area_m2"] <= 1.0
    assert sum(s["area_m2"] for s in out if s["height"] > 0.9) < 0.3     # the box's slope is not a table


def test_a_top_with_a_notch_keeps_the_flat_part_beside_it():
    # seh5040 (2026-12-12): clearly flat bench beside a keyboard was left unmarked, because
    # the 12 cm shaved off every edge came back only where a square fits
    floor = slab(-10, 60, -10, 50, 0)
    top = slab(0, 30, 0, 20, 20)                                   # 1.2 x 0.8 m
    tongue = slab(30, 34, 8, 12, 20)                               # a 16 x 16 cm corner sticking out
    cubes = np.concatenate([floor, top, tongue, *[legs(x, y, 20) for x in (0, 29) for y in (0, 19)]])
    cells = lambda c: {tuple(ij) for s in D.find_surfaces(cubes, 0.04, 0, c, log=lambda m: None) for ij in s["cells"]}
    off, on = cells({**D.DEFAULTS, "regrow_m": 0.0}), cells({**D.DEFAULTS})
    assert (32, 10) not in off and (32, 10) in on
    assert off < on and all(0 <= i < 34 and 0 <= j < 20 for i, j in on)    # never past the top's own cells


def test_a_strip_is_not_a_surface_and_only_the_biggest_are_kept():
    floor = slab(-10, 120, -10, 40, 0)
    strip = np.concatenate([slab(0, 60, 0, 2, 20), legs(0, 0, 20), legs(59, 1, 20)])    # 2.4 m x 8 cm: 0.19 m2
    assert D.find_surfaces(np.concatenate([floor, strip]), 0.04, 0, {**D.DEFAULTS}, log=lambda m: None) == []
    tops = [np.concatenate([slab(14 * i, 14 * i + 7 + i, 10, 20, 20), legs(14 * i, 10, 20)]) for i in range(5)]
    out = D.find_surfaces(np.concatenate([floor, *tops]), 0.04, 0, {**D.DEFAULTS, "max_surfaces": 3},
                          log=lambda m: None)
    assert len(out) == 3 and [s["id"] for s in out] == [0, 1, 2]
    assert out[0]["area_m2"] > out[1]["area_m2"] > out[2]["area_m2"] > 0.13       # 7..11 x 10 cells; corners kept


def test_cubes_above_the_floor_need_more_views_and_the_floor_does_not(tmp_path):
    ds = make_dataset(tmp_path / "ds", ghost=False)
    loose = D.build(ds, tmp_path / "a", CFG, log=lambda m: None)
    strict = D.build(ds, tmp_path / "b", {**CFG, "min_views_above": 12}, log=lambda m: None)
    a = np.fromfile(tmp_path / "a" / "drop.bin", D.BIN_DTYPE)
    b = np.fromfile(tmp_path / "b" / "drop.bin", D.BIN_DTYPE)
    fl = round(loose["floor_z"] / loose["voxel"]) - 1
    assert (b["iz"] <= fl + 1).sum() == (a["iz"] <= fl + 1).sum() > 1000       # the floor: untouched
    assert (b["iz"] > fl + 1).sum() < 0.8 * (a["iz"] > fl + 1).sum()            # the table: thinned
    assert strict["params"]["min_views_above"] == 12


def test_corrected_cameras_move_the_model_to_where_the_splat_is(tmp_path):
    # A keyframe set whose poses are all 8 cm off in x (two cubes), and the corrected ones.
    ds = make_dataset(tmp_path / "ds")
    meta = json.loads((ds / "transforms.json").read_text())
    true = [f["transform_matrix"] for f in meta["frames"]]
    for f in meta["frames"]:
        f["transform_matrix"] = [row[:] for row in f["transform_matrix"]]
        f["transform_matrix"][0][3] += 0.08
    (ds / "transforms.json").write_text(json.dumps(meta))
    (tmp_path / "poses.json").write_text(json.dumps(true))
    centre = lambda s: next(x for x in s["surfaces"] if abs(x["z"] - 0.72) <= 0.05)["center"][0]
    off = D.build(ds, tmp_path / "off", CFG, log=lambda m: None)
    poses = D.load_poses(tmp_path / "poses.json", meta["frames"])
    assert poses is not None
    on = D.build(ds, tmp_path / "on", CFG, log=lambda m: None, poses=poses, poses_from="job-1")
    assert off["poses"] == "dataset" and on["poses"] == "job-1"
    assert abs(centre(off) - 0.98) < 0.03 and abs(centre(on) - 0.9) < 0.03, (centre(off), centre(on))


def test_cameras_of_another_recording_are_refused(tmp_path):
    ds = make_dataset(tmp_path / "ds")
    frames = json.loads((ds / "transforms.json").read_text())["frames"]
    true = [f["transform_matrix"] for f in frames]
    pf = tmp_path / "poses.json"
    assert D.load_poses(pf, frames) is None                       # no file
    pf.write_text(json.dumps(true[:-1]))
    assert D.load_poses(pf, frames) is None                       # another count
    far = [[row[:] for row in m] for m in true]
    far[3][1][3] += 0.5
    pf.write_text(json.dumps(far))
    assert D.load_poses(pf, frames) is None                       # half a metre is not a correction
    turned = [[row[:] for row in m] for m in true]
    turned[5] = (np.array(true[5]) @ np.diag([-1.0, 1.0, -1.0, 1.0])).tolist()   # facing backwards
    pf.write_text(json.dumps(turned))
    assert D.load_poses(pf, frames) is None
    with pytest.raises(D.DropModelError):
        D.build(ds, tmp_path / "out", CFG, log=lambda m: None, poses=true[:-1])


def test_a_masked_object_is_not_in_the_model(tmp_path):
    """splat/movers.py's masks: with the table masked in every keyframe there are no cubes
    at its height and nothing to drop on; the floor around it stays."""
    import movers
    ds = tmp_path / "ds"
    make_dataset(ds, ghost=False)
    meta = json.loads((ds / "transforms.json").read_text())
    scale, zlo, zhi = 0.001, 0.2, 0.9
    (ds / movers.MASK_DIR).mkdir()
    for f in meta["frames"]:
        d = np.asarray(Image.open(ds / f["depth_file_path"]), np.float32) * scale
        pts, _ = D.frame_points(d, None, f, {**D.DEFAULTS, "decimate": 1, "edge_frac": 1e9})
        # every pixel whose point is between the floor and just over the table top
        T = np.array(f["transform_matrix"])
        v, u = np.nonzero((d >= D.DEFAULTS["depth_min"]) & (d <= D.DEFAULTS["depth_max"]))
        cam = np.column_stack([(u - f["cx"]) / f["fl_x"] * d[v, u], (v - f["cy"]) / f["fl_y"] * d[v, u], d[v, u]])
        z = (cam @ T[:3, :3].T + T[:3, 3])[:, 2]
        m = np.zeros(d.shape, bool)
        m[v[(z > zlo) & (z < zhi)], u[(z > zlo) & (z < zhi)]] = True
        Image.fromarray(m.astype(np.uint8) * 255).save(movers.mask_path(ds, f))
    s = D.build(ds, tmp_path / "out", log=lambda *_: None)
    assert s["masked_frames"] == len(meta["frames"])
    assert s["surfaces"] == []
    rec = np.fromfile(tmp_path / "out" / "drop.bin", dtype=D.BIN_DTYPE)
    assert len(rec) > 100                                   # the floor


def test_a_top_built_of_small_cubes_is_found_on_bigger_ones():
    # 2026-12-12: the three seh maps rebuilt at 3 cm marked about half the top they had at
    # 4 cm. Small cubes leave a table a sheet full of holes, and the bands cut it to strips
    floor = slab(-20, 100, -20, 80, 0)
    top = slab(0, 60, 0, 40, 40)                                   # 1.2 x 0.8 m of 2 cm cubes
    top = top[(top[:, 0] % 4 == 1) | (top[:, 0] % 4 == 2)]             # ...in 4 cm stripes 4 cm apart
    cubes = np.concatenate([floor, top] + [legs(x, y, 40) for x in (0, 59) for y in (0, 39)])
    zs = (cubes[:, 2] + 0.5) * 0.02
    fine = D.find_surfaces(cubes, 0.02, 0, {**D.DEFAULTS, "surface_m": 0.0}, log=lambda m: None, zs=zs)
    out = D.find_surfaces(cubes, 0.02, 0, {**D.DEFAULTS}, log=lambda m: None, zs=zs)
    assert sum(s["area_m2"] for s in fine) < 0.5
    assert len(out) == 1 and 0.8 <= out[0]["area_m2"] <= 0.97, [(s["height"], s["area_m2"]) for s in out]
    assert abs(out[0]["height"] - 0.79) <= 0.011                   # the top's own cubes, not the 4 cm layer
    cells = np.asarray(out[0]["cells"])
    assert len(cells) * 0.02 * 0.02 == pytest.approx(out[0]["area_m2"], abs=1e-3)
    assert cells.min() >= 0 and cells[:, 0].max() < 60 and cells[:, 1].max() < 40


def test_a_top_runs_on_into_the_part_of_it_a_few_centimetres_higher():
    # seh5040 (2026-12-12): one bench marked in patches. Its far end was mapped on a later
    # lap a few centimetres off, outside the band, and too narrow there to be a top alone
    floor = slab(-10, 60, -10, 50, 0)
    low = slab(0, 20, 0, 20, 20)                                   # 0.8 x 0.8 m
    high = slab(20, 24, 0, 20, 23)                                 # 16 cm more of it, 12 cm up
    cubes = np.concatenate([floor, low, high] + [legs(x, y, 20) for x in (0, 19) for y in (0, 19)])
    cells = lambda c: {tuple(ij) for s in D.find_surfaces(cubes, 0.04, 0, c, log=lambda m: None) for ij in s["cells"]}
    apart, joined = cells({**D.DEFAULTS, "regrow_tol": 0.0}), cells({**D.DEFAULTS})
    assert (10, 10) in apart and (22, 10) not in apart
    assert (10, 10) in joined and (22, 10) in joined
    out = D.find_surfaces(cubes, 0.04, 0, {**D.DEFAULTS}, log=lambda m: None)
    assert len(out) == 1 and abs(out[0]["height"] - 0.80) <= 0.05  # ...at the big part's height


def test_what_stands_on_a_table_is_not_part_of_its_top():
    # seh5040 (2026-12-12): a bag on the bench was highlighted as bench. The top under it is
    # a hole (never seen), filling holes gave it back, and with it the cells under the bag
    floor = slab(-10, 60, -10, 50, 0)
    top = slab(0, 30, 0, 20, 20)
    top = top[~((top[:, 0] >= 12) & (top[:, 0] < 18) & (top[:, 1] >= 7) & (top[:, 1] < 13))]
    bag = np.concatenate([slab(12, 18, 7, 13, k) for k in range(21, 28)])     # 24 cm square, 28 cm tall
    hole = (top[:, 0] == 5) & (top[:, 1] == 5)                               # a pinhole, nothing over it
    cubes = np.concatenate([floor, top[~hole], bag] + [legs(x, y, 20) for x in (0, 29) for y in (0, 19)])
    out = D.find_surfaces(cubes, 0.04, 0, {**D.DEFAULTS}, log=lambda m: None)
    cells = {tuple(ij) for s in out for ij in s["cells"]}
    assert (25, 10) in cells and (5, 5) in cells
    assert not any((i, j) in cells for i in range(12, 18) for j in range(7, 13))


def test_a_finer_model_keeps_the_table_it_has_at_4_cm(tmp_path):
    # seh5040 at 1.5 cm (2026-12-12): 3 tops left of 12. A small cube is seen by too few
    # keyframes to pass min_views, so the table was thinned out before the surface step
    ds = make_dataset(tmp_path)
    s = D.build(ds, tmp_path / "out", {**CFG, "voxel_m": 0.015}, log=lambda m: None)
    assert s["voxel"] == 0.015
    tables = [x for x in s["surfaces"] if abs(x["z"] - 0.72) <= 0.05]
    assert len(tables) == 1, [(x["z"], x["area_m2"]) for x in s["surfaces"]]
    t = tables[0]
    assert 0.6 <= t["area_m2"] <= 1.3, t["area_m2"]
    # ...in the model's own 1.5 cm cells: as many as cover that area, over the table
    cells = np.array(t["cells"])
    assert len(cells) * 0.015 ** 2 == pytest.approx(t["area_m2"], rel=0.08)
    cx, cy = (cells[:, 0].mean() + 0.5) * 0.015, (cells[:, 1].mean() + 0.5) * 0.015
    assert abs(cx - 0.9) < 0.1 and abs(cy) < 0.1
    assert len({tuple(c) for c in cells.tolist()}) == len(cells)


def test_only_the_tops_at_table_height_when_asked():
    # 2026-12-12: a cardboard box, a cabinet and a wall ledge were offered beside the benches
    floor = slab(-10, 120, -10, 60, 0)
    parts = [floor]
    for x0, k in ((0, 21), (40, 22), (80, 21)):                    # three benches, one a layer off
        parts += [slab(x0, x0 + 25, 0, 20, k)] + [legs(x, y, k) for x in (x0, x0 + 24) for y in (0, 19)]
    parts += [slab(0, 12, 30, 42, 30)] + [legs(x, y, 30) for x in (0, 11) for y in (30, 41)]     # a cabinet, 1.2 m
    parts += [slab(40, 52, 30, 42, 10)] + [legs(x, y, 10) for x in (40, 51) for y in (30, 41)]   # a low box
    cubes = np.concatenate(parts)
    every = D.find_surfaces(cubes, 0.04, 0, {**D.DEFAULTS}, log=lambda m: None)
    assert len(every) == 5
    out = D.find_surfaces(cubes, 0.04, 0, {**D.DEFAULTS, "table_band_m": 0.08}, log=lambda m: None)
    assert len(out) == 3 and all(0.8 <= s["height"] <= 0.9 for s in out), [(s["height"], s["area_m2"]) for s in out]
    assert [s["id"] for s in out] == [0, 1, 2]
