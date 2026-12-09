"""splat/fill.py: the parts that need no GPU and no second machine: the path a clip flies,
which keyframes clips start from, and how the generator command is run and checked."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import fill as F  # noqa: E402

FLOOR = 0.1


def camera(pos, yaw_deg=0.0, pitch=0.0):
    """An OpenCV c2w at pos, looking along the floor at yaw (0 = world +x), y down."""
    y = math.radians(yaw_deg)
    z = np.array([math.cos(y) * math.cos(pitch), math.sin(y) * math.cos(pitch), math.sin(pitch)])
    x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, pos
    return m


def test_a_path_starts_on_the_keyframe_and_ends_over_it_looking_at_the_target():
    kf = camera((1.0, 2.0, 1.2))
    p = F.path(kf, FLOOR)
    assert p.shape == (121, 4, 4)
    np.testing.assert_array_equal(p[0], kf)                 # frame 0 IS the photo's camera
    tgt = F.target_of(kf, FLOOR, F.DEFAULTS)
    np.testing.assert_allclose(tgt, [4.5, 2.0, FLOOR + 0.6])
    end = p[-1]
    assert end[2, 3] == pytest.approx(1.2 + 2.6)            # up by rise_m
    to = (tgt - end[:3, 3]) / np.linalg.norm(tgt - end[:3, 3])
    np.testing.assert_allclose(end[:3, 2], to, atol=1e-9)   # looking at the target, down
    # every frame is a rotation, right-handed, and the camera never rolls (x stays level)
    for m in p:
        np.testing.assert_allclose(m[:3, :3] @ m[:3, :3].T, np.eye(3), atol=1e-9)
        assert np.linalg.det(m[:3, :3]) == pytest.approx(1.0) and abs(m[2, 0]) < 1e-9
    # no jumps: the model is given 121 frames of one continuous move
    assert np.linalg.norm(np.diff(p[:, :3, 3], axis=0), axis=1).max() < 0.08


def test_the_orbit_goes_round_the_target_the_way_asked():
    kf = camera((0.0, 0.0, 1.2))
    tgt = F.target_of(kf, FLOOR, F.DEFAULTS)[:2]
    for deg in (35.0, -35.0):
        end = F.path(kf, FLOOR, orbit_deg=deg)[-1, :2, 3] - tgt
        start = np.array([-2.5, 0.0]) - tgt                 # straight back, no orbit
        swung = math.degrees(math.atan2(end[1], end[0]) - math.atan2(start[1], start[0]))
        assert (swung + 180) % 360 - 180 == pytest.approx(deg)
        assert np.linalg.norm(end) == pytest.approx(np.linalg.norm(start))


def test_intrinsics_scale_to_the_clip_and_crop_top_and_bottom():
    K = F.intrinsics({"w": 424, "h": 240, "fl_x": 300.0, "fl_y": 300.0, "cx": 212.0, "cy": 120.0}, 1280, 704)
    s = 1280 / 424
    assert K[0, 0] == pytest.approx(300 * s) and K[1, 1] == pytest.approx(300 * s)
    assert K[0, 2] == pytest.approx(640.0)
    assert K[1, 2] == pytest.approx(352.0, abs=0.5)         # still the middle of the cropped frame


def table(cx, cy, half=0.5, step=0.1):
    a = np.arange(-half, half + 1e-9, step)
    x, y = np.meshgrid(cx + a, cy + a)
    return np.stack([x.ravel(), y.ravel()], axis=1)


def test_the_plan_looks_at_each_thing_and_from_more_than_one_side():
    # two tables 20 m apart; keyframes looking at each from the west and from the east
    objs = np.concatenate([table(3.5, 0.0), table(23.5, 0.0)])
    cams = np.array([camera((0.0, 0.0, 1.2), 0), camera((7.0, 0.0, 1.2), 180),
                     camera((20.0, 0.0, 1.2), 0), camera((27.0, 0.0, 1.2), 180)])
    picked = F.plan(cams, objs, FLOOR, {"min_gain": 0.5})
    assert sorted(p["start"] for p in picked) == [0, 1, 2, 3]      # each once, both tables, both sides
    assert all(abs(p["orbit_deg"]) == 35.0 for p in picked)
    assert [p["gain"] for p in picked] == sorted((p["gain"] for p in picked), reverse=True)
    assert len(F.plan(cams, objs, FLOOR, {"max_clips": 2})) == 2


def test_the_plan_stops_when_a_clip_adds_little_and_skips_what_looks_at_nothing():
    objs = table(3.5, 0.0)
    cams = np.array([camera((0.0, 0.0, 1.2), 0),
                     camera((0.05, 0.0, 1.2), 0),            # the same view again...
                     camera((0.10, 0.0, 1.2), 0),            # ...and again
                     camera((0.0, 0.0, 1.2), 180),           # its back to the table
                     camera((0.0, 0.0, 1.2), 0, pitch=-1.0)])  # looking at its own feet
    picked = F.plan(cams, objs, FLOOR, {"min_gain": 0.5})
    # the same view twice is worth having only swung the other way; a third time, nothing
    assert len(picked) == 2 and {p["start"] for p in picked} <= {0, 1, 2}
    assert picked[0]["orbit_deg"] == -picked[1]["orbit_deg"]
    assert F.plan(cams, np.zeros((0, 2)), FLOOR) == []


def test_objects_are_the_cubes_over_the_floor_not_the_floor():
    c = np.array([[0, 0, FLOOR + 0.02], [1, 1, FLOOR + 0.7], [2, 2, FLOOR + 2.3]])
    np.testing.assert_array_equal(F.object_cells(c, FLOOR), [[1, 1]])


def test_the_dataset_is_the_jobs_own_or_a_sibling_with_as_many_frames(tmp_path):
    def ds(job, n):
        d = tmp_path / job / "dataset"
        d.mkdir(parents=True)
        (d / "transforms.json").write_text(json.dumps({"frames": [{}] * n}))
        return d
    (tmp_path / "m-3").mkdir()
    assert F.find_dataset(tmp_path / "m-3", 5) is None
    ds("m-1", 4)
    two = ds("m-2", 5)
    assert F.find_dataset(tmp_path / "m-3", 5) == two        # not m-1: another keyframe set
    own = ds("m-3", 5)
    assert F.find_dataset(tmp_path / "m-3", 5) == own


def test_the_generator_is_run_on_the_clip_and_must_return_every_frame(tmp_path):
    clip = tmp_path / "c00"
    clip.mkdir()
    gen = tmp_path / "gen.sh"
    gen.write_text('#!/bin/sh\nmkdir -p "$1/frames"\nfor i in 000 001 002; do : > "$1/frames/$i.png"; done\n'
                   '[ -f "$1/fail" ] && exit 4\nexit 0\n')
    gen.chmod(0o755)
    lines = []
    F.run_gen(str(gen), clip, 3, 30, lines.append)
    assert F.have_frames(clip, 3) and lines[0].endswith(str(clip))
    with pytest.raises(F.FillError, match="fewer than 4"):
        F.run_gen(str(gen), clip, 4, 30, lines.append)
    (clip / "fail").write_text("")
    with pytest.raises(F.FillError, match="exited 4"):
        F.run_gen(str(gen), clip, 3, 30, lines.append)
    with pytest.raises(F.FillError, match="generator:"):
        F.run_gen(str(tmp_path / "missing.sh"), clip, 3, 30, lines.append)


def test_a_painted_pixel_counts_inside_the_renders_outline_only():
    solid = np.zeros((40, 60), bool)
    solid[10:30, 10:40] = True
    solid[15:25, 20:30] = False          # a gap between things: painted in, and kept
    m = F.inside(solid, 2)
    assert m[20, 25] and m[9, 9]         # the hole, and the rim grown 2 px
    assert not m[20, 55] and not m[2, 2] and not m[35, 25]   # empty out to the frame's edge


def test_close_cells_are_those_enough_keyframes_measured():
    a = np.array([[0.1, 0.1], [0.12, 0.13], [1.1, 0.1]])     # two points in one cell: one view
    cells = F.close_cells([a, a[:1], np.zeros((0, 2)), np.array([[0.2, 0.05], [-0.1, -0.1]])], 0.25, 3)
    assert F.in_cells(np.array([[0.05, 0.2], [1.1, 0.1], [-0.1, -0.1], [5.0, 5.0]]), cells, 0.25).tolist() == [
        True, False, False, False]
    assert len(F.close_cells([], 0.25, 1)) == 0
