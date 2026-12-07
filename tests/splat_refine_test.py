"""splat/refine.py: the parts that need no GPU: where the off-path views are, which
fixed views are trained on, and how the fixer command is run and checked."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "splat"))
import refine as R  # noqa: E402


def frames(n=10):
    """Keyframes along +x at 1.2 m, OpenCV camera looking along world +x, y down."""
    c2w = np.eye(4)
    c2w[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)   # cols: right, down, forward
    out = []
    for i in range(n):
        m = c2w.copy()
        m[:3, 3] = (0.5 * i, 0, 1.2)
        out.append({"transform_matrix": m.tolist(), "w": 424, "h": 240,
                    "fl_x": 300.0, "fl_y": 300.0, "cx": 212.0, "cy": 120.0})
    return out


def test_views_are_a_step_off_the_path_and_look_level_or_down():
    fs = frames()
    views = R.novel_views(fs, 40, {}, seed=1)
    assert len(views) == 40 and {v["from"] for v in views} == set(range(10))
    for v in views:
        m, src = np.array(v["c2w"]), np.array(fs[v["from"]]["transform_matrix"])
        np.testing.assert_allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-9)   # still a rotation
        d = m[:3, 3] - src[:3, 3]
        assert np.linalg.norm(d) <= math.sqrt(0.4 ** 2 + 0.35 ** 2 + 0.3 ** 2) + 1e-9
        assert -0.05 - 1e-9 <= d[2] <= 0.35 + 1e-9             # world z: up to 35 cm up, 5 cm down
        fwd = m[:3, 2]
        assert fwd[2] <= 1e-9                                  # never looks up: the roof is not there
        assert fwd[2] >= -math.sin(math.radians(20)) - 1e-9
        assert fwd[0] >= math.cos(math.radians(25)) * math.cos(math.radians(20)) - 1e-9
    assert any(np.array(v["c2w"])[2, 2] < -0.1 for v in views)  # and some really do look down


def test_intrinsics_follow_the_render_size():
    v = R.novel_views(frames(), 3, {"width": 848, "height": 480}, seed=0)[0]
    assert (v["w"], v["h"]) == (848, 480)
    np.testing.assert_allclose(v["K"], [[600, 0, 424], [0, 600, 240], [0, 0, 1]])


def test_same_seed_same_views():
    a, b = R.novel_views(frames(), 5, {}, seed=3), R.novel_views(frames(), 5, {}, seed=3)
    assert a == b and a != R.novel_views(frames(), 5, {}, seed=4)


def test_the_views_fixer_changed_least_are_kept():
    change = np.array([0.02, 0.30, 0.05, 0.11, 0.04, 0.50, 0.03, 0.06, 0.07, 0.08])
    keep = R.least_changed(change, 0.7)
    assert keep.sum() == 7 and not keep[[1, 5, 3]].any()
    assert R.least_changed(change, 0.0).sum() == 1             # never nothing
    assert R.least_changed(change, 1.0).all()
    assert R.least_changed(np.array([]), 0.7).shape == (0,)


def fixer_script(tmp_path, body):
    s = tmp_path / "fixer.sh"
    s.write_text("#!/bin/sh\n" + body)
    s.chmod(0o755)
    return str(s) + " run"


def test_run_fixer_checks_every_view_came_back(tmp_path):
    src, out = tmp_path / "in", tmp_path / "out"
    src.mkdir()
    for k in range(3):
        (src / f"{k:04d}.png").write_bytes(b"x")
    lines = []
    R.run_fixer(fixer_script(tmp_path, 'cp "$2"/*.png "$3"/; echo fixed 3\n'), src, out, 3, 30, lines.append)
    assert sorted(p.name for p in out.glob("*.png")) == ["0000.png", "0001.png", "0002.png"]
    assert lines[0].startswith("$ ") and "fixed 3" in lines[-1]

    with pytest.raises(R.RefineError, match="returned 2 of 3"):
        R.run_fixer(fixer_script(tmp_path, 'cp "$2"/0000.png "$2"/0001.png "$3"/\n'), src, tmp_path / "o2", 3, 30, lines.append)
    with pytest.raises(R.RefineError, match="exited 3"):
        R.run_fixer(fixer_script(tmp_path, "exit 3\n"), src, tmp_path / "o3", 3, 30, lines.append)
    with pytest.raises(R.RefineError, match="fixer:"):
        R.run_fixer(str(tmp_path / "nope") + " run", src, tmp_path / "o4", 3, 30, lines.append)
