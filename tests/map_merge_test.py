#!/usr/bin/env python3
"""Unit tests for nodes/map_fuse.py — the ROS-free grid-fusion core behind
nodes/map_merge.py.

Pure python + numpy: no ROS, no Isaac, no GPU. Runs anywhere in under a
second — the point, per CLAUDE.md's testing section ("no ROS"), since
nodes/map_merge.py itself imports rclpy at module scope and can't be
unit-tested this way (see nodes/map_fuse.py's docstring for why the split
exists).

    python3 -m pytest tests/map_merge_test.py
    python3 tests/map_merge_test.py            # same, without pytest
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "nodes"))

from map_fuse import (GridInfo, PublishGate, Transform2D, anchored_robot,  # noqa: E402
                      fuse_grids, same_grid)

IDENTITY = Transform2D(0.0, 0.0, 0.0)


def test_single_source_identity_transform_passes_through_unchanged():
    data = np.full((4, 4), -1, dtype=np.int8)
    data[1, 1] = 0
    data[2, 2] = 100
    info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=4, height=4)

    fused, out_info = fuse_grids([(data, info, IDENTITY)], resolution=1.0)

    assert (out_info.width, out_info.height) == (4, 4)
    assert (out_info.origin_x, out_info.origin_y) == (0.0, 0.0)
    assert np.array_equal(fused, data)


def test_two_sources_offset_in_x_union_to_a_wider_grid():
    # Two robots' own grids, side by side in the merged frame — the basic
    # "two spawn points" case this whole node exists for.
    a = np.full((4, 4), -1, dtype=np.int8)
    a[1, 1] = 0
    a[2, 2] = 100
    a_info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=4, height=4)

    b = np.full((4, 4), -1, dtype=np.int8)
    b[0, 0] = 0
    b[3, 3] = 100
    b_info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=4, height=4)
    # b's local frame sits 4m to the +x of the merged frame — e.g. robot_1
    # spawned 4m east of robot_1/map's own origin.
    b_transform = Transform2D(4.0, 0.0, 0.0)

    fused, out_info = fuse_grids(
        [(a, a_info, IDENTITY), (b, b_info, b_transform)], resolution=1.0
    )

    assert (out_info.width, out_info.height) == (8, 4)
    assert fused[1, 1] == 0
    assert fused[2, 2] == 100
    assert fused[0, 4] == 0    # b's (0,0) lands at world x in [4,5) -> out col 4
    assert fused[3, 7] == 100  # b's (3,3) lands at world x in [7,8) -> out col 7


def test_occupied_beats_free_beats_unknown_on_overlap():
    a = np.array([[100, -1], [0, -1]], dtype=np.int8)
    b = np.array([[-1, 0], [50, -1]], dtype=np.int8)
    info = GridInfo(1.0, 0.0, 0.0, 2, 2)

    fused, _ = fuse_grids([(a, info, IDENTITY), (b, info, IDENTITY)], resolution=1.0)

    assert fused[0, 0] == 100  # occupied(a) vs unknown(b) -> occupied
    assert fused[0, 1] == 0    # unknown(a) vs free(b) -> free
    assert fused[1, 0] == 50   # free(a)=0 vs occupied(b)=50 (>= default thresh) -> occupied
    assert fused[1, 1] == -1   # both unknown


def test_prev_info_grows_the_output_but_never_shrinks_it():
    data = np.full((4, 4), -1, dtype=np.int8)
    info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=4, height=4)
    prev = GridInfo(resolution=1.0, origin_x=-5.0, origin_y=-5.0, width=20, height=20)

    fused, out_info = fuse_grids(
        [(data, info, IDENTITY)], resolution=1.0, prev_info=prev
    )

    assert (out_info.origin_x, out_info.origin_y) == (-5.0, -5.0)
    assert out_info.width >= 20 and out_info.height >= 20


def test_keep_in_points_pad_the_grid_with_unknown_around_an_unmapped_spawn():
    # A robot spawned off the edge of a saved map (2026-10-25: robot_1 at
    # x=1.2 on a map ending at x=-2.4) must still be inside /map, or Nav2's
    # global costmap rejects every plan from its start pose.
    data = np.zeros((4, 4), dtype=np.int8)
    info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=4, height=4)

    fused, out_info = fuse_grids(
        [(data, info, IDENTITY)], resolution=1.0, keep_in=[(10.0, 2.0)], margin=3.0
    )

    assert (out_info.origin_x, out_info.origin_y) == (0.0, -1.0)
    assert out_info.origin_x + out_info.width >= 13.0
    assert out_info.origin_y + out_info.height >= 5.0
    # The source's cells are unchanged; the padding is unknown, not free.
    assert (fused[1:5, 0:4] == 0).all()
    assert (fused[:, 4:] == -1).all()


def test_keep_in_inside_the_map_changes_nothing():
    data = np.zeros((10, 10), dtype=np.int8)
    info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=10, height=10)

    _, out_info = fuse_grids(
        [(data, info, IDENTITY)], resolution=1.0, keep_in=[(5.0, 5.0)], margin=3.0
    )

    assert (out_info.origin_x, out_info.origin_y, out_info.width, out_info.height) == (0.0, 0.0, 10, 10)


def test_ninety_degree_yaw_rotates_the_source_into_the_output_frame():
    # A 1x3 strip along the source's local +x, with the far cell occupied.
    # Under a +90deg yaw, local +x maps to output +y — verify the occupied
    # cell lands on the output's y axis (col ~0), not still along x.
    data = np.zeros((1, 3), dtype=np.int8)
    data[0, 2] = 100
    info = GridInfo(resolution=1.0, origin_x=0.0, origin_y=0.0, width=3, height=1)
    transform = Transform2D(0.0, 0.0, yaw_rad=np.pi / 2)

    fused, out_info = fuse_grids([(data, info, transform)], resolution=1.0)

    occupied_rows, occupied_cols = np.where(fused == 100)
    assert len(occupied_rows) == 1
    # The occupied cell ends up near the LOW-x edge of the output (col 0),
    # confirming the rotation actually moved it off the original x axis.
    assert occupied_cols[0] <= 1
    assert out_info.height >= 3  # the strip's 3m local extent is now along y


def test_fuse_grids_rejects_an_empty_source_list():
    with pytest.raises(ValueError):
        fuse_grids([], resolution=1.0)


# -- when /map goes out (nodes/map_merge.py's _tick) ------------------------

def test_same_grid_is_cell_for_cell_and_needs_the_same_geometry():
    info = GridInfo(resolution=0.05, origin_x=0.0, origin_y=0.0, width=3, height=2)
    a = np.array([[0, 100, -1], [0, 0, 0]], dtype=np.int8)
    assert same_grid((a, info), a.copy(), info)
    b = a.copy()
    b[1, 2] = 100
    assert not same_grid((a, info), b, info)
    moved = GridInfo(resolution=0.05, origin_x=0.05, origin_y=0.0, width=3, height=2)
    assert not same_grid((a, info), a.copy(), moved)
    assert not same_grid(None, a, info)          # nothing held yet
    wider = GridInfo(resolution=0.05, origin_x=0.0, origin_y=0.0, width=2, height=3)
    assert not same_grid((a, info), a.reshape(3, 2), wider)


def test_gate_fuses_on_a_change_and_only_resends_in_between():
    gate = PublishGate(resend_s=5.0)
    assert gate.decide(("robot_0", 1), now=10.0) == "fuse"        # the first grid
    gate.sent(("robot_0", 1), now=10.0)
    assert gate.decide(("robot_0", 1), now=11.0) is None          # unchanged: quiet
    assert gate.decide(("robot_0", 1), now=14.9) is None
    assert gate.decide(("robot_0", 1), now=15.0) == "resend"      # the keep-alive
    gate.sent(("robot_0", 1), now=15.0)
    assert gate.decide(("robot_0", 1), now=16.0) is None
    assert gate.decide(("robot_0", 2), now=16.0) == "fuse"        # a changed grid: at once
    gate.sent(("robot_0", 2), now=16.0)
    assert gate.decide((("robot_0", 2), ("robot_1", 1)), now=16.5) == "fuse"   # a robot joined


def test_gate_with_no_resend_period_sends_every_tick_as_it_always_did():
    gate = PublishGate()                           # configs/map_merge.yaml's 0: the sim
    assert gate.decide("a", now=0.0) == "fuse"
    gate.sent("a", now=0.0)
    for t in (1.0, 2.0, 3.0):
        assert gate.decide("a", now=t) == "resend"
        gate.sent("a", now=t)


def test_unchanged_inputs_fuse_to_the_same_grid_which_is_why_skipping_is_safe():
    data = np.random.default_rng(3).choice(np.array([-1, 0, 100], dtype=np.int8), size=(40, 60))
    info = GridInfo(resolution=0.05, origin_x=-1.0, origin_y=2.0, width=60, height=40)
    src = [(data, info, Transform2D(1.5, -0.5, 0.3))]
    first, first_info = fuse_grids(src, 0.05, keep_in=[(4.0, 4.0)], margin=1.0)
    again, again_info = fuse_grids(src, 0.05, prev_info=first_info, keep_in=[(4.0, 4.0)], margin=1.0)
    assert again_info == first_info and np.array_equal(again, first)


def test_only_a_robots_own_map_anchor_is_taken_from_tf_static():
    ids = ["robot_0", "robot_1"]
    assert anchored_robot("map", "robot_0/map", ids) == "robot_0"
    assert anchored_robot("/map", "/robot_1/map", ids) == "robot_1"      # tf1-style slashes
    assert anchored_robot("map", "robot_2/map", ids) is None             # not in this bringup
    assert anchored_robot("robot_0/map", "robot_0/odom", ids) is None    # SLAM's own edge
    assert anchored_robot("robot_0/base_link", "robot_0/camera_link", ids) is None   # a mount
    assert anchored_robot("map", "robot_0/mapping", ids) is None


def test_the_bringup_publishes_each_anchor_as_one_static_edge_from_map():
    """map_merge reads the anchors off /tf_static by that shape alone; a bringup that
    published them any other way (a frame in between, a moving anchor on /tf) would leave
    it without one, and every costmap without a map."""
    src = (REPO_ROOT / "launch" / "sortbots_bringup.launch.py").read_text()
    i = src.index('name=f"{rid}_map_anchor"')
    block = src[src.rindex("Node(", 0, i):src.index("))", i)]
    assert 'executable="static_transform_publisher"' in block
    assert '"--frame-id", "map", "--child-frame-id", f"{rid}/map"' in block


def test_the_message_cells_are_the_grid_row_by_row():
    """map_merge._publish packs the grid from its bytes; the cells must be what .tolist() gave."""
    import array
    grid = np.array([[0, 100, -1], [50, -1, 0]], dtype=np.int8)
    cells = array.array("b")
    cells.frombytes(np.ascontiguousarray(grid, dtype=np.int8).tobytes())
    assert cells.tolist() == grid.reshape(-1).tolist() == [0, 100, -1, 50, -1, 0]


def test_the_real_overlay_only_slows_the_unchanged_resend():
    import yaml
    base = yaml.safe_load((REPO_ROOT / "configs" / "map_merge.yaml").read_text())
    real = yaml.safe_load((REPO_ROOT / "configs" / "map_merge_real.yaml").read_text())
    assert base["resend_unchanged_s"] == 0.0       # the sim: every tick
    assert set(real) == {"resend_unchanged_s"} and 0 < real["resend_unchanged_s"] <= 10


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
