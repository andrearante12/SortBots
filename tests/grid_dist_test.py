"""nodes/grid_dist.py: bid distances along the map, not through racks."""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))

from grid_dist import GridDistance  # noqa: E402

RES = 0.05


def grid(size_m=10.0, wall_x=5.0, gap_from_y=None):
    """size x size map, free, with a wall at wall_x from y=0 to gap_from_y."""
    n = int(size_m / RES)
    data = [0] * (n * n)
    if wall_x is not None:
        wx = int(wall_x / RES)
        top = n if gap_from_y is None else int(gap_from_y / RES)
        for y in range(top):
            data[y * n + wx] = 100
    return GridDistance(n, n, RES, (0.0, 0.0), data)


def test_open_floor_is_about_the_straight_line():
    g = grid(wall_x=None)
    d = g.path_length((1.0, 1.0), (8.0, 1.0))
    assert d is not None and 7.0 <= d <= 7.6  # coarse cells, +/- one cell


def test_rack_between_robot_and_shelf_lengthens_the_drive():
    g = grid(wall_x=5.0, gap_from_y=8.0)  # wall with a gap above y=8
    straight = math.dist((2.0, 2.0), (8.0, 2.0))
    d = g.path_length((2.0, 2.0), (8.0, 2.0))
    assert d is not None and d > straight + 6.0  # up to the gap and back down


def test_no_path_and_off_map_give_none():
    g = grid(wall_x=5.0)  # full-height wall
    assert g.path_length((2.0, 2.0), (8.0, 2.0)) is None
    assert g.path_length((2.0, 2.0), (12.0, 2.0)) is None


def test_same_cell_and_unknown_space():
    g = grid(wall_x=None)
    assert g.path_length((1.0, 1.0), (1.05, 1.0)) == math.dist((1.0, 1.0), (1.05, 1.0))
    n = int(10.0 / RES)
    unknown = GridDistance(n, n, RES, (0.0, 0.0), [-1] * (n * n))
    assert unknown.path_length((1.0, 1.0), (8.0, 1.0)) is None


def test_the_fast_build_is_the_cell_by_cell_one_byte_for_byte():
    """blocked_cells (numpy) against blocked_cells_py (the loops it replaced) on maps whose
    size the coarse cell doesn't divide, as the list the tests pass and as the int8 array
    rclpy hands over, for every growth the node could ask for."""
    import array
    import random

    from grid_dist import blocked_cells, blocked_cells_py

    rnd = random.Random(11)
    n = 0
    for width, height in ((1, 1), (7, 5), (40, 33), (101, 64), (3, 90)):
        for density in (0.0, 0.03, 0.4, 1.0):
            data = [rnd.choice((-1, 100, 65, 50)) if rnd.random() < density else rnd.choice((0, 10, 49))
                    for _ in range(width * height)]
            for k in (1, 3, 5):
                for occupied_from in (50, 65):
                    for grow in (0, 1, 2):
                        want = blocked_cells_py(width, height, k, data, occupied_from, grow)
                        assert blocked_cells(width, height, k, data, occupied_from, grow) == want
                        assert blocked_cells(width, height, k, array.array("b", data),
                                             occupied_from, grow) == want
                        n += 1
    assert n == 5 * 4 * 3 * 2 * 3


def test_a_grid_built_fast_answers_like_one_built_cell_by_cell():
    from grid_dist import blocked_cells_py
    g = grid(wall_x=5.0, gap_from_y=8.0)
    n = int(10.0 / RES)
    data = [0] * (n * n)
    for y in range(int(8.0 / RES)):
        data[y * n + int(5.0 / RES)] = 100
    assert g.blocked == blocked_cells_py(n, n, g.k, data, 50, 1)
