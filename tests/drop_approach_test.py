"""nodes/drop_approach.py: where the base parks to set a package down on a pinned table."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "nodes"))
import drop_approach as da  # noqa: E402

RES = 0.05


def _grid(tables=(), walls=(), size_m=6.0, unknown=False):
    """A free room (or all unknown), obstacles as (x0, x1, y0, y1) rectangles in metres."""
    n = int(size_m / RES)
    g = np.full((n, n), -1 if unknown else 0, np.int16)
    for x0, x1, y0, y1 in list(tables) + list(walls):
        g[int((y0 + 3) / RES):int((y1 + 3) / RES), int((x0 + 3) / RES):int((x1 + 3) / RES)] = 100
    return {"data": g.ravel().tolist(), "width": n, "height": n, "resolution": RES, "origin": (-3.0, -3.0)}


def _cell_free(grid, x, y, r):
    g = np.asarray(grid["data"]).reshape(grid["height"], grid["width"])
    for a in np.arange(-r, r + 1e-9, RES / 2):
        for b in np.arange(-r, r + 1e-9, RES / 2):
            if a * a + b * b <= r * r:
                i, j = int((y + b + 3) / RES), int((x + a + 3) / RES)
                if g[i, j] != 0:
                    return False
    return True


def _edge_lands(pose, edge, c=da.DEFAULTS):
    x, y, yaw = pose
    e_b = da.edge_in_base(c)
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    return np.allclose(np.array([x, y]) + R @ e_b, edge, atol=1e-6)


TABLE = (0.0, 1.2, 0.0, 0.8)


def test_parks_beside_the_edge_nearest_the_pin_with_the_table_on_the_arms_side():
    grid = _grid([TABLE])
    pose, edge, why = da.approach_pose(grid, (0.6, 0.1))     # just inside the table's south edge
    assert why is None, why
    assert abs(edge[1] - 0.0) < 0.06 and abs(edge[0] - 0.6) < 0.1   # the south edge, by the pin
    assert _edge_lands(pose, edge)
    assert pose[1] < 0.0                                     # the base stands south of the table
    # bearing -90: the robot's right faces the table, so it heads along the edge (east or west)
    assert abs(abs(pose[2]) - math.pi) < 0.2 or abs(pose[2]) < 0.2, pose
    assert _cell_free(grid, pose[0], pose[1], da.DEFAULTS["robot_radius_m"])


def test_a_wall_along_the_near_edge_sends_it_round_to_another_side():
    wall = (-1.0, 2.2, -0.35, -0.25)                         # 25 cm off the south edge: no room
    grid = _grid([TABLE], [wall])
    pose, edge, why = da.approach_pose(grid, (0.6, 0.1))
    assert why is None, why
    assert edge[1] > 0.02 or edge[0] < 0.02 or edge[0] > 1.18   # not the blocked south edge
    assert _cell_free(grid, pose[0], pose[1], da.DEFAULTS["robot_radius_m"])


def test_refusals():
    pose, _, why = da.approach_pose(_grid([]), (0.6, 0.1))
    assert pose is None and "no obstacle edge" in why
    pose, _, why = da.approach_pose(_grid([TABLE], unknown=True), (0.6, 0.1))
    assert pose is None
    pose, _, why = da.approach_pose(_grid([TABLE]), (50.0, 50.0))
    assert pose is None and "off the map" in why


def test_the_config_file_loads_and_matches_the_arm_mount():
    import yaml
    c = da.load_config()
    arm = yaml.safe_load((REPO / "configs" / "arm_board.yaml").read_text())["pick"]["arm_xy_m"]
    assert c["arm_xy_m"] == arm
