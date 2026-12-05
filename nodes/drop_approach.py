#!/usr/bin/env python3
"""Where to park the base to set a package down on a table the operator pinned on the map.
numpy only, no ROS: task_manager's drop task runs it on /map, the tests on fake grids.

The pin is ON the table, so in the 2D map it is in an obstacle. The table's edge nearest the
pin is where the robot goes: the base parks beside that edge, turned so the edge point lands at
the arm's reach in base_link (edge_in_base, beside the arm, where the head camera and the
place's IK work: the taught table pose is there, ~21 cm to the arm's right), on known-free
cells clear of everything by the base's radius. The arm then finds a free spot on the table
nearest the pin (pick_core.survey_surface); a pin deeper in than the arm reaches gets the
nearest spot it does reach.

    approach_pose(grid, pin, cfg) -> ((x, y, yaw), edge (x, y), None) or (None, None, why)

grid: {"data": int8 row-major (-1 unknown, 0..100), "width", "height", "resolution",
"origin": (x, y)} (nav_msgs/OccupancyGrid's fields, origin unrotated).
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = REPO / "configs" / "drop_approach.yaml"

DEFAULTS = {
    "occupied": 50,           # a cell this or more is an obstacle (nav_msgs convention)
    "search_m": 0.6,          # the table's edge is looked for this far from the pin
    "robot_radius_m": 0.24,   # the base's footprint (XLeRobot: ~0.4 x 0.4 m) as a circle
    "clear_m": 0.03,          # ...plus this from any obstacle
    "normal_r_m": 0.10,       # cells this near an edge point vote on which way it faces
    "max_edges": 40,          # edge points tried, nearest the pin first
    # base_link -> the edge point the base parks for: the arm's base (configs/arm_board.yaml
    # arm_xy_m) + its pan axis (head_cam.PAN_AXIS_X_M) + reach_m out at bearing_deg (arm frame,
    # 0 = ahead, -90 = right). The table's near edge at 14 cm leaves the arm's ~10-29 cm flat
    # band (pick_core.place_band) over the table.
    "arm_xy_m": [0.005, -0.146],
    "pan_axis_x_m": 0.0388,
    "reach_m": 0.14,
    "bearing_deg": -90.0,
}


def load_config(path: Path = DEFAULT_CONFIG) -> dict:
    try:
        import yaml
        return {**DEFAULTS, **(yaml.safe_load(Path(path).read_text()) or {})}
    except (OSError, ImportError, ValueError):
        return dict(DEFAULTS)


def edge_in_base(c: dict) -> np.ndarray:
    b = math.radians(c["bearing_deg"])
    ax, ay = c["arm_xy_m"]
    return np.array([ax + c["pan_axis_x_m"] + c["reach_m"] * math.cos(b), ay + c["reach_m"] * math.sin(b)])


def _as_grid(grid):
    g = np.asarray(grid["data"], dtype=np.int16).reshape(int(grid["height"]), int(grid["width"]))
    return g, float(grid["resolution"]), np.asarray(grid["origin"], float)[:2]


def approach_pose(grid, pin, cfg: dict | None = None):
    c = {**DEFAULTS, **(cfg or {})}
    g, res, org = _as_grid(grid)
    h, w = g.shape
    occ, free = g >= c["occupied"], (g >= 0) & (g < c["occupied"])

    def cell(xy):
        return int(math.floor((xy[1] - org[1]) / res)), int(math.floor((xy[0] - org[0]) / res))

    def centre(i, j):
        return np.array([org[0] + (j + 0.5) * res, org[1] + (i + 0.5) * res])
    pin = np.asarray(pin, float)[:2]
    pi, pj = cell(pin)
    k = int(math.ceil(c["search_m"] / res))
    i0, i1, j0, j1 = max(0, pi - k), min(h, pi + k + 1), max(0, pj - k), min(w, pj + k + 1)
    if i0 >= i1 or j0 >= j1:
        return None, None, "the pin is off the map"
    # the table: the obstacle the pin is on (or the nearest one to it), flood-filled inside the
    # search box. Any obstacle's edge counted, and a wall 25 cm off the table won the pin
    seeds = [(abs(i - pi) + abs(j - pj), i, j) for i in range(i0, i1) for j in range(j0, j1) if occ[i, j]]
    if not seeds:
        return None, None, (f"no obstacle edge within {c['search_m'] * 100:.0f} cm of the pin: "
                            "is the table on the map there?")
    _, si, sj = min(seeds)
    table = np.zeros_like(occ)
    table[si, sj] = True
    stack = [(si, sj)]
    while stack:
        i, j = stack.pop()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if i0 <= a < i1 and j0 <= b < j1 and occ[a, b] and not table[a, b]:
                table[a, b] = True
                stack.append((a, b))
    # edge cells: the table's, with a known-free 4-neighbour
    edges = []
    for i in range(i0, i1):
        for j in range(j0, j1):
            if table[i, j] and any(0 <= a < h and 0 <= b < w and free[a, b]
                                 for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1))):
                d = float(np.linalg.norm(centre(i, j) - pin))
                if d <= c["search_m"]:
                    edges.append((d, i, j))
    if not edges:
        return None, None, (f"no obstacle edge within {c['search_m'] * 100:.0f} cm of the pin: "
                            "is the table on the map there?")
    edges.sort()
    e_b = edge_in_base(c)
    r_n = max(1, int(round(c["normal_r_m"] / res)))
    r_fp = c["robot_radius_m"] + c["clear_m"]
    k_fp = int(math.ceil(r_fp / res))
    offs = [(a, b) for a in range(-k_fp, k_fp + 1) for b in range(-k_fp, k_fp + 1)
            if (a * a + b * b) * res * res <= r_fp * r_fp]
    tried = 0
    for _, i, j in edges[:int(c["max_edges"])]:
        tried += 1
        # which way the edge faces: free cells round it pull, obstacles push
        n = np.zeros(2)
        for a in range(-r_n, r_n + 1):
            for b in range(-r_n, r_n + 1):
                ii, jj = i + a, j + b
                if (a or b) and 0 <= ii < h and 0 <= jj < w and g[ii, jj] >= 0:
                    n += (1.0 if free[ii, jj] else -1.0) * np.array([b, a]) / math.hypot(a, b)
        if np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        e = centre(i, j)
        # turn the base so e_b points into the table (-n), then put the base where e_b lands on e
        yaw = math.atan2(-n[1], -n[0]) - math.atan2(e_b[1], e_b[0])
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        base = e - R @ e_b
        bi, bj = cell(base)
        if all(0 <= bi + a < h and 0 <= bj + b < w and free[bi + a, bj + b] for a, b in offs):
            yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
            return (float(base[0]), float(base[1]), float(yaw)), (float(e[0]), float(e[1])), None
    return None, None, (f"no free spot for the base beside the table near the pin ({tried} edge points tried): "
                        "pin a more open side of it")
