"""Drive distance between two points along an occupancy grid.

fleet_tasks.py bids with this instead of the straight line: a rack between
robot and shelf made the line an underestimate, and with several queued
tasks the error compounded along the chain. The fused /map is downsampled
to coarse cells (a cell is blocked if any fine cell in it is occupied, then
blocked cells are grown by one so the robot's body fits) and the path is
Dijkstra over 8-neighbours. A few thousand cells: milliseconds per bid.

Unknown space counts as blocked, so a target outside the explored map has no
path; callers fall back to the straight line (fleet_tasks._path_m).
No ROS: the OccupancyGrid fields are passed in. The coarse grid is built with
numpy when it is there (blocked_cells), in plain Python when it isn't.
"""
from __future__ import annotations

import heapq
import math

SQRT2 = math.sqrt(2.0)


def blocked_cells_py(width: int, height: int, k: int, data, occupied_from: int, grow: int) -> bytearray:
    """The coarse grid, one byte a cell (1 = blocked), row by row: a coarse cell is blocked
    if any of its k x k fine cells is unknown or occupied, then every blocked cell blocks
    the cells within `grow` of it. A Python step per fine cell: the reference, and what
    runs without numpy."""
    w = (width + k - 1) // k
    h = (height + k - 1) // k
    blocked = bytearray(w * h)
    for y in range(height):
        row = y * width
        cy = (y // k) * w
        for x in range(width):
            v = data[row + x]
            if v < 0 or v >= occupied_from:
                blocked[cy + x // k] = 1
    if not grow:
        return blocked
    out = bytearray(blocked)
    for cy in range(h):
        for cx in range(w):
            if blocked[cy * w + cx]:
                for dy in range(-grow, grow + 1):
                    for dx in range(-grow, grow + 1):
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            out[ny * w + nx] = 1
    return out


def blocked_cells(width: int, height: int, k: int, data, occupied_from: int, grow: int) -> bytearray:
    """blocked_cells_py's grid, byte for byte, without the Python step per cell.

    fleet_tasks builds one of these for every /map it receives, which was once a second:
    the whole fused map walked a cell at a time (160k cells for a 20 m room, 16 ms on a
    laptop against 0.4 ms here). On the Orin fleet_tasks was the navigation path's busiest
    process, 15.6% of a core, ahead of any Nav2 server (the seh6040_3 recording,
    2026-12-05); how much of that was this walk has not been measured there."""
    try:
        import numpy as np
    except ImportError:
        return blocked_cells_py(width, height, k, data, occupied_from, grow)
    w = (width + k - 1) // k
    h = (height + k - 1) // k
    a = np.asarray(data)[:width * height].reshape(height, width)
    bad = np.zeros((h * k, w * k), dtype=bool)      # padded out to whole coarse cells
    bad[:height, :width] = (a < 0) | (a >= occupied_from)
    coarse = bad.reshape(h, k, w, k).any(axis=(1, 3))
    out = coarse.copy()
    for dy in range(-grow, grow + 1):
        for dx in range(-grow, grow + 1):
            if (dy or dx) and abs(dy) < h and abs(dx) < w:
                out[max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] |= \
                    coarse[max(0, -dy):h + min(0, -dy), max(0, -dx):w + min(0, -dx)]
    return bytearray(out.astype(np.uint8).tobytes())


class GridDistance:
    def __init__(self, width: int, height: int, resolution: float, origin_xy: tuple,
                 data, cell_m: float = 0.25, occupied_from: int = 50, grow: int = 1):
        self.res = float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.k = max(1, int(round(cell_m / self.res)))  # fine cells per coarse cell
        self.cell = self.k * self.res
        self.w = (int(width) + self.k - 1) // self.k
        self.h = (int(height) + self.k - 1) // self.k
        self.blocked = blocked_cells(int(width), int(height), self.k, data, occupied_from, grow)

    def _cell(self, xy) -> tuple[int, int] | None:
        cx = int((float(xy[0]) - self.ox) / self.cell)
        cy = int((float(xy[1]) - self.oy) / self.cell)
        if 0 <= cx < self.w and 0 <= cy < self.h:
            return cx, cy
        return None

    def free(self, xy) -> bool:
        c = self._cell(xy)
        return c is not None and not self.blocked[c[1] * self.w + c[0]]

    def path_length(self, a, b) -> float | None:
        """Metres along free cells from a to b, or None if either is outside
        the map or blocked, or no path exists. Endpoint cells are allowed
        even when blocked by growth: docks sit right next to the shelf."""
        ca, cb = self._cell(a), self._cell(b)
        if ca is None or cb is None:
            return None
        if ca == cb:
            return math.dist(a, b)
        w, blocked = self.w, self.blocked
        goal = cb[1] * w + cb[0]
        start = ca[1] * w + ca[0]
        dist = {start: 0.0}
        heap = [(0.0, start)]
        while heap:
            d, i = heapq.heappop(heap)
            if i == goal:
                return d * self.cell
            if d > dist.get(i, math.inf):
                continue
            x, y = i % w, i // w
            for dx, dy, step in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                                 (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < w and 0 <= ny < self.h):
                    continue
                j = ny * w + nx
                if blocked[j] and j != goal:
                    continue
                if step > 1.0 and (blocked[y * w + nx] or blocked[ny * w + x]):
                    continue  # no cutting corners through a blocked cell
                nd = d + step
                if nd < dist.get(j, math.inf):
                    dist[j] = nd
                    heapq.heappush(heap, (nd, j))
        return None
