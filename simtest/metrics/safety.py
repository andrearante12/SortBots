"""safety — how close in TIME a robot and a mover came to the same floor, and how smooth the drive was.

`clearance` says how close they came in space at the same moment, and
`reaction` how the robot braked. Neither says how good a yield or a pass
was once nothing touched: a robot that crosses a walker's line 0.3 s ahead
of them never had a small gap at any one moment, and was still nearly hit.
The measure for that is POST-ENCROACHMENT TIME:

  * the robot and an actor ENCROACH on the same floor when the robot at one
    sample and the actor at another were within their two radii +
    encroach_margin_m of each other;
  * PET is the smallest time difference between any two such samples: how
    long after the first of them left that floor the second arrived. 0 is
    being there together (a contact, or one margin short of it);
  * `pet_first` says who was there first for that pair: "robot" (it went
    ahead of the mover, which is what lead_s in configs/speed_planner.yaml
    buys) or "actor" (it let the mover by, trail_s).
Pairs more than window_s apart are not encroachments: a pingpong walker
comes back over the same floor every lap.

The comfort numbers are the drive's largest acceleration, braking and jerk,
from the robot's ground-truth speed. Speed is the difference of 10 Hz poses
smoothed over smooth_s, and each derivative is smoothed again, so these are
for comparing two runs of one test, not absolutes: 1 cm of pose
quantisation is already 1 m/s^2 unsmoothed.

All from /sim/ground_truth, like `reaction`.
"""
from __future__ import annotations

import math

import numpy as np

from simtest import world as wl

from . import Metric, MetricError, register
from .reaction import MAX_DT, smooth_series


@register
class Safety(Metric):
    name = "safety"
    version = 1
    streams = {"gt"}
    summary = "Post-encroachment time against movers, and the drive's peak acceleration, braking and jerk."
    params = {
        "robots": (list, None, "robot ids to score (default: all in the run)"),
        "actors": (list, None, "actor ids to score against (default: every actor)"),
        "encroach_margin_m": (float, 0.1, "the same floor = within the two radii + this"),
        "window_s": (float, 8.0, "samples further apart in time than this are not one crossing"),
        "smooth_s": (float, 0.5, "centred window speed and each derivative are averaged over"),
    }
    values = {
        "min_pet_s": "smallest post-encroachment time, any robot and actor (None: never on the same floor)",
        "pet_first": "who was on that floor first for that pair: robot | actor",
        "pet_robot": "the robot of that pair",
        "pet_actor": "the actor of that pair",
        "encroached_pairs": "robot-actor pairs that were ever on the same floor within window_s",
        "max_accel_mps2": "largest smoothed acceleration",
        "max_decel_mps2": "largest smoothed braking",
        "max_jerk_mps3": "largest smoothed |jerk|",
        "samples": "ground-truth samples scored",
    }

    def __init__(self, ctx, **params):
        super().__init__(ctx, **params)
        self.actors = {a["id"]: a for a in ctx.actors(self.p["actors"])}
        self.rows: list[dict] = []
        self.robot_r = max((math.hypot(x, y) for x, y in ctx.footprint), default=0.32)

    def check_context(self):
        if self.p["actors"]:
            missing = set(self.p["actors"]) - {a["id"] for a in self.ctx.actors()}
            if missing:
                raise MetricError(f"safety: no actor(s) {sorted(missing)} in the world")

    def on_event(self, ev):
        self.rows.append({"t": ev["t"], "robots": ev["robots"], "actors": ev["actors"]})

    def _series(self, key, ident):
        rows = [(r["t"], r[key][ident]["x"], r[key][ident]["y"]) for r in self.rows
                if ident in r[key]]
        a = np.array(rows, dtype=float).reshape(-1, 3)
        return a[:, 0], a[:, 1:]

    def _pet(self, rid, aid):
        tr, pr = self._series("robots", rid)
        ta, pa = self._series("actors", aid)
        if not len(tr) or not len(ta):
            return None
        reach = self.robot_r + wl.half_extent(self.actors[aid]) + self.p["encroach_margin_m"]
        best = None
        # In blocks of robot samples: a 150 s run is 1500 x 1500 pairs.
        for i0 in range(0, len(tr), 256):
            d = np.hypot(pr[i0:i0 + 256, None, 0] - pa[None, :, 0],
                         pr[i0:i0 + 256, None, 1] - pa[None, :, 1])
            dt = ta[None, :] - tr[i0:i0 + 256, None]          # > 0: the robot was there first
            ok = (d < reach) & (np.abs(dt) <= self.p["window_s"])
            if ok.any():
                absdt = np.where(ok, np.abs(dt), np.inf)
                k = np.unravel_index(np.argmin(absdt), absdt.shape)
                if best is None or absdt[k] < best[0]:
                    best = (float(absdt[k]), "robot" if dt[k] > 0 else "actor")
        return best

    def _comfort(self, rid):
        ts, pts = self._series("robots", rid)
        ts = ts.tolist()
        if len(ts) < 3:
            return None, None, None
        hw = self.p["smooth_s"] / 2.0

        def deriv(vals):
            out = [None]
            for i in range(1, len(ts)):
                dt = ts[i] - ts[i - 1]
                ok = 0 < dt <= MAX_DT and vals[i] is not None and vals[i - 1] is not None
                out.append((vals[i] - vals[i - 1]) / dt if ok else None)
            return smooth_series(ts, out, hw)

        speed = [None]
        for i in range(1, len(ts)):
            dt = ts[i] - ts[i - 1]
            speed.append(float(np.hypot(*(pts[i] - pts[i - 1]))) / dt if 0 < dt <= MAX_DT else None)
        speed = smooth_series(ts, speed, hw)
        acc = deriv(speed)
        jerk = deriv(acc)
        a = [v for v in acc if v is not None]
        j = [abs(v) for v in jerk if v is not None]
        return (max(a) if a else None, -min(a) if a else None, max(j) if j else None)

    def result(self):
        robots = self.p["robots"] or self.ctx.robots
        best, pairs = None, 0
        for rid in robots:
            for aid in self.actors:
                pet = self._pet(rid, aid)
                if pet is None:
                    continue
                pairs += 1
                if best is None or pet[0] < best[0]:
                    best = (*pet, rid, aid)
        comfort = [self._comfort(rid) for rid in robots]

        def peak(k):
            v = [c[k] for c in comfort if c[k] is not None]
            return round(max(0.0, max(v)), 3) if v else None
        return {
            "min_pet_s": None if best is None else round(best[0], 2),
            "pet_first": None if best is None else best[1],
            "pet_robot": None if best is None else best[2],
            "pet_actor": None if best is None else best[3],
            "encroached_pairs": pairs,
            "max_accel_mps2": peak(0),
            "max_decel_mps2": peak(1),
            "max_jerk_mps3": peak(2),
            "samples": len(self.rows),
        }
