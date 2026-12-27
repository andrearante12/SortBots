"""nav.local: speed_plan — stop_replan, with a planned speed ahead of it.

stop_replan looks nav.stop_distance_m (0.9 m) along the path, and half a
second ahead of a mover: by the time a walker at 1.2 m/s is "in the way" the
robot is two body widths from their line. This method keeps that check as
its floor, unchanged, and in front of it runs the robots' own speed planner
(nodes/speed_plan.py, which nodes/speed_planner.py runs on the real stack)
against where each MOVER is predicted to be over the next
nav.speed_plan.horizon_s (nodes/mover_predict.py: straight on, stopping, or
turning at an opening, clipped by the robot's own costmap):

  go      nothing predicted on the path when the robot gets there: follow;
  slow    a lower speed lets it go by first: Decision(DRIVE, speed=cap);
  yield   stop short of its line and wait. Booked as a stop, as
          stop_replan's are; after yield_max_s of it, stop_replan's
          replan-around and give-up take over (it isn't passing: a walker
          dwelling at the end of their beat, on the path);
  clear   no speed is free, and driving on leaves more room than braking
          would (seen late, already on its line): follow;
  brake   no speed is free (head-on): stop now, and stop_replan's rules.

What is planned for: actors the camera sees, obstacle notices from peers,
and, with `peers`, moving peers that outrank this robot (the lower index,
stop_replan's own order: of two robots crossing, one plans and one drives).
Standing things are left to the floor, which replans around them.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "nodes"))

import mover_predict as MP  # noqa: E402
import speed_plan as SP  # noqa: E402

from . import FOLLOW, STOP, Decision, Tracks, perceive  # noqa: E402
from .stop_replan import StopReplan  # noqa: E402


class SpeedPlan(StopReplan):
    def __init__(self, r):
        super().__init__(r)
        c = self.c = r.nav["speed_plan"]
        self.plan_cfg = {
            "v_max": r.vmax, "accel": r.accel, "decel": float(c["decel_mps2"]),
            "body_r": r.body_r, "margin_m": float(r.nav["clearance_margin_m"]),
            "n_sigma": float(c["n_sigma"]), "look_m": float(c["look_m"]),
            "horizon_s": float(c["horizon_s"]), "lead_s": float(c["lead_s"]),
            "trail_s": float(c["trail_s"]), "standoff_m": float(c["standoff_m"]),
            "hyst_s": float(c["hyst_s"]),
        }
        self.pred_cfg = {"horizon_s": float(c["horizon_s"]), "step_s": float(c["step_s"]),
                         "min_speed_mps": float(c["min_speed_mps"]),
                         "sigma_max_m": float(c["sigma_max_m"])}
        self.prev = None  # the last plan's action (the planner's hysteresis)
        self.trk = Tracks(c["vel_smoothing"], c["vel_sigma0_mps"], c["track_s"])

    def movers(self, now: float) -> tuple[list, list]:
        """(what the planner plans against, the perceive() tuple of each)."""
        r, c = self.r, self.c
        reach = float(c["look_m"]) + 2.0 * float(c["horizon_s"])  # a 2 m/s forklift, the horizon out
        blocked = r.cost.lethal_xy if c["map_aware"] else None
        out, meta = [], []
        self.trk.update(r.dets, now)
        for o in perceive(r, now, 0.0):
            x, y, rad, kind, ident, vx, vy, src = o
            sig = None
            if src == "camera":
                tr = self.trk.get(kind, ident, int(c["min_hits"]))
                if tr is None:
                    continue  # too new to have a velocity worth planning on
                vx, vy, sig = tr
            if kind == "bump" or math.hypot(vx, vy) < float(c["min_speed_mps"]):
                continue
            if kind == "robot" and not (c["peers"] and ident < r.k):
                continue
            if math.hypot(x - r.x, y - r.y) > reach:
                continue
            cfg = self.pred_cfg if sig is None else {
                **self.pred_cfg, "vel_sigma_mps": max(MP.DEFAULTS["vel_sigma_mps"], sig)}
            out.append({"r": rad, "modes": MP.predict((x, y), (vx, vy), blocked=blocked, cfg=cfg)})
            meta.append(o)
        return out, meta

    def decide(self, dt: float, now: float) -> Decision:
        r = self.r
        blk = self.blocking(now)
        if blk is not None:
            self.prev = SP.BRAKE
            return self.stopped(blk, now)
        movers, meta = self.movers(now)
        if not movers:
            self.prev = None
            return FOLLOW
        p = SP.plan(r.ahead(float(self.c["look_m"])), r.v, movers, self.plan_cfg, self.prev)
        self.prev = p.action
        if p.action == SP.GO:
            return FOLLOW
        if p.v_cap >= float(self.c["stall_mps"]):
            return Decision(DRIVE_, speed=p.v_cap)
        o = meta[p.blocker]
        since = now if r.blocked_since is None else r.blocked_since
        if p.action == SP.YIELD and now - since < float(self.c["yield_max_s"]):
            return Decision(STOP, by=o[3])
        return self.stopped(o[:5], now)


DRIVE_ = FOLLOW.act
