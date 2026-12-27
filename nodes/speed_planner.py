#!/usr/bin/env python3
"""Cap Nav2's speed for where the movers will be: yield, slow, or go first.

    controller_server --cmd_vel_ctrl--> [this node] --cmd_vel_nav-->
        velocity_smoother --> collision_monitor --> the base

    /<id>/plan             nav_msgs/Path (planner_server), map frame
    /<id>/obstacle_tracks  std_msgs/String JSON (nodes/obstacle_detector.py):
                           moving tracks carry `modes`, 4 s of hypotheses
    /<id>/odom             the speed it really has

Every 1/rate_hz it cuts the plan from where the robot is, puts the tracks'
modes in the map frame and asks nodes/speed_plan.py for the speed cap. A
Twist from the controller faster than the cap is scaled down WHOLE (linear
and angular by the same factor), so the robot keeps the curve the
controller chose and only drives it slower; a cap of 0 is a stop. Twists
that are slower pass untouched, and so does a pure rotation.

Why here and not in the costmap or the controller:
  * the costmap has no time axis (nodes/speed_plan.py's docstring);
  * Nav2's speed_limit topic can't say stop (0 means "no limit"), and an MPPI
    critic would be a C++ plugin, which this repo has no build for, and
    would not reach the real robot's RegulatedPurePursuit;
  * ahead of velocity_smoother the cap is smoothed like any command, and
    collision_monitor stays the last hop: this node can only slow the robot
    down, never push a command past what Nav2 asked for.

It fails OPEN: no plan, stale tracks, no TF, or an exception, and commands
pass through unchanged. Nav2 without this node is the fallback, not a stop.
A robot it has held for yield_max_s is let go for yield_cool_s (the mover
isn't passing; Nav2's costmap and replanning can go round it).

Off by default: `speed_plan:=true` on the bringup (scripts/run_demo.sh
--speed-plan; the `speed_plan` scenario override). NOT YET RUN LIVE
(2026-12-25): the Gate below is pinned offline by tests/speed_planner_test.py;
the topics, the TF and the tuning in configs/speed_planner.yaml are untried.

    python3 nodes/speed_planner.py --robot-id robot_0

/<id>/speed_plan (std_msgs/String JSON, every tick) says what it decided:
    {"action": "go|slow|yield|brake|off", "cap": 0.25 | null, "blocker": 7,
     "t_hit": 2.1, "why": "..."}
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

import mover_predict as MP
import speed_plan as SP

NODE_DEFAULTS = {
    "rate_hz": 10.0,
    "track_ttl_s": 0.6,
    "path_ttl_s": 5.0,
    "min_cap_mps": 0.03,
    "yield_max_s": 8.0,
    "yield_cool_s": 4.0,
    "ramp_mps2": 1.0,
    "min_radius_m": 0.25,
}


class Gate:
    """The node without ROS: paths and tracks in, a speed cap out. Times are
    the caller's clock (sim time on the sim), positions the map frame."""

    def __init__(self, plan_cfg: dict | None = None, node_cfg: dict | None = None):
        self.plan_cfg = {**SP.DEFAULTS, **(plan_cfg or {})}
        self.c = {**NODE_DEFAULTS, **(node_cfg or {})}
        self.path = None           # (N, 2), map
        self.path_t = None
        self.movers: list[dict] = []   # {"id", "r", "modes"} in the map frame, t=0 at tracks_t
        self.tracks_t = None
        self.cap = math.inf        # the cap in force; inf = none
        self.prev = None           # the last plan's action
        self.status = {"action": "off", "cap": None, "why": "no plan yet"}
        self._last = None          # when tick last ran
        self._stop_since = None
        self._cool: dict = {}      # track id -> until when it isn't yielded to

    # ---- inputs ----------------------------------------------------------

    def set_path(self, pts, now: float) -> None:
        p = np.asarray(pts, dtype=float).reshape(-1, 2)
        self.path, self.path_t = (p if len(p) >= 2 else None), now

    def set_tracks(self, payload: dict, R, t, now: float) -> None:
        """An obstacle_tracks message; R (2x2), t (2,) take its world_frame
        into the map. `now` is its stamp on the caller's clock."""
        R, t = np.asarray(R, dtype=float), np.asarray(t, dtype=float)
        out = []
        for o in payload.get("obstacles") or []:
            if not o.get("moving") or not o.get("modes") or o.get("pos_w") is None:
                continue
            modes = MP.from_json(o["modes"], o["pos_w"])
            for m in modes:
                m["xy"] = m["xy"] @ R.T + t
            out.append({"id": o.get("track_id"), "modes": modes,
                        "r": max(float(o.get("extent_m") or 0.0) / 2.0,
                                 float(self.c["min_radius_m"]))})
        self.movers, self.tracks_t = out, now

    # ---- the plan --------------------------------------------------------

    def ahead(self, pose) -> np.ndarray | None:
        """The plan from where the robot is: its position, then the plan's
        points past the nearest one."""
        if self.path is None:
            return None
        d = np.hypot(self.path[:, 0] - pose[0], self.path[:, 1] - pose[1])
        i = int(np.argmin(d))
        rest = self.path[i + 1:]
        if not len(rest):
            return None
        return np.r_[[[float(pose[0]), float(pose[1])]], rest]

    def _off(self, why: str) -> dict:
        self.cap, self.prev, self._stop_since = math.inf, None, None
        self.status = {"action": "off", "cap": None, "why": why}
        return self.status

    def tick(self, now: float, pose, v0: float) -> dict:
        """Plan again. `pose` (x, y) in the map, or None with no TF."""
        c = self.c
        dt = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        if pose is None:
            return self._off("no pose")
        if self.path is None or now - self.path_t > float(c["path_ttl_s"]):
            return self._off("no fresh plan")
        if self.tracks_t is None or now - self.tracks_t > float(c["track_ttl_s"]):
            return self._off("no fresh tracks")
        path = self.ahead(pose)
        if path is None:
            return self._off("at the end of the plan")
        age = max(0.0, now - self.tracks_t)
        self._cool = {k: u for k, u in self._cool.items() if u > now}
        movers = [{"r": m["r"], "id": m["id"],
                   "modes": [{**md, "t": md["t"] - age} for md in m["modes"]]}
                  for m in self.movers if m["id"] not in self._cool]
        p = SP.plan(path, abs(float(v0)), movers, self.plan_cfg, self.prev)
        self.prev = p.action
        blocker = movers[p.blocker]["id"] if p.blocker is not None else None
        target = math.inf if p.action == SP.GO else p.v_cap
        if target < float(c["min_cap_mps"]):
            target = 0.0
        if target == 0.0:
            if self._stop_since is None:
                self._stop_since = now
            elif now - self._stop_since > float(c["yield_max_s"]):
                # It isn't passing. Let Nav2 have the robot back: its costmap
                # has the mover in it and it can plan round.
                self._cool[blocker] = now + float(c["yield_cool_s"])
                self._stop_since = None
        else:
            self._stop_since = None
        # Down at once; up no faster than ramp_mps2, from the speed it has.
        if target < self.cap:
            self.cap = target
        else:
            base = abs(float(v0)) if math.isinf(self.cap) else self.cap
            self.cap = min(target, base + float(c["ramp_mps2"]) * dt)
            if self.cap >= float(self.plan_cfg["v_max"]):
                self.cap = math.inf
        self.status = {"action": p.action, "cap": None if math.isinf(self.cap) else round(self.cap, 3),
                       "blocker": blocker, "movers": len(movers),
                       "t_hit": None if p.t_hit is None else round(p.t_hit, 2)}
        return self.status

    # ---- the command -----------------------------------------------------

    def scale(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        """The controller's command under the cap: scaled whole, so the
        curvature it chose is kept. A pure rotation passes."""
        v = math.hypot(vx, vy)
        if math.isinf(self.cap) or v <= self.cap or v < 1e-6:
            return vx, vy, wz
        k = self.cap / v
        return vx * k, vy * k, wz * k


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-id", default="robot_0")
    parser.add_argument("--config", type=Path, default=None,
                        help="default: configs/speed_planner.yaml")
    parser.add_argument("--cmd-in", default="cmd_vel_ctrl")
    parser.add_argument("--cmd-out", default="cmd_vel_nav")
    args, ros_args = parser.parse_known_args(argv)
    plan_cfg = MP.load_cfg("plan", args.config)
    node_cfg = {**NODE_DEFAULTS, **MP.load_cfg("node", args.config)}

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from nav_msgs.msg import Path as PathMsg
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    rid = args.robot_id
    base_frame = f"{rid}/base_link"

    def tf2d(tf):
        """(R 2x2, t 2) of a TransformStamped, yaw only."""
        q, t = tf.transform.rotation, tf.transform.translation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s], [s, c]]), np.array([t.x, t.y])

    class SpeedPlanner(Node):
        def __init__(self):
            super().__init__("speed_planner", namespace=rid)
            self.gate = Gate(plan_cfg, node_cfg)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.v0 = 0.0
            self._warned: set = set()
            self._tick_wall = None
            self.cmd_pub = self.create_publisher(Twist, f"/{rid}/{args.cmd_out}", 1)
            self.status_pub = self.create_publisher(String, f"/{rid}/speed_plan", 1)
            self.create_subscription(Twist, f"/{rid}/{args.cmd_in}", self._on_cmd, 1)
            self.create_subscription(PathMsg, f"/{rid}/plan", self._on_path, 1)
            self.create_subscription(String, f"/{rid}/obstacle_tracks", self._on_tracks, 1)
            self.create_subscription(Odometry, f"/{rid}/odom", self._on_odom, 1)
            # The steady clock, not the node's: under sim time a 10 Hz node
            # timer runs at 10 Hz of SIM time, 2-4 Hz of wall clock, and the
            # cap would lag the commands it gates (CLAUDE.md, ROS timers).
            # What the plan is made WITH is sim time: the tracks' stamps.
            self.create_timer(1.0 / float(node_cfg["rate_hz"]), self._tick,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info(
                f"speed_planner up: {args.cmd_in} -> {args.cmd_out}, "
                f"v_max {self.gate.plan_cfg['v_max']} m/s")

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _warn_once(self, key: str, text: str):
            if key not in self._warned:
                self._warned.add(key)
                self.get_logger().warn(text)

        def _lookup(self, target: str, source: str):
            try:
                return self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:  # noqa: BLE001 — tf2 raises a family of lookup errors
                return None

        def _on_odom(self, msg):
            self.v0 = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

        def _on_path(self, msg):
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            frame = msg.header.frame_id or "map"
            if frame != "map":
                tf = self._lookup("map", frame)
                if tf is None:
                    self._warn_once("pathtf", f"no TF map <- {frame}: plan ignored")
                    return
                R, t = tf2d(tf)
                pts = (np.asarray(pts, dtype=float).reshape(-1, 2) @ R.T + t).tolist()
            self.gate.set_path(pts, self._now())

        def _on_tracks(self, msg):
            try:
                p = json.loads(msg.data)
            except ValueError:
                return
            frame = p.get("world_frame")
            if not frame:
                # The detector had no odom TF and tracked in base_link, where
                # a velocity means nothing while the robot moves.
                self._warn_once("world", "obstacle_tracks has no world_frame: not planned against")
                return
            tf = self._lookup("map", frame)
            if tf is None:
                self._warn_once("trktf", f"no TF map <- {frame} yet")
                return
            R, t = tf2d(tf)
            self.gate.set_tracks(p, R, t, float(p.get("stamp") or self._now()))

        def _tick(self):
            self._tick_wall = time.monotonic()
            pose = None
            tf = self._lookup("map", base_frame)
            if tf is not None:
                pose = (tf.transform.translation.x, tf.transform.translation.y)
            try:
                st = self.gate.tick(self._now(), pose, self.v0)
            except Exception as e:  # noqa: BLE001 — fail open: Nav2 alone is the fallback
                self._warn_once("tick", f"speed plan failed, passing commands through: {e!r}")
                st = self.gate._off(f"error: {e!r}")
            self.status_pub.publish(String(data=json.dumps(st)))

        def _on_cmd(self, msg):
            # A cap nobody has renewed for a second is not a cap: if the
            # timer ever stopped with the cap at 0 the robot would sit there
            # with Nav2 commanding it, and nothing in the logs.
            if self._tick_wall is None or time.monotonic() - self._tick_wall > 1.0:
                self.cmd_pub.publish(msg)
                return
            out = Twist()
            out.linear.x, out.linear.y, out.angular.z = self.gate.scale(
                msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_pub.publish(out)

    rclpy.init(args=ros_args)
    node = SpeedPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    sys.exit(main())
