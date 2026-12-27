#!/usr/bin/env python3
"""Periodic nudge that keeps RTAB-Map's assembled-map topics flowing.

`rtabmap_ros`'s `cloud_map` / `cloud_ground` / `cloud_obstacles` / `octomap_*`
publishers are lazy: `MapsManager` only (re)computes and publishes them when
it decides a subscriber is present. In this setup that subscriber-detection
never fires on its own once the dashboard's rosbridge (rclpy) subscription is
live — confirmed by leaving a subscriber attached across a full RTAB-Map
restart and 25+ seconds of active mapping with zero publishes. The one thing
that *does* reliably force a fresh publish is calling the node's own
`publish_map` service, so this node just calls it on a timer.

Only while someone looks (2026-12-14). Each call re-assembles the WHOLE global
cloud inside RTAB-Map, and the relay and the fleet merge then voxel it again: on
the Orin that was every 6 s through every drive, whether or not a page showed the
3D view, and in --localize the map it assembles never changes. So the call runs
every --period only while /fleet/recon_cloud has a subscriber (the operator
view's 3D cloud, a bag, simtest's probe) or /<id>/recon_cloud has one besides the
fleet merge; at once when one appears; and otherwise every --idle-period, a slow
keep-alive in case anything else relies on the call (the 2D grid publishes on
RTAB-Map's own updates in a bag of a mapping run, but that was never checked in
--localize). 0 turns the keep-alive off.

Run (system ROS 2 Jazzy sourced, NOT the Isaac venv or conda):

    source /opt/ros/jazzy/setup.bash
    python3 nodes/rtabmap_cloud_pump.py --robot-id robot_0
"""
from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rtabmap_msgs.srv import PublishMap

PUMP_PERIOD_SEC = 3.0
IDLE_PERIOD_SEC = 60.0
DEMAND_CHECK_SEC = 1.0


def due(now: float, last: float, primed: bool, wanted: bool, was_wanted: bool,
        period: float, idle_period: float) -> bool:
    """Whether to call publish_map now: unprimed every period (the first, full load, or a
    retry after a failure); at once when a viewer appears; every period while one looks;
    every idle_period (> 0) while none does."""
    gap = now - last
    if not primed:
        return gap >= period
    if wanted:
        return not was_wanted or gap >= period
    return idle_period > 0 and gap >= idle_period


class RtabmapCloudPump(Node):
    def __init__(self, robot_id: str, period: float = PUMP_PERIOD_SEC,
                 idle_period: float = IDLE_PERIOD_SEC):
        super().__init__("rtabmap_cloud_pump")
        self.robot_id = robot_id
        self.period, self.idle_period = period, idle_period
        self.cli = self.create_client(PublishMap, f"/{robot_id}/rtabmap/publish_map")
        self.get_logger().info("waiting for RTAB-Map's publish_map service...")
        self.cli.wait_for_service()
        self.get_logger().info(f"connected — pumping the map every {period:.1f}s while the 3D cloud "
                               f"has a viewer, else every {idle_period:.0f}s")
        self._inflight = False
        # Only the FIRST call loads node data (graph_only=False); every later
        # one is graph_only=True. Measured offline 2026-10-15 against a
        # 1,059-node Grid/3D database: each graph_only=False call re-reads
        # every node's images, scans and grids out of sqlite, and rtabmap's
        # RSS climbs ~1.3 GB per call and never comes back (mostly glibc
        # holding the freed heap, ~0.2 GB a genuine leak). At one call per
        # 3 s that was ~20 GB in two minutes — the live run that OOM'd the
        # desktop. graph_only=True is flat. It still assembles the full
        # cloud because MapsManager keeps every local grid it has seen, and
        # nodes mapped live go into that cache as they're created; it just
        # can't fill the cache cold (nothing published), hence one full load
        # first — the nodes a --resume/--localize run inherits from the DB.
        self._primed = False
        self._last = -1e9
        self._wanted = False
        # Steady time: a CPU budget, not a sim-time deadline (CLAUDE.md, ROS timers)
        self.timer = self.create_timer(DEMAND_CHECK_SEC, self._tick,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _demand(self) -> bool:
        """Someone reads the 3D cloud: the fused one, or this robot's besides the fleet merge."""
        return (self.count_subscribers("/fleet/recon_cloud") > 0
                or self.count_subscribers(f"/{self.robot_id}/recon_cloud") > 1)

    def _tick(self):
        # A global assemble can outlast the period on a loaded board; firing
        # another on top of it just queues redundant full-map rebuilds in
        # rtabmap and makes the stall worse.
        if self._inflight:
            return
        now = time.monotonic()
        wanted = self._demand()
        if wanted != self._wanted:
            self.get_logger().info("3D cloud viewer " + ("came: pumping" if wanted else "gone: keep-alive only"))
        fire = due(now, self._last, self._primed, wanted, self._wanted, self.period, self.idle_period)
        self._wanted = wanted
        if fire:
            self._pump(now)

    def _pump(self, now: float):
        self._inflight = True
        self._last = now
        req = PublishMap.Request()
        req.global_map = True
        req.optimized = True
        req.graph_only = self._primed
        future = self.cli.call_async(req)
        future.add_done_callback(self._on_response)

    def _on_response(self, future):
        self._inflight = False
        exc = future.exception()
        if exc is not None:
            # Re-prime: a failed call may mean rtabmap restarted with an
            # empty cache.
            self._primed = False
            self.get_logger().warn(f"publish_map call failed: {exc}")
        else:
            if not self._primed:
                self.get_logger().info("publish_map: map cache primed, graph-only from here")
            self._primed = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", default="robot_0")
    parser.add_argument("--period", type=float, default=PUMP_PERIOD_SEC)
    parser.add_argument("--idle-period", type=float, default=IDLE_PERIOD_SEC,
                        help="seconds between calls with no 3D-cloud viewer, 0 for none (default: %(default)s)")
    args = parser.parse_args()

    rclpy.init()
    node = RtabmapCloudPump(args.robot_id, args.period, args.idle_period)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
