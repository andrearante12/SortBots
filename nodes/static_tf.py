#!/usr/bin/env python3
"""Several static transforms in ONE /tf_static message, from one node.

    python3 nodes/static_tf.py --tf "map robot_1/map 0 0 0 0 0 0" --tf "PARENT CHILD X Y Z ROLL PITCH YAW" ...

For ROS (tf2, RTAB-Map, Nav2): /tf_static once, as static_transform_publisher would.

For the operator view: the same transforms on /map_anchors every --period seconds. rosbridge
does not replay a latched /tf_static to a websocket client that subscribes later (probed
2026-12-06, durability transient_local asked for or not), so a page opened after bringup, the
fleet hub's every time, never got the support robot's fixed links, its pose never reached `map`,
and it showed offline. nodes/map_merge.py hit the same wall and republishes its anchors on
/map_anchors each tick for exactly this reason; the page reads that topic into its TF tree.
Angles in radians.
"""
from __future__ import annotations

import argparse
import math
import sys


def parse_tf(spec: str) -> tuple[str, str, list[float]]:
    parts = spec.split()
    if len(parts) != 8:
        raise ValueError(f"--tf wants 'PARENT CHILD X Y Z ROLL PITCH YAW', got {spec!r}")
    vals = [float(v) for v in parts[2:]]
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"--tf {spec!r}: not finite")
    return parts[0], parts[1], vals


def quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) for fixed-axis roll, pitch, yaw (tf2's setRPY)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--tf", action="append", required=True, type=parse_tf)
    p.add_argument("--name", default="static_tf")
    p.add_argument("--period", type=float, default=1.0, help="seconds between /map_anchors repeats")
    args = p.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from tf2_msgs.msg import TFMessage
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    rclpy.init()
    node = rclpy.create_node(args.name)
    stamp = node.get_clock().now().to_msg()
    out = []
    for parent, child, (x, y, z, roll, pitch, yaw) in args.tf:
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = quaternion(roll, pitch, yaw)
        out.append(t)
    StaticTransformBroadcaster(node).sendTransform(out)      # one message, all of them
    # map_merge.py's ANCHOR_QOS, so the page's one /map_anchors subscription takes both.
    anchors = node.create_publisher(TFMessage, "/map_anchors", QoSProfile(
        depth=8, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL, reliability=QoSReliabilityPolicy.RELIABLE))

    def repeat():
        now = node.get_clock().now().to_msg()
        for t in out:
            t.header.stamp = now
        anchors.publish(TFMessage(transforms=out))
    repeat()
    node.create_timer(args.period, repeat)
    node.get_logger().info("static: " + ", ".join(f"{t.header.frame_id} -> {t.child_frame_id}" for t in out))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
