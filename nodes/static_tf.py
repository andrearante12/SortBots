#!/usr/bin/env python3
"""Several static transforms in ONE /tf_static message, from one node.

    python3 nodes/static_tf.py --tf "map robot_1/map 0 0 0 0 0 0" --tf "PARENT CHILD X Y Z ROLL PITCH YAW" ...

One static_transform_publisher per transform is what ROS does by default, and DDS delivers
every one of them to a late subscriber (they are transient-local). rosbridge doesn't: it keeps
only the LAST latched /tf_static message for a client that connects later, so of the support
robot's three separate static publishers a page opened after bringup got one, its robot's pose
never reached `map`, and the fleet hub showed it offline (2026-12-06). Published together, the
one latched message rosbridge keeps is all of them. Angles in radians.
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
    args = p.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import TransformStamped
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
