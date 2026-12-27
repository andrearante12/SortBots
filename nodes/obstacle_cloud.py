#!/usr/bin/env python3
"""Live obstacles from raw depth, independent of SLAM: /<id>/obstacles.

What is in front of the camera NOW, at camera rate, in base_link — for the
Nav2 local costmap and the dashboard's live layer. It reads raw
`camera/depth` and needs only the static camera mount, so it keeps working
when odometry is lost, when SLAM is busy, and when SLAM runs on another
machine (tasks/slam_offload.md@6501799). RTAB-Map's map is "where things were when
we passed by" and adds a node only every 5-10 cm of motion
(tasks/real_perception_plan.md@6501799 L4); this is the other half.

Cheap on purpose (Orin Nano CPU budget): every `--stride`-th pixel, one
matrix multiply, two masks. 848x480 at stride 4 is ~25k points per frame.
Only those pixels are ever converted to metres, and their rays through the
lens are worked out once, not per frame (strided_points, 2026-12-07).

    python3 nodes/obstacle_cloud.py --robot-id robot_0
"""
from __future__ import annotations

import argparse
import math

import numpy as np

DEFAULTS = {
    "stride": 4,            # 848x480 -> 212x120
    "min_range_m": 0.25,    # D435 min-z is ~0.2 m at 848x480
    "max_range_m": 4.0,     # D435 depth noise grows ~quadratically past ~4 m
    "min_height_m": 0.05,   # above the floor plane: floor isn't an obstacle
    "max_height_m": 1.5,    # same band as nav2_params.yaml obstacle_layer
}


def depth_to_metres(data: bytes, encoding: str, h: int, w: int, stride: int = 1) -> np.ndarray | None:
    """The depth image in metres, or with `stride` only every stride-th pixel of it each
    way: the node reads 1 pixel in 16, and converting the other 15 to float first was most
    of a frame's arithmetic (407k pixels for 25k points)."""
    if encoding in ("16UC1", "mono16"):
        return np.frombuffer(data, dtype=np.uint16).reshape(h, w)[::stride, ::stride].astype(np.float32) * 0.001
    if encoding == "32FC1":
        return np.frombuffer(data, dtype=np.float32).reshape(h, w)[::stride, ::stride]
    return None


_RAYS: dict = {}


def pixel_rays(shape, K, stride: int):
    """(u - cx, v - cy) for every stride-th pixel of an image of `shape`, kept for the next
    frame: they depend on the camera, not on the depth. One entry, since a run has one
    camera profile; another shape, stride or principal point replaces it."""
    key = (int(shape[0]), int(shape[1]), int(stride), float(K[2]), float(K[3]))
    if _RAYS.get("key") != key:
        v, u = np.mgrid[0:shape[0]:stride, 0:shape[1]:stride]
        _RAYS["key"] = key
        _RAYS["rays"] = (u.astype(np.float32) - K[2], v.astype(np.float32) - K[3])
    return _RAYS["rays"]


def strided_points(z: np.ndarray, shape, K, T_base_opt: np.ndarray, *,
                   stride: int = DEFAULTS["stride"],
                   min_range_m: float = DEFAULTS["min_range_m"],
                   max_range_m: float = DEFAULTS["max_range_m"],
                   min_height_m: float = DEFAULTS["min_height_m"],
                   max_height_m: float = DEFAULTS["max_height_m"]) -> np.ndarray:
    """obstacle_points for depth that is ALREADY every stride-th pixel (depth_to_metres with
    a stride) of an image of `shape` (height, width). The arithmetic is obstacle_points' own,
    operation for operation, so the cloud is the same to the last bit
    (tests/obstacle_cloud_test.py holds the two against each other)."""
    fx, fy = K[0], K[1]
    du, dv = pixel_rays(shape, K, stride)
    ok = np.isfinite(z) & (z >= min_range_m) & (z <= max_range_m)
    z, du, dv = z[ok], du[ok], dv[ok]
    pts = np.stack([du * z / fx, dv * z / fy, z], axis=1)
    pts = pts @ T_base_opt[:3, :3].T.astype(np.float32) + T_base_opt[:3, 3].astype(np.float32)
    band = (pts[:, 2] >= min_height_m) & (pts[:, 2] <= max_height_m)
    return pts[band].astype(np.float32)


def obstacle_points(depth_m: np.ndarray, K, T_base_opt: np.ndarray, *,
                    stride: int = DEFAULTS["stride"], **band) -> np.ndarray:
    """(N, 3) float32 points in base_link inside the obstacle band, from a full depth image.

    K = (fx, fy, cx, cy) of the image depth is aligned to; T_base_opt is the
    4x4 base_link <- optical-frame transform (the camera mount). `band` is
    strided_points' min/max range and height."""
    return strided_points(depth_m[::stride, ::stride], depth_m.shape, K, T_base_opt,
                          stride=stride, **band)


def quat_matrix(x, y, z, w, t) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t
    return m


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot-id", default="robot_0")
    for k, v in DEFAULTS.items():
        ap.add_argument("--" + k.replace("_", "-"), type=type(v), default=v)
    ap.add_argument("--live-mount", action="store_true",
                    help="the camera mount moves with the head (arm_driver --head-tf live): follow "
                         "/<id>/camera_mount instead of looking the mount up once")
    a = ap.parse_args(argv)
    band = {k: getattr(a, k) for k in DEFAULTS}

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
    from tf2_ros import Buffer, TransformListener

    rid = a.robot_id

    class ObstacleCloud(Node):
        def __init__(self):
            super().__init__(f"{rid}_obstacle_cloud")
            self.K = None
            self.T = None
            self.mount = None   # live: base_link <- camera_link, from arm_driver's /<id>/camera_mount
            self.link = None    # live: camera_link <- depth frame, the driver's own fixed chain
            self.tf = Buffer()
            self._tfl = TransformListener(self.tf, self)
            self.pub = self.create_publisher(PointCloud2, f"/{rid}/obstacles", qos_profile_sensor_data)
            if a.live_mount:
                # The head's mount as a plain topic, not a TF listener left decoding all of /tf
                # (~20% of a core on the Orin with Nav2 up, 2026-11-20).
                from geometry_msgs.msg import TransformStamped
                self.create_subscription(TransformStamped, f"/{rid}/camera_mount", self.on_mount, 10)
            self.create_subscription(CameraInfo, f"/{rid}/camera/camera_info",
                                     self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, f"/{rid}/camera/depth", self.on_depth,
                                     qos_profile_sensor_data)

        def on_info(self, m):
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

        def on_mount(self, msg):
            r, t = msg.transform.rotation, msg.transform.translation
            self.mount = quat_matrix(r.x, r.y, r.z, r.w, (t.x, t.y, t.z))
            if self.link is not None:
                self.T = self.mount @ self.link

        def on_depth(self, m):
            if self.K is None:
                return
            if a.live_mount:
                # The driver's camera_link -> depth chain is fixed: look it up once and drop TF;
                # the head's part comes in on /camera_mount.
                if self.link is None:
                    try:
                        tr = self.tf.lookup_transform(f"{rid}/camera_link", m.header.frame_id,
                                                      rclpy.time.Time())
                    except Exception:
                        return
                    r, t = tr.transform.rotation, tr.transform.translation
                    self.link = quat_matrix(r.x, r.y, r.z, r.w, (t.x, t.y, t.z))
                    self._drop_tf()
                if self.mount is None:
                    return
                self.T = self.mount @ self.link
            elif self.T is None:
                # Static mount: look it up once, then never touch TF again (a
                # per-frame lookup is the expensive part in rclpy).
                try:
                    tr = self.tf.lookup_transform(f"{rid}/base_link", m.header.frame_id,
                                                  rclpy.time.Time())
                except Exception:
                    return
                r, t = tr.transform.rotation, tr.transform.translation
                self.T = quat_matrix(r.x, r.y, r.z, r.w, (t.x, t.y, t.z))
                self._drop_tf()
            z = depth_to_metres(m.data, m.encoding, m.height, m.width, band["stride"])
            if z is None:
                return
            pts = strided_points(z, (m.height, m.width), self.K, self.T, **band)
            out = PointCloud2()
            out.header.stamp = m.header.stamp      # the depth frame's time, so
            out.header.frame_id = f"{rid}/base_link"  # latency is measurable
            out.height, out.width = 1, len(pts)
            out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate("xyz")]
            out.is_bigendian, out.is_dense = False, True
            out.point_step, out.row_step = 12, 12 * len(pts)
            out.data = pts.tobytes()
            self.pub.publish(out)

        def _drop_tf(self):
            self._tfl.unregister()
            self._tfl = None

    rclpy.init()
    n = ObstacleCloud()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
